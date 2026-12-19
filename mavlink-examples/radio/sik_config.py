#!/usr/bin/env python3
"""SiK 電台設定工具：同時讀出地面電台（AT）和機上電台（RT）的參數，標出不一致的，並可一起修改。

需要 pyserial：pip install pyserial
先關掉 QGC 和其他佔用這個序列埠的程式。

  python3 sik_config.py /dev/ttyUSB0                       # 只讀，比對兩端
  python3 sik_config.py /dev/ttyUSB0 --set NETID=42 --set MAX_WINDOW=33
  python3 sik_config.py COM5 --baud 57600 --local-only     # 機上電台沒上電時
"""
import argparse
import re
import sys
import time

import serial

# 兩端必須一樣，否則連不上或很不穩（ArduPilot 的 SiK 文件列的清單）
MUST_MATCH = {"AIR_SPEED", "MIN_FREQ", "MAX_FREQ", "NUM_CHANNELS", "NETID", "ECC",
              "LBT_RSSI", "MAX_WINDOW"}
# 改錯會讓你連不上電台或飛控，這個工具不讓你改
REFUSE = {"FORMAT", "SERIAL_SPEED"}

LINE = re.compile(r"^S(\d+):(\w+)=(-?\d+)")


class Sik:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)

    def _read_until_quiet(self, quiet=0.5, limit=4.0):
        buf, end, last = b"", time.monotonic() + limit, time.monotonic()
        while time.monotonic() < end:
            chunk = self.ser.read(256)
            if chunk:
                buf += chunk
                last = time.monotonic()
            elif buf and time.monotonic() - last > quiet:
                break
        return buf.decode(errors="replace")

    def enter(self):
        """+++ 前後各要有約一秒的靜默，期間不能有其他資料。"""
        time.sleep(1.2)
        self.ser.reset_input_buffer()
        self.ser.write(b"+++")
        time.sleep(1.2)
        if "OK" not in self._read_until_quiet():
            sys.exit("沒有進入指令模式：確認鮑率、序列埠，並關掉 QGC 等其他程式")

    def cmd(self, text, quiet=0.5):
        self.ser.reset_input_buffer()
        self.ser.write(text.encode() + b"\r\n")
        return self._read_until_quiet(quiet=quiet)

    def params(self, prefix):
        """prefix 'AT' 是本地，'RT' 是對面那台（經過空中，會慢一點）。"""
        out = self.cmd(prefix + "I5", quiet=0.8 if prefix == "RT" else 0.4)
        table = {}
        for line in out.splitlines():
            m = LINE.match(line.strip())
            if m:
                table[m.group(2)] = (int(m.group(1)), int(m.group(3)))
        return table


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=57600)
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--local-only", action="store_true")
    args = ap.parse_args()

    sik = Sik(args.port, args.baud)
    sik.enter()
    print(sik.cmd("ATI").strip())
    local = sik.params("AT")
    if not local:
        sik.cmd("ATO")
        sys.exit("讀不到 ATI5 的輸出")
    remote = {} if args.local_only else sik.params("RT")
    if not args.local_only and not remote:
        print("讀不到對面電台（RTI5 沒回應）：兩台沒連上，或對面沒上電。改用 --local-only 只看本地。")

    print(f"\n{'參數':14s}{'地面':>9s}{'機上':>9s}")
    for name, (reg, val) in local.items():
        rv = remote.get(name, (None, None))[1]
        flag = ""
        if remote and name in MUST_MATCH and rv != val:
            flag = "  <-- 兩端不一致"
        print(f"S{reg:<3d}{name:12s}{val:>9d}{'' if rv is None else rv:>9}{flag}")

    if not args.set:
        sik.cmd("ATO")
        return

    changes = []
    for item in args.set:
        name, _, value = item.partition("=")
        name = name.upper()
        if name in REFUSE:
            sys.exit(f"{name} 不讓這個工具改")
        if name not in local:
            sys.exit(f"沒有參數 {name}")
        changes.append((local[name][0], name, int(value)))

    # 先改對面，再改本地；兩台都存好之後，先重開對面，再重開本地
    targets = ["AT"] if args.local_only else ["RT", "AT"]
    for prefix in targets:
        for reg, name, value in changes:
            reply = sik.cmd(f"{prefix}S{reg}={value}", quiet=0.8 if prefix == "RT" else 0.4)
            if "OK" not in reply:
                sys.exit(f"{prefix}S{reg}={value} 失敗：{reply.strip()!r}（已改的還沒存，重開電台即復原）")
    for prefix in targets:
        if "OK" not in sik.cmd(prefix + "&W", quiet=0.8):
            sys.exit(f"{prefix}&W 存檔失敗")
    for prefix in targets:
        sik.cmd(prefix + "Z", quiet=0.3)
    print("已寫入並重開電台。等幾秒讓兩台重新配對，再跑一次這個工具確認。")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""鏈路模擬器：插在 PX4 SITL 和地面端程式之間，模擬一對 SiK 電台。

  PX4 SITL (UDP 18570) <──> [本程式 :14550] <──> 地面端程式 (udpin:0.0.0.0:14551)

做四件事：
  1. 頻寬限制：兩個方向各有一個 2048 位元組的緩衝區，依空中速率送出，滿了就丟。
  2. 依訊號餘量隨機丟包：餘量在一個週期內由強變弱再變強（模擬飛遠再飛回）。
  3. 延遲：排隊的時間加上固定延遲。
  4. 像真的電台一樣插入 RADIO_STATUS：給 PX4 的是「機上電台」的觀點，給地面端的是「地面電台」的觀點。

先關掉 QGC（它也佔 14550）。用法：
  python3 link_sim.py --air-kbps 64 --period 120
"""
import argparse
import heapq
import random
import select
import socket
import time

from pymavlink.dialects.v20 import common as mavlink2

from linkq import LinkQueue, SIK_COMPID, SIK_SYSID, loss_probability, triangle_margin

NOISE = 40                                   # 背景雜訊原始值（約 -106 dBm）


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--listen", type=int, default=14550, help="PX4 SITL 送往的埠")
    ap.add_argument("--app", default="127.0.0.1:14551", help="地面端程式的位址")
    ap.add_argument("--air-kbps", type=float, default=64, help="SiK AIR_SPEED")
    ap.add_argument("--down-share", type=float, default=0.75, help="下行（飛機→地面）分到的空中時間比例")
    ap.add_argument("--hi", type=float, default=30, help="最好時的餘量 dB")
    ap.add_argument("--lo", type=float, default=2, help="最差時的餘量 dB")
    ap.add_argument("--period", type=float, default=120, help="強→弱→強一個週期幾秒")
    ap.add_argument("--latency", type=float, default=0.03, help="固定延遲（秒）")
    ap.add_argument("--fixed-margin", type=float, default=None, help="固定餘量，不跑週期")
    args = ap.parse_args()

    # 不開 ECC 時單向吞吐量約 AIR_SPEED 的九成；TDM 兩個方向輪流用空中時間
    total = args.air_kbps * 1000 / 8 * 0.9
    down = LinkQueue(rate_bps=total * args.down_share)          # 機上電台的緩衝區
    up = LinkQueue(rate_bps=total * (1 - args.down_share))      # 地面電台的緩衝區
    host, port = args.app.split(":")
    app_addr = (host, int(port))

    px4_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    px4_sock.bind(("0.0.0.0", args.listen))
    app_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    app_sock.bind(("127.0.0.1", 0))
    px4_addr = None                           # 收到 PX4 第一個封包後才知道

    air = mavlink2.MAVLink(None, srcSystem=SIK_SYSID, srcComponent=SIK_COMPID)   # 機上電台
    gnd = mavlink2.MAVLink(None, srcSystem=SIK_SYSID, srcComponent=SIK_COMPID)   # 地面電台
    rxerr = {"air": 0, "gnd": 0}

    pending = []                              # (送達時間, 序號, socket, 位址, 資料)
    counter = 0
    start = last = time.monotonic()
    next_status = start + 1
    stats = {"down_in": 0, "down_lost": 0, "up_in": 0, "up_lost": 0}

    def margin_now(t):
        if args.fixed_margin is not None:
            return args.fixed_margin
        return triangle_margin(t - start, args.hi, args.lo, args.period)

    def schedule(queue, data, sock, addr, now, key):
        nonlocal counter
        stats[key + "_in"] += 1
        if not queue.offer(len(data)):                      # 緩衝區滿：電台直接丟掉
            stats[key + "_lost"] += 1
            return
        if random.random() < loss_probability(margin_now(now)):   # 空中掉包
            stats[key + "_lost"] += 1
            rxerr["gnd" if key == "down" else "air"] += 1
            return
        counter += 1
        heapq.heappush(pending, (now + queue.delay() + args.latency, counter, sock, addr, data))

    print(f"下行 {down.rate_bps:.0f} B/s，上行 {up.rate_bps:.0f} B/s；等 PX4 送資料到 :{args.listen}")
    while True:
        timeout = 0.01
        r, _, _ = select.select([px4_sock, app_sock], [], [], timeout)
        now = time.monotonic()
        down.drain(now - last)
        up.drain(now - last)
        last = now

        for s in r:
            data, addr = s.recvfrom(65535)
            if s is px4_sock:
                px4_addr = addr
                schedule(down, data, app_sock, app_addr, now, "down")
            elif px4_addr is not None:
                schedule(up, data, px4_sock, px4_addr, now, "up")

        while pending and pending[0][0] <= now:
            _, _, sock, addr, data = heapq.heappop(pending)
            sock.sendto(data, addr)

        if now >= next_status:
            next_status += 1
            m = margin_now(now)
            rssi = int(NOISE + max(m, 0) * 1.9)
            # 機上電台插給 PX4：本地 = 機上聽到的，緩衝區 = 下行的
            if px4_addr is not None:
                pkt = mavlink2.MAVLink_radio_status_message(
                    rssi, rssi - 2, down.free_percent(), NOISE, NOISE + 1,
                    rxerr["air"] & 0xFFFF, 0).pack(air)
                px4_sock.sendto(pkt, px4_addr)
            # 地面電台插給地面端：本地 = 地面聽到的，緩衝區 = 上行的
            pkt = mavlink2.MAVLink_radio_status_message(
                rssi - 2, rssi, up.free_percent(), NOISE + 1, NOISE,
                rxerr["gnd"] & 0xFFFF, 0).pack(gnd)
            app_sock.sendto(pkt, app_addr)
            print(f"{now - start:6.0f}s 餘量 {m:5.1f} dB | 下行 {stats['down_in']:4d} 包 丟 {stats['down_lost']:3d}"
                  f" 緩衝剩 {down.free_percent():3d}% | 上行 {stats['up_in']:3d} 包 丟 {stats['up_lost']:3d}"
                  f" 緩衝剩 {up.free_percent():3d}%")
            for k in stats:
                stats[k] = 0


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass

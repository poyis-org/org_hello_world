import struct

with open('log_3.ulg', 'rb') as f:
    head = f.read(16)
    assert head[:7] == b'ULog\x01\x12\x35', '不是 ULog'
    version, t0 = head[7], struct.unpack('<Q', head[8:])[0]
    print(f'版本 {version}，開檔時飛控已開機 {t0 / 1e6:.1f} 秒')
    size, kind = struct.unpack('<HB', f.read(3))
    print(f'第一個訊息：{chr(kind)}，{size} 位元組')   # 應該是 B

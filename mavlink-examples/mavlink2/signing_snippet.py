import hashlib
key = hashlib.sha256(b"my-secret-passphrase").digest()   # 32 bytes
m.setup_signing(key, sign_outgoing=True)                  # m 是 mavutil 連線

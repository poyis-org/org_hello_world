import asyncio
from mavsdk_grpc import System

async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    entries = await drone.log_files.get_entries()
    for e in entries:
        print(f"#{e.id:<3d} {e.size_bytes / 1e6:7.2f} MB  {e.date}")

    latest = entries[-1]
    path = f"log_{latest.id}.ulg"
    shown = -1
    async for p in drone.log_files.download_log_file(latest, path):
        pct = int(p.progress * 100)
        if pct // 10 != shown // 10:       # 每 10% 印一次
            print(f"  {pct}%")
            shown = pct
    print("下載完成 →", path)

asyncio.run(main())

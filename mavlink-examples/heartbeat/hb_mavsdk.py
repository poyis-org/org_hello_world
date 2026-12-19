import asyncio
from mavsdk_grpc import System

async def watch_link(drone):
    async for state in drone.core.connection_state():
        print("連上" if state.is_connected else "斷線")

async def watch_mode(drone):
    async for mode in drone.telemetry.flight_mode():
        print("模式：", mode)          # 重連後看這裡確認失效保護做了什麼

async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    await asyncio.gather(watch_link(drone), watch_mode(drone))

asyncio.run(main())

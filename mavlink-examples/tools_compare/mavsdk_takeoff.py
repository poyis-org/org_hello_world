import asyncio
from mavsdk_grpc import System

async def main():
    # 1. 連線：等 MAVSDK 回報已經接上飛控
    drone = System()
    await drone.connect(system_address='udpin://0.0.0.0:14540')
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    # 2. 解鎖、起飛：一個動作一行
    await drone.action.arm()
    await drone.action.takeoff()

asyncio.run(main())

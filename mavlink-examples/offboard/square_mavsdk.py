import asyncio
from mavsdk_grpc import System
from mavsdk_grpc.offboard import OffboardError, PositionNedYaw

# 北(m), 東(m), 下(m), 機頭方向(度，0 = 朝北)
SQUARE = [
    (0.0, 0.0, -5.0, 0.0),     # ① 原地爬到 5 公尺
    (5.0, 0.0, -5.0, 0.0),     # ②
    (5.0, 5.0, -5.0, 90.0),    # ③
    (0.0, 5.0, -5.0, 180.0),   # ④
    (0.0, 0.0, -5.0, 270.0),   # 回到 ①
]

async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    # 1. 等連上
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    # 2. 等定位好
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            break

    # 3. 解鎖
    await drone.action.arm()

    # 4. 先給目標點，再切 Offboard（鐵則：先送再切）
    await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, 0.0, 0.0))
    try:
        await drone.offboard.start()
    except OffboardError as e:
        print("切不進 Offboard：", e)
        await drone.action.disarm()
        return

    # 5. 換目標，每個角停 5 秒
    for north, east, down, yaw in SQUARE:
        await drone.offboard.set_position_ned(
            PositionNedYaw(north, east, down, yaw))
        await asyncio.sleep(5)

    # 6. 收工：離開 Offboard，降落
    await drone.offboard.stop()
    await drone.action.land()

asyncio.run(main())

import asyncio
import time
from mavsdk_grpc import System
from mavsdk_grpc.telemetry import TelemetryError


async def count_updates(stream, seconds=5.0):
    '''數 seconds 秒內收到幾次更新，換算成 Hz。'''
    n, end = 0, time.monotonic() + seconds
    async for _ in stream:
        n += 1
        if time.monotonic() >= end:
            break
    return n / seconds


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            break

    before = await count_updates(drone.telemetry.attitude_euler())
    print(f"調整前：{before:.1f} Hz")

    try:
        await drone.telemetry.set_rate_attitude_euler(50.0)
    except TelemetryError as e:
        print("設定失敗：", e._result.result)

    after = await count_updates(drone.telemetry.attitude_euler())
    print(f"調整後：{after:.1f} Hz")


asyncio.run(main())

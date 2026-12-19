import asyncio
import time
from mavsdk_grpc import System
from mavsdk_grpc.telemetry import TelemetryError


async def count_updates(stream, seconds=5.0):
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

    t = drone.telemetry
    # (名稱, 設頻率的函式, 要的 Hz, 對應的訂閱)
    plan = [
        ("position", t.set_rate_position, 20.0, t.position),
        ("attitude", t.set_rate_attitude_euler, 50.0, t.attitude_euler),
        ("imu", t.set_rate_imu, 100.0, t.imu),
    ]
    for name, set_rate, hz, _ in plan:
        try:
            await set_rate(hz)
            print(f"{name}: 已要求 {hz} Hz")
        except TelemetryError as e:
            print(f"{name}: 設定失敗 {e._result.result}")

    # 三個訂閱一起量，彼此不會互相擋住
    results = await asyncio.gather(
        *(count_updates(stream()) for _, _, _, stream in plan))
    for (name, _, hz, _), got in zip(plan, results):
        print(f"{name:10s} 要 {hz:5.1f} Hz，收到 {got:5.1f} Hz")


asyncio.run(main())

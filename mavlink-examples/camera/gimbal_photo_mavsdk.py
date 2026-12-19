"""用 MAVSDK 轉雲台並拍照（2026-12-19 用 mavsdk-grpc 4.5.0 在 PX4 v1.17.0 SITL 跑過，模擬裡沒有 v2 相機）"""
import asyncio

from mavsdk_grpc import System
from mavsdk_grpc.gimbal import ControlMode, GimbalMode, SendMode


async def first(stream, ok, timeout=5):
    """從一個訂閱裡拿第一個符合條件的值，逾時回傳 None"""
    async def _get():
        async for v in stream:
            if ok(v):
                return v
    try:
        return await asyncio.wait_for(_get(), timeout)
    except asyncio.TimeoutError:
        return None


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    await first(drone.core.connection_state(), lambda s: s.is_connected, 30)

    # 雲台：拿控制權、朝下、等一下
    gl = await first(drone.gimbal.gimbal_list(), lambda g: len(g.gimbals) > 0)
    if gl is None:
        print("找不到雲台，檢查 MNT_MODE_IN")
        return
    gid = gl.gimbals[0].gimbal_id
    await drone.gimbal.take_control(gid, ControlMode.PRIMARY)
    await drone.gimbal.set_angles(gid, 0.0, -90.0, 0.0,
                                  GimbalMode.YAW_FOLLOW, SendMode.ONCE)
    await asyncio.sleep(3)

    # 相機：只認得相機協定 v2 的相機
    cl = await first(drone.camera.camera_list(), lambda c: len(c.cameras) > 0)
    if cl is None:
        print("沒有 v2 相機，MAVSDK 的 camera 外掛用不上，改用飛控觸發")
    else:
        cam = cl.cameras[0].component_id
        waiting = asyncio.ensure_future(first(drone.camera.capture_info(), lambda i: True))
        await drone.camera.take_photo(cam)
        info = await waiting
        if info:
            print(f"第 {info.index} 張，成功={info.is_success}，檔案 {info.file_url}")

    await drone.gimbal.release_control(gid)


asyncio.run(main())

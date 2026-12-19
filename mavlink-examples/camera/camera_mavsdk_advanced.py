"""MAVSDK 進階：雲台速度與 ROI、相機設定、定時拍照、儲存與串流（2026-12-19 用 mavsdk-grpc 4.5.0 在 PX4 v1.17.0 SITL 跑過雲台部分；模擬裡沒有 v2 相機，相機部分沒走到）"""
import asyncio

from mavsdk_grpc import System
from mavsdk_grpc.camera import Mode, Option, Setting
from mavsdk_grpc.gimbal import ControlMode, GimbalMode, SendMode


async def first(stream, ok=lambda v: True, timeout=5):
    """從訂閱拿第一個符合條件的值，逾時回傳 None"""
    async def _get():
        async for v in stream:
            if ok(v):
                return v
    try:
        return await asyncio.wait_for(_get(), timeout)
    except asyncio.TimeoutError:
        return None


async def gimbal_demo(drone):
    gl = await first(drone.gimbal.gimbal_list(), lambda g: len(g.gimbals) > 0)
    if gl is None:
        print("找不到雲台")
        return
    gid = gl.gimbals[0].gimbal_id
    await drone.gimbal.take_control(gid, ControlMode.PRIMARY)

    # 背景印雲台姿態（相對機頭的歐拉角）
    async def watch():
        async for a in drone.gimbal.attitude():
            e = a.euler_angle_forward
            print(f"  雲台 pitch {e.pitch_deg:6.1f}  yaw {e.yaw_deg:6.1f}")
            await asyncio.sleep(0.5)
    watcher = asyncio.ensure_future(watch())

    # 速度控制：每秒 20 度往右轉 3 秒，再停下
    await drone.gimbal.set_angular_rates(gid, 0.0, 0.0, 20.0,
                                         GimbalMode.YAW_FOLLOW, SendMode.STREAM)
    await asyncio.sleep(3)
    await drone.gimbal.set_angular_rates(gid, 0.0, 0.0, 0.0,
                                         GimbalMode.YAW_FOLLOW, SendMode.ONCE)

    # ROI：鏡頭一直對著地面上一點（緯度、經度、海拔高度公尺）
    await drone.gimbal.set_roi_location(gid, 47.3977, 8.5456, 488.0)
    await asyncio.sleep(5)

    # 回到朝下，YAW_LOCK = 鎖定方位，不跟機頭轉
    await drone.gimbal.set_angles(gid, 0.0, -90.0, 0.0,
                                  GimbalMode.YAW_LOCK, SendMode.ONCE)
    await asyncio.sleep(2)
    watcher.cancel()
    await drone.gimbal.release_control(gid)


async def camera_demo(drone):
    cl = await first(drone.camera.camera_list(), lambda c: len(c.cameras) > 0)
    if cl is None:
        print("沒有相機協定 v2 的相機")
        return
    cam = cl.cameras[0].component_id

    # 儲存空間
    st = await first(drone.camera.storage())
    if st:
        print(f"儲存：剩 {st.available_storage_mib:.0f} MiB / 共 {st.total_storage_mib:.0f} MiB")

    # 目前設定與每個設定可選的值（來自相機定義檔）
    cur = await first(drone.camera.current_settings())
    opts = await first(drone.camera.possible_setting_options())
    if cur:
        for s in cur.current_settings:
            print(f"  {s.setting_id} = {s.option.option_id}")
    if opts:
        for so in opts.setting_options:
            print(f"  {so.setting_id} 可選：{[o.option_id for o in so.options]}")

    # 改一個設定：參數名稱與值都要照相機定義檔，這裡只是示範
    await drone.camera.set_setting(cam, Setting("CAM_EV", "", Option("1.0", ""), False))

    # 照相模式 → 定時拍照 5 張
    await drone.camera.set_mode(cam, Mode.PHOTO)
    count = 0
    async def collect():
        nonlocal count
        async for info in drone.camera.capture_info():
            count += 1
            p = info.position
            print(f"  第 {info.index} 張 {p.latitude_deg:.6f},{p.longitude_deg:.6f} 成功={info.is_success}")
    collector = asyncio.ensure_future(collect())
    await drone.camera.start_photo_interval(cam, 2.0)
    await asyncio.sleep(10.5)
    await drone.camera.stop_photo_interval(cam)
    await asyncio.sleep(1)
    collector.cancel()
    print(f"收到 {count} 張")

    # 影像串流資訊
    vs = await first(drone.camera.video_stream_info())
    if vs:
        print(f"串流：{vs.video_stream_info.settings.uri}")

    # 變焦（需要相機支援；範圍是 0～100 百分比）
    try:
        await drone.camera.zoom_range(cam, 50.0)
    except Exception as e:
        print("變焦失敗：", e)


async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    await first(drone.core.connection_state(), lambda s: s.is_connected, 30)
    await gimbal_demo(drone)
    await camera_demo(drone)


asyncio.run(main())

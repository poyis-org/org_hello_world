import math
from pymavlink import mavutil

C = mavutil.mavlink
NAN = float("nan")
FRAME = C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT


def spacing(sensor_w, sensor_h, focal, alt, front=0.75, side=0.65):
    """回傳（拍照間距, 航線間距），單位公尺"""
    across = sensor_w * alt / focal
    along = sensor_h * alt / focal
    return along * (1 - front), across * (1 - side)


def offset(lat, lon, north_m, east_m):
    """小範圍平面近似：從 (lat, lon) 移動幾公尺"""
    dlat = north_m / 111_320.0
    dlon = east_m / (111_320.0 * math.cos(math.radians(lat)))
    return lat + dlat, lon + dlon


def item(cmd, p1=0, p2=0, p3=0, p4=0, lat=0.0, lon=0.0, alt=0.0):
    return dict(command=cmd, frame=FRAME, params=(p1, p2, p3, p4),
                x=int(lat * 1e7), y=int(lon * 1e7), z=alt)


def survey(lat0, lon0, width_e, height_n, alt, trig_dist, line_gap):
    """以 (lat0, lon0) 為西南角、向東 width_e、向北 height_n 公尺的矩形"""
    items = [item(C.MAV_CMD_NAV_TAKEOFF, lat=lat0, lon=lon0, alt=alt),
             item(C.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, -90, 0, NAN, NAN, 0)]
    n_lines = math.ceil(width_e / line_gap) + 1   # 最後一條貼東邊
    for i in range(n_lines):
        east = min(i * line_gap, width_e)
        south = offset(lat0, lon0, 0, east)
        north = offset(lat0, lon0, height_n, east)
        a, b = (south, north) if i % 2 == 0 else (north, south)
        items.append(item(C.MAV_CMD_NAV_WAYPOINT, lat=a[0], lon=a[1], alt=alt))
        if i == 0:
            items.append(item(C.MAV_CMD_DO_SET_CAM_TRIGG_DIST, trig_dist, 0, 1))
        items.append(item(C.MAV_CMD_NAV_WAYPOINT, lat=b[0], lon=b[1], alt=alt))
    items += [item(C.MAV_CMD_DO_SET_CAM_TRIGG_DIST, 0),
              item(C.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 0, 0, NAN, NAN, 0),
              item(C.MAV_CMD_NAV_RETURN_TO_LAUNCH)]
    return items


trig, gap = spacing(13.2, 8.8, 8.8, 80)          # 20 m, 42 m
plan = survey(47.397742, 8.545594, 200, 300, 80, trig, gap)
print(f"{len(plan)} 個任務項目，拍照間距 {trig:.1f} m，航線間距 {gap:.1f} m")

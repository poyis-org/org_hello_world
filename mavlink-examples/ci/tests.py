"""Test definitions for ci/runner.py.

Every command below is the command the tutorial tells the reader to run, unless a
comment says otherwise. "doc" names the tutorial the example comes from.
"""

INSERT_REPOSITION = (
    "python3 - <<'EOF'\n"
    "src = open('arm_takeoff_land.py', encoding='utf-8').read()\n"
    "snip = open('reposition_snippet.py', encoding='utf-8').read()\n"
    "marker = '# 5. '\n"
    "assert marker in src\n"
    "open('arm_takeoff_land_reposition.py', 'w', encoding='utf-8').write(src.replace(marker, snip + '\\n' + marker, 1))\n"
    "EOF"
)

BASICS = [
    dict(name="mavlink2_first_program", dir="mavlink2", doc="MAVLink 2 入門", cmd="python3 first_program.py", timeout=90),
    dict(name="tools_pymavlink_takeoff", dir="tools_compare", doc="pymavlink、MAVSDK、MAVROS 怎麼選",
         cmd="python3 pymavlink_takeoff.py", timeout=90),
    dict(name="tools_mavsdk_takeoff", dir="tools_compare", doc="pymavlink、MAVSDK、MAVROS 怎麼選",
         cmd="python3 mavsdk_takeoff.py", timeout=120),
    dict(name="command_arm_takeoff_land", dir="command", doc="指令協定入門", cmd="python3 arm_takeoff_land.py", timeout=180),
    # The tutorial says: insert the COMMAND_INT snippet between step 4 and step 5.
    dict(name="command_reposition", dir="command", doc="指令協定入門", pre=[INSERT_REPOSITION],
         cmd="python3 arm_takeoff_land_reposition.py", timeout=200),
    dict(name="command_sender", dir="command", doc="指令協定深入", cmd="python3 command_sender.py", timeout=180),
    dict(name="offboard_square_mavsdk", dir="offboard", doc="Offboard 控制入門", cmd="python3 square_mavsdk.py", timeout=200),
    dict(name="offboard_pymavlink", dir="offboard", doc="Offboard 控制深入", cmd="python3 offboard_pymavlink.py", timeout=150),
    dict(name="sitl_smoke", dir="sitl", doc="SITL 測試環境入門", cmd="python3 sitl_smoke.py; echo \"結束碼 $?\"", timeout=200),
    dict(name="mission_upload", dir="mission", doc="航點任務入門", cmd="python3 upload_mission.py", timeout=300),
    dict(name="mission_plan_to_items", dir="mission", doc="航點任務深入", sitl=False,
         pre=["cp example.plan my.plan"],
         cmd="python3 -c \"exec(open('plan_to_items.py', encoding='utf-8').read()); import pprint; pprint.pprint(items)\"",
         timeout=30),
]

PARAM_STREAM = [
    dict(name="param_basics", dir="param", doc="參數協定入門", cmd="python3 param_basics.py", timeout=150),
    dict(name="param_mavsdk", dir="param", doc="參數協定入門", cmd="python3 param_mavsdk.py", timeout=150),
    dict(name="param_client", dir="param", doc="參數協定深入", cmd="python3 param_client.py", timeout=150),
    dict(name="stream_basics", dir="stream", doc="訊息串流與頻率入門", cmd="python3 stream_basics.py", timeout=150),
    dict(name="stream_mavsdk", dir="stream", doc="訊息串流與頻率入門", cmd="python3 stream_mavsdk.py", timeout=150),
    # runs until Ctrl-C; the runner sends SIGINT at the timeout, which triggers restore()
    dict(name="stream_manager", dir="stream", doc="訊息串流與頻率深入", cmd="python3 stream_manager.py",
         timeout=40, expect_timeout=True),
    dict(name="stream_manager_mavsdk", dir="stream", doc="訊息串流與頻率深入", cmd="python3 stream_manager_mavsdk.py", timeout=150),
]

GEOFENCE_HEARTBEAT = [
    dict(name="geofence_pytest", dir="geofence", doc="地理圍欄與集結點深入", sitl=False,
         cmd="python3 -m pytest -v test_plan_tool.py", timeout=60),
    dict(name="geofence_plan_check", dir="geofence", doc="地理圍欄與集結點深入", sitl=False,
         cmd="python3 plan_tool.py check plan.json --home 47.397742 8.545594", timeout=30),
    dict(name="geofence_plan_tool_sitl", dir="geofence", doc="地理圍欄與集結點深入",
         cmd="python3 plan_tool.py upload plan.json && python3 plan_tool.py download > onboard.json"
             " && cat onboard.json && python3 plan_tool.py clear", timeout=180, collect=["onboard.json"]),
    dict(name="geofence_upload", dir="geofence", doc="地理圍欄與集結點入門", cmd="python3 fence_rally_upload.py", timeout=120),
    dict(name="geofence_fly_out", dir="geofence", doc="地理圍欄與集結點入門",
         cmd="python3 fence_rally_upload.py && python3 fly_out.py", timeout=400),
    # hb_monitor.py: typing p + Enter stops/starts the GCS heartbeat
    dict(name="heartbeat_monitor", dir="heartbeat", doc="心跳與斷線處理入門",
         cmd="(sleep 15; echo p; sleep 25; echo p; sleep 10) | python3 hb_monitor.py",
         timeout=65, expect_timeout=True),
    dict(name="heartbeat_datalink_loss", dir="heartbeat", doc="心跳與斷線處理深入",
         cmd="python3 test_datalink_loss.py", timeout=420),
    dict(name="heartbeat_mavsdk", dir="heartbeat", doc="心跳與斷線處理深入",
         cmd="python3 hb_mavsdk.py", timeout=40, expect_timeout=True),
]

RADIO_EVENTS = [
    dict(name="radio_pytest", dir="radio", doc="數傳電台與鏈路品質深入", sitl=False,
         cmd="python3 -m pytest -v test_linkq.py", timeout=60),
    dict(name="radio_monitor_fake", dir="radio", doc="數傳電台與鏈路品質入門",
         helpers=["python3 fake_radio.py"], cmd="python3 radio_monitor.py udpin:0.0.0.0:14540",
         timeout=40, expect_timeout=True),
    dict(name="radio_link_sim_adapt", dir="radio", doc="數傳電台與鏈路品質深入",
         helpers=["python3 link_sim.py --period 60"], cmd="python3 link_adapt.py udpin:0.0.0.0:14551",
         timeout=90, expect_timeout=True),
    dict(name="events_pytest", dir="events", doc="事件與元件中繼資料深入", sitl=False,
         cmd="python3 -m pytest -v test_events.py", timeout=60),
    dict(name="events_hello", dir="events", doc="事件與元件中繼資料入門", cmd="python3 events_hello.py",
         after_sitl=["$PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 status || true"],
         timeout=35, expect_timeout=True),
    dict(name="events_fetch_metadata", dir="events", doc="事件與元件中繼資料深入",
         cmd="python3 fetch_metadata.py && ls -la metadata", timeout=300),
    dict(name="events_listen", dir="events", doc="事件與元件中繼資料深入",
         cmd="python3 fetch_metadata.py && ls metadata && timeout -s INT 40 python3 events_listen.py --meta metadata/events.json --drop 0.3",
         timeout=360),
]

FTP_LOG = [
    # a flight first, so the logger has written something (SDLOG_MODE 0 = from arm to disarm)
    dict(name="ftp_make_flight_log", dir="sitl", doc="(準備)", cmd="python3 sitl_smoke.py", timeout=200),
    dict(name="ftp_download_log", dirs=["ftp"], doc="MAVFTP 與飛行日誌入門",
         cmd="python3 download_log.py && ls -la *.ulg && cp \"$(ls log_*.ulg | head -1)\" log_3.ulg"
             " && python3 read_ulog.py && python3 ulog_header.py",
         timeout=400),
    dict(name="ftp_download_log_mavsdk", dir="ftp", doc="MAVFTP 與飛行日誌入門", cmd="python3 download_log_mavsdk.py && ls -la *.ulg", timeout=400),
    dict(name="ftp_mavftp_download", dir="ftp", doc="MAVFTP 與飛行日誌深入", cmd="python3 mavftp_download.py", timeout=400),
    dict(name="ftp_mavftp_download_rootfs_log", dir="ftp", doc="MAVFTP 與飛行日誌深入 (SITL 路徑)",
         cmd="python3 mavftp_download.py log; python3 mavftp_download.py /log", timeout=400),
    dict(name="ftp_log_stream", dir="ftp", doc="MAVFTP 與飛行日誌深入", cmd="python3 log_stream.py; ls -la stream.ulg",
         timeout=45, expect_timeout=True),
    dict(name="ftp_mavsdk", dir="ftp", doc="MAVFTP 與飛行日誌深入", cmd="python3 ftp_mavsdk.py", timeout=300),
]

TOOLS_MISC = [
    # the SITL deep-dive's pytest skeleton launches its own PX4
    dict(name="sitl_pytest", dir="sitl", doc="SITL 測試環境深入", sitl=False,
         env={"PX4_SIM_SPEED_FACTOR": "4"}, cmd="python3 -m pytest -v", timeout=600),
    dict(name="sitl_pytest_speed1", dir="sitl", doc="SITL 測試環境深入", sitl=False,
         cmd="python3 -m pytest -v", timeout=600),
    dict(name="signing_by_hand", dir="signing", doc="MAVLink 安全與簽章深入", sitl=False,
         cmd="python3 sign_by_hand.py", timeout=30),
    dict(name="custom_msg_pymavlink", dirs=["custom_msg", "mavlink2"], doc="自訂 MAVLink 訊息入門 / MAVLink 2 深入", sitl=False,
         pre=["git clone --depth 1 https://github.com/mavlink/mavlink.git mavlink_repo"],
         cmd=("set -e; cp mydrone.xml my_dialect.xml mavlink_repo/message_definitions/v1.0/; "
              "cd mavlink_repo/message_definitions/v1.0; "
              "python3 -m pymavlink.tools.mavgen --lang=Python --wire-protocol=2.0 --output=mydrone.py mydrone.xml; "
              "cp mydrone.py \"$(python3 -c 'import pymavlink.dialects.v20 as d, os; print(os.path.dirname(d.__file__))')\"/; "
              "python3 -c \"from pymavlink.dialects.v20 import mydrone as d; print(d.MAVLINK_MSG_ID_BATTERY_MINI)\"; "
              "python3 -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0 --output=generated my_dialect.xml; "
              "python3 -m pymavlink.tools.mavgen --lang=Python --wire-protocol=2.0 --output=my_dialect.py my_dialect.xml; "
              "ls generated | head; cd ../../..; "
              "(sleep 2; timeout -s INT 6 python3 sender.py) & timeout -s INT 10 python3 receiver.py; wait; true"),
         timeout=180),
    dict(name="router_fleet", dir="router", doc="多機與網路路由入門", instances=[1, 2, 3],
         helpers=["mavlink-routerd -c fleet.conf"], cmd="python3 fleet.py", timeout=60),
]

GROUPS = {
    "basics": BASICS,
    "param_stream": PARAM_STREAM,
    "geofence_heartbeat": GEOFENCE_HEARTBEAT,
    "radio_events": RADIO_EVENTS,
    "ftp_log": FTP_LOG,
    "tools_misc": TOOLS_MISC,
}

# ROS 2 Humble runs in a container on the host network (see ci/ros_setup.sh);
# PX4 SITL runs on the host. The work directory is mounted at the same path.
ROS = "source /opt/ros/humble/setup.bash && source /ws_px4/install/setup.bash"
PX4C = "$PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0"


def in_ros(cmd):
    return f"docker exec -w \"$PWD\" ros bash -c '{ROS} && {cmd}'"


AGENT = in_ros("MicroXRCEAgent udp4 -p 8888")
MAVROS = in_ros("ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580")
KILL_ROS = ["docker exec ros pkill -INT -f MicroXRCEAgent || true", "docker exec ros pkill -INT -f mavros || true",
            "docker exec ros pkill -INT -f hello_dds || true", "sleep 2"]

ROS2 = [
    dict(name="ros2_topic_list", dir="ros2", doc="MAVLink 與 ROS 2 入門", helpers=[AGENT], helper_delay=15,
         cmd=in_ros("timeout 20 ros2 topic list") + "; grep -E 'synchronized|data writer' $TEST_LOGDIR/px4_0.log | head -20", post=KILL_ROS, timeout=60),
    # left window: hello_dds.py (ROS 2), right window: mavlink_watch.py (MAVLink); then commander takeoff / land
    dict(name="ros2_side_by_side", dir="ros2", doc="MAVLink 與 ROS 2 入門", helper_delay=12,
         helpers=[AGENT, in_ros("timeout -s INT 75 python3 hello_dds.py"),
                  f"sleep 20; {PX4C} takeoff; sleep 25; {PX4C} land"],
         cmd="timeout -s INT 70 python3 mavlink_watch.py", post=KILL_ROS, timeout=90),
    dict(name="ros2_offboard_dds", dir="ros2", doc="MAVLink 與 ROS 2 深入", helpers=[AGENT], helper_delay=10,
         cmd=in_ros("timeout -s INT 150 python3 offboard_dds.py"), post=KILL_ROS, timeout=170),
    dict(name="ros2_pytest", dir="ros2", doc="MAVLink 與 ROS 2 深入", sitl=False,
         cmd="python3 -m pytest -v test_ros2_tools.py && python3 link_plan.py check plan_example.json"
             " && python3 link_plan.py ip 192.168.1.2 && python3 link_plan.py ip -r -1062731518", timeout=60),
    dict(name="mavros_takeoff", dir="tools_compare", doc="pymavlink、MAVSDK、MAVROS 怎麼選", helpers=[MAVROS], helper_delay=15,
         cmd=in_ros("timeout -s INT 90 python3 mavros_takeoff.py"), post=KILL_ROS, timeout=110),
    dict(name="mavros_heartbeat", dir="heartbeat", doc="心跳與斷線處理深入", helpers=[MAVROS], helper_delay=15,
         cmd=in_ros("timeout -s INT 30 python3 hb_mavros.py"), post=KILL_ROS, timeout=50),
]
GROUPS["ros2"] = ROS2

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
         cmd="(sleep 15; echo p; sleep 30; echo p; sleep 10) | python3 hb_monitor.py",
         timeout=70, expect_timeout=True, post=["grep -E 'ground station|GCS' $TEST_LOGDIR/px4_0.log"]),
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
         helpers=["python3 link_sim.py --period 60", "sleep 30; $PX4_DIR/build/px4_sitl_default/bin/px4-mavlink --instance 0 status"],
         cmd="python3 link_adapt.py udpin:0.0.0.0:14551", timeout=90, expect_timeout=True),
    # 實驗二：--air-kbps 16 --fixed-margin 25
    dict(name="radio_experiment2", dir="radio", doc="數傳電台與鏈路品質深入",
         helpers=["python3 link_sim.py --air-kbps 16 --fixed-margin 25", "sleep 30; $PX4_DIR/build/px4_sitl_default/bin/px4-mavlink --instance 0 status"],
         cmd="python3 link_adapt.py udpin:0.0.0.0:14551", timeout=50, expect_timeout=True),
    # not in the tutorial: limit the SITL GCS link to what a 57600-baud radio carries, then experiment 1 again
    dict(name="radio_link_sim_adapt_rate_limited", dir="radio", doc="數傳電台與鏈路品質深入（SITL 速率限制）",
         after_sitl=["$PX4_DIR/build/px4_sitl_default/bin/px4-mavlink --instance 0 stop -u 18570; sleep 1;"
                     " $PX4_DIR/build/px4_sitl_default/bin/px4-mavlink --instance 0 start -x -u 18570 -r 5760 -f; sleep 1"],
         helpers=["python3 link_sim.py --period 60", "sleep 30; $PX4_DIR/build/px4_sitl_default/bin/px4-mavlink --instance 0 status"],
         cmd="python3 link_adapt.py udpin:0.0.0.0:14551", timeout=90, expect_timeout=True),
    dict(name="pymavlink_dialect_probe", dir="events", doc="(診斷)",
         cmd="python3 - <<'EOF'\n"
             "import os, importlib, time, collections\n"
             "os.environ['MAVLINK20'] = '1'\n"
             "from pymavlink import mavutil\n"
             "import pymavlink\n"
             "print('pymavlink', getattr(pymavlink, '__version__', '?'), 'MAVLINK_DIALECT env', os.environ.get('MAVLINK_DIALECT'))\n"
             "for d in ['all', 'common', 'development', 'ardupilotmega']:\n"
             "    m = importlib.import_module('pymavlink.dialects.v20.' + d)\n"
             "    print(d, {n: hasattr(m, 'MAVLINK_MSG_ID_' + n) for n in ['EVENT', 'CURRENT_EVENT_SEQUENCE', 'COMPONENT_METADATA', 'COMPONENT_INFORMATION']})\n"
             "c = mavutil.mavlink_connection('udpin:0.0.0.0:14540', source_system=255, source_component=190)\n"
             "print('connection dialect module', c.mav.__class__.__module__)\n"
             "n = collections.Counter(); end = time.time() + 12; nxt = 0\n"
             "while time.time() < end:\n"
             "    if time.time() > nxt:\n"
             "        c.mav.heartbeat_send(6, 8, 0, 0, 4); nxt = time.time() + 1\n"
             "    m = c.recv_msg()\n"
             "    if m is None: time.sleep(0.01); continue\n"
             "    n[m.get_type() + ('' if m.get_type() != 'BAD_DATA' else ':' + str(getattr(m, 'reason', '')))] += 1\n"
             "print(sorted(n.items()))\n"
             "EOF", timeout=60),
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
    # not in the tutorial: check the CRC on a log that is already closed (SITL logs from boot, so the newest is still open)
    dict(name="ftp_mavftp_crc_closed_log", dir="ftp", doc="MAVFTP 與飛行日誌深入（CRC 檢查）",
         cmd="python3 - <<'EOF'\n"
             "import zlib\n"
             "from pymavlink import mavutil\n"
             "from mavftp_download import MavFtp\n"
             "m = mavutil.mavlink_connection('udpin:0.0.0.0:14540', source_system=255, source_component=191)\n"
             "m.wait_heartbeat()\n"
             "ftp = MavFtp(m)\n"
             "files = []\n"
             "for k, d, _ in ftp.list_dir('log'):\n"
             "    if k == 'D':\n"
             "        files += [(f'log/{d}/{n}', s) for kk, n, s in ftp.list_dir(f'log/{d}') if kk == 'F' and n.endswith('.ulg')]\n"
             "files.sort()\n"
             "print(files)\n"
             "path, size = files[-2]\n"
             "local = ftp.download(path, 'closed.ulg')\n"
             "remote = ftp.crc32(path)\n"
             "data = open('closed.ulg', 'rb').read()\n"
             "print('listed', size, 'downloaded', len(data))\n"
             "print('remote', hex(remote), 'doc formula', hex(local), 'plain zlib.crc32', hex(zlib.crc32(data)))\n"
             "print('MATCH' if local == remote else 'MISMATCH')\n"
             "EOF", timeout=300),
    dict(name="ftp_mavsdk_sitl_root", dir="ftp", doc="MAVFTP 與飛行日誌深入（SITL 路徑）",
         pre=["sed 's#root = \"/fs/microsd/log\"#root = \"log\"#' ftp_mavsdk.py > ftp_mavsdk_sitl.py && grep -n 'root =' ftp_mavsdk_sitl.py"],
         cmd="timeout -s KILL 200 python3 ftp_mavsdk_sitl.py", timeout=220),
    dict(name="ftp_log_stream", dir="ftp", doc="MAVFTP 與飛行日誌深入", cmd="python3 log_stream.py; ls -la stream.ulg",
         timeout=45, expect_timeout=True),
    dict(name="ftp_mavsdk", dir="ftp", doc="MAVFTP 與飛行日誌深入", cmd="python3 ftp_mavsdk.py", timeout=90),
]

TOOLS_MISC = [
    # the SITL deep-dive's pytest skeleton launches its own PX4
    dict(name="sitl_pytest", dir="sitl", doc="SITL 測試環境深入", sitl=False,
         env={"PX4_SIM_SPEED_FACTOR": "4"}, cmd="python3 -m pytest -v --basetemp=$TEST_LOGDIR/pt", timeout=600,
         post=["tail -n 60 $TEST_LOGDIR/pt/px40/px4.log", "ps aux | grep -E 'px4|mavlink' | grep -v grep"]),
    dict(name="sitl_pytest_speed1", dir="sitl", doc="SITL 測試環境深入", sitl=False,
         cmd="python3 -m pytest -v --basetemp=$TEST_LOGDIR/pt", timeout=600,
         post=["tail -n 60 $TEST_LOGDIR/pt/px40/px4.log"]),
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
              "ls generated | head; cd ../../..; set +e; "
              "(sleep 2; timeout -s INT 6 python3 sender.py) & timeout -s INT 10 python3 receiver.py; wait; exit 0"),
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

# Round 3: pymavlink from PyPI (2.4.50) has no EVENT / COMPONENT_METADATA, so build a dialect
# from mavlink/mavlink master common.xml and point pymavlink at it with MAVLINK_DIALECT.
GEN_DIALECT = ("git clone -q --depth 1 https://github.com/mavlink/mavlink.git mavlink_repo && "
               "python3 -m pymavlink.tools.mavgen --lang=Python3 --wire-protocol=2.0 "
               "--output=\"$(python3 -c 'import pymavlink.dialects.v20 as d, os; print(os.path.dirname(d.__file__))')\"/px4common.py "
               "mavlink_repo/message_definitions/v1.0/common.xml >/dev/null && "
               "MAVLINK_DIALECT=px4common python3 -c \"from pymavlink import mavutil; print('EVENT id', mavutil.mavlink.MAVLINK_MSG_ID_EVENT, 'COMPONENT_METADATA id', mavutil.mavlink.MAVLINK_MSG_ID_COMPONENT_METADATA)\"")
ROUND3 = [
    dict(name="events_hello_dialect", dir="events", doc="事件與元件中繼資料入門", pre=[GEN_DIALECT],
         env={"MAVLINK_DIALECT": "px4common"}, cmd="python3 events_hello.py",
         after_sitl=["sleep 8", "$PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 arm || true",
                     "sleep 3", "$PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 disarm || true"],
         timeout=40, expect_timeout=True),
    dict(name="events_fetch_metadata_dialect", dir="events", doc="事件與元件中繼資料深入", pre=[GEN_DIALECT],
         env={"MAVLINK_DIALECT": "px4common"}, cmd="python3 fetch_metadata.py && ls -la metadata", timeout=300),
    dict(name="events_listen_dialect", dir="events", doc="事件與元件中繼資料深入", pre=[GEN_DIALECT],
         env={"MAVLINK_DIALECT": "px4common"},
         cmd="python3 fetch_metadata.py && ls metadata && (sleep 15; $PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 arm; sleep 3;"
             " $PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 disarm) & timeout -s INT 40 python3 events_listen.py --meta metadata/events.json --drop 0.3; wait",
         timeout=360),
    dict(name="ftp_make_flight_log_r3", dir="sitl", doc="(準備)", cmd="python3 sitl_smoke.py", timeout=200),
    dict(name="ftp_mavsdk_probe", dir="ftp", doc="MAVFTP 與飛行日誌深入（MAVSDK 介面）",
         cmd="timeout -s KILL 60 python3 - <<'EOF'\n"
             "import asyncio\n"
             "from mavsdk_grpc import System\n"
             "async def main():\n"
             "    d = System()\n"
             "    await d.connect(system_address='udpin://0.0.0.0:14540')\n"
             "    async for s in d.core.connection_state():\n"
             "        if s.is_connected: break\n"
             "    l = await d.ftp.list_directory('log')\n"
             "    print(type(l), [a for a in dir(l) if not a.startswith('_')])\n"
             "    print(repr(l)[:600])\n"
             "asyncio.run(main())\n"
             "import os; os._exit(0)\n"
             "EOF", timeout=80),
    dict(name="sitl_pytest_rootfs", dir="sitl", doc="SITL 測試環境深入", sitl=False,
         pre=["mkdir -p $PX4_DIR/build/px4_sitl_default/rootfs"],
         cmd="python3 -m pytest -v --basetemp=$TEST_LOGDIR/pt", timeout=600),
]
GROUPS["round3"] = ROUND3

# Round 4: events_listen with the shell grouping fixed; fetch_metadata with the .xz CRC fix (run twice for the cache);
# what mavsdk-grpc's ftp.list_directory() entries look like
GEN_DIALECT_Q = GEN_DIALECT.replace("MAVLINK_DIALECT=px4common python3", "MAVLINK20=1 MAVLINK_DIALECT=px4common python3")
ROUND4 = [
    dict(name="events_fetch_metadata_twice", dir="events", doc="事件與元件中繼資料深入", pre=[GEN_DIALECT_Q],
         env={"MAVLINK_DIALECT": "px4common"}, cmd="python3 fetch_metadata.py && echo '--- second run ---' && python3 fetch_metadata.py && ls -la metadata metadata/cache",
         timeout=300),
    dict(name="events_listen_dialect2", dir="events", doc="事件與元件中繼資料深入", pre=[GEN_DIALECT_Q, "MAVLINK_DIALECT=px4common python3 fetch_metadata.py >/dev/null && ls metadata"],
         env={"MAVLINK_DIALECT": "px4common"},
         helpers=["sleep 12; $PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 arm; sleep 4;"
                  " $PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 takeoff; sleep 12;"
                  " $PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0 land"],
         cmd="timeout -s INT 50 python3 events_listen.py --meta metadata/events.json --drop 0.3", timeout=70),
    dict(name="ftp_make_flight_log_r4", dir="sitl", doc="(準備)", cmd="python3 sitl_smoke.py", timeout=200),
    dict(name="ftp_mavsdk_probe2", dir="ftp", doc="MAVFTP 與飛行日誌深入（MAVSDK 介面）",
         cmd="timeout -s KILL 60 python3 - <<'EOF'\n"
             "import asyncio, inspect\n"
             "from mavsdk_grpc import System\n"
             "from mavsdk_grpc import ftp as F\n"
             "print([n for n in dir(F) if not n.startswith('_')])\n"
             "print(inspect.signature(F.Ftp.list_directory), inspect.signature(F.Ftp.download), inspect.signature(F.Ftp.are_files_identical))\n"
             "async def main():\n"
             "    d = System()\n"
             "    await d.connect(system_address='udpin://0.0.0.0:14540')\n"
             "    async for s in d.core.connection_state():\n"
             "        if s.is_connected: break\n"
             "    l = await d.ftp.list_directory('log')\n"
             "    print('entries', type(l.entries), len(l.entries))\n"
             "    for e in list(l.entries)[:6]:\n"
             "        print(repr(e), type(e), [a for a in dir(e) if not a.startswith('_')] if not isinstance(e, str) else '')\n"
             "asyncio.run(main())\n"
             "import os; os._exit(0)\n"
             "EOF", timeout=80),
]
GROUPS["round4"] = ROUND4

# Round 5: events_listen with metadata fetched after SITL is up; the fixed ftp_mavsdk.py on SITL paths
PX4CMD = "$PX4_DIR/build/px4_sitl_default/bin/px4-commander --instance 0"
ROUND5 = [
    dict(name="events_listen_dialect3", dir="events", doc="事件與元件中繼資料深入", pre=[GEN_DIALECT_Q],
         env={"MAVLINK_DIALECT": "px4common"},
         helpers=[f"sleep 12; {PX4CMD} arm; sleep 4; {PX4CMD} takeoff; sleep 12; {PX4CMD} land"],
         cmd="python3 fetch_metadata.py >/dev/null && ls metadata && timeout -s INT 50 python3 events_listen.py --meta metadata/events.json --drop 0.3",
         timeout=80),
    dict(name="ftp_make_flight_log_r5", dir="sitl", doc="(準備)", cmd="python3 sitl_smoke.py", timeout=200),
    dict(name="ftp_mavsdk_probe3", dir="ftp", doc="MAVFTP 與飛行日誌深入（MAVSDK 介面）",
         cmd="timeout -s KILL 60 python3 - <<'EOF'\n"
             "import asyncio\n"
             "from mavsdk_grpc import System\n"
             "from mavsdk_grpc.ftp import FilesystemEntry\n"
             "print(list(FilesystemEntry.EntryType))\n"
             "async def main():\n"
             "    d = System()\n"
             "    await d.connect(system_address='udpin://0.0.0.0:14540')\n"
             "    async for s in d.core.connection_state():\n"
             "        if s.is_connected: break\n"
             "    for path in ('log',):\n"
             "        l = await d.ftp.list_directory(path)\n"
             "        for e in l.entries: print(path, repr(e.name), e.entry_type, e.size_bytes)\n"
             "        day = sorted(e.name for e in l.entries)[-1]\n"
             "        l2 = await d.ftp.list_directory(path + '/' + day)\n"
             "        for e in l2.entries: print(day, repr(e.name), e.entry_type, e.size_bytes)\n"
             "asyncio.run(main())\n"
             "import os; os._exit(0)\n"
             "EOF", timeout=80),
    dict(name="ftp_mavsdk_fixed_sitl", dir="ftp", doc="MAVFTP 與飛行日誌深入",
         pre=["sed 's#root = \"/fs/microsd/log\"#root = \"log\"#' ftp_mavsdk.py > ftp_mavsdk_sitl.py && grep -n 'root =' ftp_mavsdk_sitl.py"],
         cmd="timeout -s KILL 150 python3 ftp_mavsdk_sitl.py > out.txt 2>&1; echo \"exit status $?\"; tail -5 out.txt; ls -la *.ulg", timeout=170),
    dict(name="ftp_mavsdk_fixed_closed_log", dir="ftp", doc="MAVFTP 與飛行日誌深入（CRC，已關閉的日誌）",
         pre=["sed -e 's#root = \"/fs/microsd/log\"#root = \"log\"#' -e 's#.endswith(\".ulg\"))\\[-1\\]#.endswith(\".ulg\"))[-2]#' ftp_mavsdk.py > ftp_mavsdk_closed.py && grep -n 'root =\\|\\[-2\\]' ftp_mavsdk_closed.py"],
         cmd="timeout -s KILL 150 python3 ftp_mavsdk_closed.py > out.txt 2>&1; echo \"exit status $?\"; tail -5 out.txt", timeout=170),
]
GROUPS["round5"] = ROUND5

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
         cmd=in_ros("ros2 node list; ros2 topic list | grep -E \"mavros/(state|cmd)\"; timeout 15 ros2 topic echo --once /mavros/state; ros2 topic info -v /mavros/state | head -40; timeout -s INT 90 python3 mavros_takeoff.py"), post=KILL_ROS, timeout=110),
    dict(name="mavros_heartbeat", dir="heartbeat", doc="心跳與斷線處理深入", helpers=[MAVROS], helper_delay=15,
         cmd=in_ros("timeout -s INT 30 python3 hb_mavros.py"), post=KILL_ROS, timeout=50),
]
GROUPS["ros2"] = ROS2

# Round 3: find where MAVROS (apt ros-humble-mavros) puts its topics, and retry with namespace:=mavros
MAVROS_NS = in_ros("ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14580 namespace:=mavros")
ROS2_MAVROS = [
    dict(name="mavros_topics_default", dir="tools_compare", doc="pymavlink、MAVSDK、MAVROS 怎麼選", helpers=[MAVROS], helper_delay=20,
         cmd=in_ros("ros2 launch mavros px4.launch --show-args; ros2 pkg xml mavros | grep -m1 version; "
                    "ros2 topic list | grep -iE \"state|arming|set_mode|battery\"; ros2 service list | grep -iE \"arming|set_mode\""),
         post=KILL_ROS, timeout=60),
    dict(name="mavros_takeoff_ns", dir="tools_compare", doc="pymavlink、MAVSDK、MAVROS 怎麼選", helpers=[MAVROS_NS], helper_delay=20,
         cmd=in_ros("ros2 topic list | grep -iE \"mavros/(state|cmd)\"; timeout 15 ros2 topic echo --once /mavros/state; "
                    "timeout -s INT 60 python3 mavros_takeoff.py; sleep 8; timeout 10 ros2 topic echo --once /mavros/state"),
         post=KILL_ROS, timeout=120),
    dict(name="mavros_heartbeat_ns", dir="heartbeat", doc="心跳與斷線處理深入", helpers=[MAVROS_NS], helper_delay=20,
         cmd=in_ros("timeout -s INT 30 python3 hb_mavros.py"), post=KILL_ROS, timeout=50),
]
GROUPS["ros2_mavros"] = ROS2_MAVROS

# Camera & gimbal: needs a PX4 build with Gazebo Harmonic (gz_x500_gimbal), see the extra workflow.
BIN = "$PX4_DIR/build/px4_sitl_default/bin"
GZ = dict(model="gz_x500_gimbal")
GIMBAL_FN = (
    "python3 - <<'EOF'\n"
    "import time\n"
    "from pymavlink import mavutil\n"
    "from gimbal_rate import set_angle, set_rate\n"
    "m = mavutil.mavlink_connection('udpin:0.0.0.0:14540', source_system=255, source_component=191)\n"
    "m.wait_heartbeat()\n"
    "m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, 0, 255, 191, -1, -1, 0, 0, 0)\n"
    "print('configure ack', m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3))\n"
    "for f, a in ((set_angle, (-45, 0)), (set_rate, (10, 0)), (set_angle, (0, 0))):\n"
    "    end = time.time() + 4\n"
    "    while time.time() < end:\n"
    "        f(m, *a); time.sleep(0.1)\n"
    "    st = m.recv_match(type='GIMBAL_DEVICE_ATTITUDE_STATUS', blocking=True, timeout=2)\n"
    "    w, x, y, z = st.q\n"
    "    import math\n"
    "    print(f.__name__, a, 'pitch %.1f yaw %.1f deg' % (math.degrees(math.asin(max(-1, min(1, 2*(w*y - z*x))))), math.degrees(math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))), 'flags', st.flags)\n"
    "EOF"
)
PARAM_EXT_FN = (
    "python3 - <<'EOF'\n"
    "from pymavlink import mavutil\n"
    "from param_ext import read_all\n"
    "m = mavutil.mavlink_connection('udpin:0.0.0.0:14540', source_system=255, source_component=191)\n"
    "m.wait_heartbeat()\n"
    "print(read_all(m, 100))\n"
    "EOF"
)
CAMERA_GZ = [
    dict(name="survey_mission_offline", dir="camera", doc="相機與雲台深入", sitl=False, cmd="python3 survey_mission.py", timeout=30),
    dict(name="gz_gimbal_shell", dir="camera", doc="相機與雲台入門", **GZ, timeout=60,
         cmd=f"{BIN}/px4-gimbal --instance 0 status; {BIN}/px4-gimbal --instance 0 test pitch -45; sleep 3;"
             f" {BIN}/px4-gimbal --instance 0 status; {BIN}/px4-gimbal --instance 0 test pitch 0;"
             f" {BIN}/px4-param --instance 0 show MNT_MODE_IN; {BIN}/px4-param --instance 0 show MNT_MODE_OUT"),
    dict(name="gz_gimbal_photo", dir="camera", doc="相機與雲台入門", **GZ, cmd="python3 gimbal_photo.py", timeout=120),
    dict(name="gz_gimbal_photo_mavsdk", dir="camera", doc="相機與雲台入門", **GZ, cmd="python3 gimbal_photo_mavsdk.py", timeout=120),
    dict(name="gz_cam_gimbal_tool", dir="camera", doc="相機與雲台深入", **GZ,
         cmd="python3 cam_gimbal_tool.py --interval 2.5 --count 10 --csv geotag.csv; cat geotag.csv", timeout=240,
         collect=["geotag.csv"]),
    dict(name="gz_gimbal_rate_functions", dir="camera", doc="相機與雲台深入", **GZ, cmd=GIMBAL_FN, timeout=90),
    dict(name="gz_param_ext", dir="camera", doc="相機與雲台深入", **GZ, cmd=PARAM_EXT_FN, timeout=60),
    dict(name="gz_camera_mavsdk_advanced", dir="camera", doc="相機與雲台深入", **GZ, cmd="python3 camera_mavsdk_advanced.py", timeout=180),
    # 入門篇：TRIG_INTERFACE 3 / TRIG_MODE 1, restart, camera_trigger test
    dict(name="gz_trigger_params", dir="camera", doc="相機與雲台入門", **GZ, timeout=60,
         cmd=f"{BIN}/px4-param --instance 0 set TRIG_INTERFACE 3; {BIN}/px4-param --instance 0 set TRIG_MODE 1; sleep 2"),
    dict(name="gz_trigger_test", dir="camera", doc="相機與雲台入門", **GZ, keep_params=True, timeout=150,
         cmd=f"{BIN}/px4-camera_trigger --instance 0 status; {BIN}/px4-camera_trigger --instance 0 test; sleep 2;"
             " python3 gimbal_photo.py"),
]
GROUPS["camera_gz"] = CAMERA_GZ

# Custom message built into PX4 (自訂 MAVLink 訊息入門, 第五步); PX4 is patched by ci/custom_msg_px4.sh
CUSTOM_MSG_PX4 = [
    dict(name="custom_msg_px4_stream", dir="custom_msg", doc="自訂 MAVLink 訊息入門",
         pre=["git clone --depth 1 https://github.com/mavlink/mavlink.git mavlink_repo",
              "cp mydrone.xml mavlink_repo/message_definitions/v1.0/ && cd mavlink_repo/message_definitions/v1.0"
              " && python3 -m pymavlink.tools.mavgen --lang=Python --wire-protocol=2.0 --output=mydrone.py mydrone.xml"
              " && cp mydrone.py \"$(python3 -c 'import pymavlink.dialects.v20 as d, os; print(os.path.dirname(d.__file__))')\"/"],
         cmd=f"{BIN}/px4-mavlink --instance 0 stream -u 14580 -s BATTERY_MINI -r 2;"
             f" {BIN}/px4-mavlink --instance 0 status streams | grep -i battery;"
             " sed 's/udpin:0.0.0.0:14600/udpin:0.0.0.0:14540/' receiver.py > receiver_px4.py;"
             " timeout -s INT 15 python3 receiver_px4.py",
         timeout=60),
]
GROUPS["custom_msg_px4"] = CUSTOM_MSG_PX4

# ---------------------------------------------------------------------------
# 時間同步（ROS 2 深入「時間戳」一節、Offboard 深入「時間戳與時間同步」一節）
# ---------------------------------------------------------------------------
LISTEN = f"{BIN}/px4-listener --instance 0"
SHOW_TS = (f"echo \"== $(date +%T) vehicle_visual_odometry\"; {LISTEN} vehicle_visual_odometry | grep -E 'timestamp|quality';"
           f" echo \"== $(date +%T) timesync_status\"; {LISTEN} timesync_status")
NEWEST_ULOG = "$(ls -t $PX4_DIR/build/px4_sitl_default/rootfs/0/log/*/*.ulg | head -1)"
CLOSE_LOG = [f"{BIN}/px4-logger --instance 0 off; sleep 3"]

TIMESYNC = [
    dict(name="ts_unit", dir="timesync", doc="時間同步（tslib）", sitl=False,
         cmd="python3 -m pytest -v test_tslib.py", timeout=60),
    # 機上電腦不回應 PX4 的 TIMESYNC：PX4 一直沒收斂，ODOMETRY 的 timestamp_sample 就是收到時間
    dict(name="ts_mavlink_noreply", dir="timesync", doc="Offboard 控制深入（時間同步）",
         helpers=[f"sleep 25; {SHOW_TS}"],
         cmd="python3 mavlink_timesync.py --seconds 35 --no-reply --probe-odometry 30", timeout=80),
    # 機上電腦回應：PX4 要 500 個樣本（10 Hz 約 50 秒）才收斂，之後 timestamp_sample 比 timestamp 早約 30 ms
    dict(name="ts_mavlink_reply", dir="timesync", doc="Offboard 控制深入（時間同步）",
         helpers=[f"for s in 20 25 15 15; do sleep $s; {SHOW_TS}; done",
                  f"sleep 30; {PX4C} takeoff; sleep 20; {PX4C} land"],
         cmd="python3 mavlink_timesync.py --seconds 85 --csv onboard.csv --probe-odometry 30",
         post=CLOSE_LOG + [f"python3 ulog_align.py {NEWEST_ULOG} onboard.csv --out aligned.csv --windows; head -3 aligned.csv"],
         timeout=130, collect=["onboard.csv"]),
]
GROUPS["timesync"] = TIMESYNC

AGENT_TS = in_ros("MicroXRCEAgent udp4 -p 8888")
KILL_TS = KILL_ROS + ["docker exec ros pkill -INT -f ros_latency || true"]
DDS_RESTART_SYNCT0 = [f"{BIN}/px4-param --instance 0 set UXRCE_DDS_SYNCT 0",
                      f"{BIN}/px4-uxrce_dds_client --instance 0 stop; sleep 1",
                      f"{BIN}/px4-uxrce_dds_client --instance 0 start -t udp -p 8888"]
TIMESYNC_ROS = [
    dict(name="ts_dds_synct1", dir="timesync", doc="MAVLink 與 ROS 2 深入（時間戳）", helpers=[AGENT_TS], helper_delay=15,
         cmd=in_ros("python3 ros_latency.py dds --seconds 25"),
         post=[f"grep -E 'synchronized|timesync|time sync' $TEST_LOGDIR/px4_0.log | head", f"{LISTEN} timesync_status"]
              + CLOSE_LOG + [f"python3 ulog_align.py {NEWEST_ULOG}"] + KILL_TS, timeout=70),
    dict(name="ts_dds_synct0", dir="timesync", doc="MAVLink 與 ROS 2 深入（時間戳）", helpers=[AGENT_TS], helper_delay=15,
         after_sitl=DDS_RESTART_SYNCT0,
         cmd=in_ros("python3 ros_latency.py dds --seconds 20"),
         post=[f"{LISTEN} timesync_status"] + KILL_TS, timeout=70),
    dict(name="ts_mavros", dir="timesync", doc="MAVLink 與 ROS 2 深入（時間戳）", helpers=[MAVROS_NS], helper_delay=20,
         cmd=in_ros("python3 ros_latency.py mavros --seconds 70; timeout 10 ros2 topic echo --once /mavros/time_reference;"
                    " ros2 param get /mavros/time timesync_rate; ros2 param get /mavros/time system_time_rate"),
         post=[f"{LISTEN} timesync_status"] + KILL_TS, timeout=120),
]
GROUPS["timesync_ros"] = TIMESYNC_ROS

# 估測器與感測器健康（心跳入門、深入）
PARAM = f"{BIN}/px4-param --instance 0"
HEALTH = [
    dict(name="health_unit", dir="heartbeat", doc="心跳與斷線處理深入（健康）", sitl=False,
         cmd="python3 -m pytest -v test_healthlib.py", timeout=60),
    # 入門篇：地面上讓 SIH 的 GPS 失去定位，再從 pxh 試著解鎖
    dict(name="health_watch_gps_fix", dir="heartbeat", doc="心跳與斷線處理入門（健康）",
         helpers=[f"sleep 15; {PARAM} set SIM_GPS_USED 0; sleep 15; {PX4C} arm; sleep 10;"
                  f" {LISTEN} estimator_status_flags | grep -E 'cs_gnss_pos|cs_inertial_dead|fs_bad' ;"
                  f" {LISTEN} failsafe_flags | grep -E 'position_invalid|velocity_invalid' ;"
                  f" {PARAM} set SIM_GPS_USED 10"],
         cmd="python3 health_watch.py udpin:0.0.0.0:14540 90",
         post=[f"{PARAM} show COM_ARM_WO_GPS", f"{PARAM} show COM_POS_FS_EPH", f"{PARAM} show EKF2_GPS_CHECK",
               f"{PARAM} show SYS_HAS_GPS", f"{PARAM} show EKF2_NOAID_TOUT"], timeout=120),
    # 整個模擬 GPS 停掉：GPS_RAW_INT 改送「沒有 GPS」
    dict(name="health_watch_gps_stop", dir="heartbeat", doc="心跳與斷線處理入門（健康）",
         helpers=[f"sleep 15; {BIN}/px4-sensor_gps_sim --instance 0 stop; sleep 25;"
                  f" {BIN}/px4-sensor_gps_sim --instance 0 start"],
         cmd="python3 health_watch.py udpin:0.0.0.0:14540 70", timeout=100),
    # 深入篇：地面與空中各失去定位一次
    dict(name="health_sensor_faults", dir="heartbeat", doc="心跳與斷線處理深入（健康）",
         cmd="python3 test_sensor_faults.py", timeout=600),
]
GROUPS["health"] = HEALTH

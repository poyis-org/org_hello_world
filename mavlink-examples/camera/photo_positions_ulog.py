from pyulog import ULog

ulog = ULog("flight.ulg", ["camera_capture"])
d = ulog.get_dataset("camera_capture").data
for i in range(len(d["timestamp"])):
    print(d["seq"][i], d["lat"][i], d["lon"][i], d["alt"][i], d["result"][i])

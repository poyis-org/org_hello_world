import json, math

def num(v):
    return math.nan if v is None else v

plan = json.load(open("my.plan", encoding="utf-8"))
items = []
for it in plan["mission"]["items"]:
    if it["type"] != "SimpleItem":
        raise SystemExit("有 Survey 這類複合項目，請用 QGC 上傳")
    p = [num(v) for v in it["params"]]
    if it["frame"] in (0, 3, 10):          # 經緯度才要乘 1e7
        x, y = int(p[4] * 1e7), int(p[5] * 1e7)
    else:                                  # 非座標項目，原樣放進整數欄位
        x, y = [0 if math.isnan(v) else int(v) for v in p[4:6]]
    items.append(dict(command=it["command"], frame=it["frame"],
                      autocontinue=int(it["autoContinue"]),
                      params=p[:4], x=x, y=y, z=p[6]))

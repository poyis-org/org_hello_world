"""plan_tool.py 的離線測試（不需要 pymavlink、不需要 PX4）：python3 -m pytest test_plan_tool.py"""
from plan_tool import (check_plan, fence_to_items, items_to_fence, point_allowed,
                       rally_to_items, items_to_rally)

LAT0, LON0 = 24.7870, 120.9970
D = 0.0009   # 約 100 m

SQUARE = {"type": "polygon", "inclusion": True,
          "points": [[LAT0 + D, LON0 - D], [LAT0 + D, LON0 + D],
                     [LAT0 - D, LON0 + D], [LAT0 - D, LON0 - D]]}
HOLE = {"type": "circle", "inclusion": False, "center": [LAT0, LON0 + D / 2], "radius": 20}


def test_round_trip():
    fence = [SQUARE, HOLE]
    items = fence_to_items(fence)
    assert [it["param1"] for it in items] == [4, 4, 4, 4, 20]
    back = items_to_fence(items)
    assert back[0]["inclusion"] and back[1]["inclusion"] is False
    assert back[0]["points"][0] == [round(LAT0 + D, 7), round(LON0 - D, 7)]
    rally = [{"lat": LAT0 + D * 0.8, "lon": LON0, "alt": 0}]
    assert items_to_rally(rally_to_items(rally))[0]["alt"] == 0


def test_inclusion_exclusion():
    fence = [SQUARE, HOLE]
    assert point_allowed(fence, LAT0, LON0)                 # 中心：可飛
    assert not point_allowed(fence, LAT0 + 2 * D, LON0)     # 正方形外
    assert not point_allowed(fence, LAT0, LON0 + D / 2)     # 禁飛圓裡
    assert point_allowed([HOLE], LAT0 + 2 * D, LON0)        # 只有禁飛區時，其他地方都能飛


def test_two_inclusions_union():
    other = {"type": "circle", "inclusion": True, "center": [LAT0 + 3 * D, LON0], "radius": 50}
    assert point_allowed([SQUARE, other], LAT0 + 3 * D, LON0)   # 在任一個 inclusion 裡就好


def test_check_plan():
    bowtie = {"type": "polygon", "inclusion": True,
              "points": [[LAT0 + D, LON0 - D], [LAT0 - D, LON0 + D],
                         [LAT0 + D, LON0 + D], [LAT0 - D, LON0 - D]]}
    probs = check_plan({"fence": [bowtie]})
    assert any("交叉" in p for p in probs)
    probs = check_plan({"fence": [SQUARE], "rally": [{"lat": LAT0 + 2 * D, "lon": LON0}]},
                       home=(LAT0 + 2 * D, LON0))
    assert len(probs) == 2
    assert check_plan({"fence": [SQUARE, HOLE]}, home=(LAT0, LON0)) == []


def test_bad_vertex_count():
    items = fence_to_items([SQUARE])[:3]
    try:
        items_to_fence(items)
    except ValueError:
        return
    raise AssertionError("應該要報錯")

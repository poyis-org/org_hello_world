cur = m.recv_match(type="MISSION_CURRENT", blocking=True)
if cur.mission_id != saved_mission_id:
    print("飛機上的任務換過了，重新下載")

#!/usr/bin/env python3
"""Check the logs of rid_module.py and rid_gcs.py after one SITL scenario.

    rid_check.py NAME module.log gcs.log "description :: python expression" ...

Names available in the expressions:
  S        the module's SUMMARY dict (empty if no module ran)
  R        rid_gcs RESULT lines: key -> value (dicts and lists parsed)
  text(s)  True if any STATUSTEXT seen by the GCS contains s
  src(msg, who)  the module's entry for message msg (e.g. "LOCATION") from "sysid/compid", or {}
  modlog(s)  True if the module log contains s
Prints PASS/FAIL per check; exit code 1 if any failed.
"""
import ast
import json
import re
import sys

name, mod_log, gcs_log, *checks = sys.argv[1:]
S, R, T, MODLOG = {}, {}, [], ""
try:
    MODLOG = open(mod_log, errors="replace").read()
    for line in MODLOG.splitlines():
        if line.startswith("SUMMARY "):
            S = json.loads(line[8:])
except FileNotFoundError:
    pass
for line in open(gcs_log, errors="replace"):
    m = re.search(r"RESULT (\w+)=(.*)$", line)
    if m:
        try:
            R[m.group(1)] = ast.literal_eval(m.group(2))
        except (ValueError, SyntaxError):
            R[m.group(1)] = m.group(2).strip()
    m = re.search(r"TEXT \[\d+\] (.*)$", line)
    if m:
        T.append(m.group(1))


def text(s):
    return any(s in t for t in T)


def src(msg, who):
    for e in S.get("messages", {}).get(msg, []):
        if e["from"] == who:
            return e
    return {}


def modlog(s):
    return s in MODLOG


failed = 0
for c in checks:
    desc, _, expr = c.partition("::")
    try:
        ok = bool(eval(expr, {"S": S, "R": R, "text": text, "src": src, "modlog": modlog}))
    except Exception as e:  # noqa: BLE001 - a broken check is a failed check
        ok, desc = False, f"{desc} ({type(e).__name__}: {e})"
    failed += not ok
    print(f"{'PASS' if ok else 'FAIL'} {name}: {desc.strip()}", flush=True)
sys.exit(1 if failed else 0)

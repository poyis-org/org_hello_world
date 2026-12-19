#!/usr/bin/env python3
"""Run the tutorial examples against PX4 SITL (SIH quad) and record what happened.

Usage:  python3 ci/runner.py <group> [--out results/]

Each test copies its example folder to a scratch directory, optionally starts a
fresh PX4 SITL (parameters and dataman wiped, the same way sitl/conftest.py does),
starts helper processes, runs the command with a timeout, then stops everything.
A timeout is not automatically a failure: several examples run until Ctrl-C, so the
runner sends SIGINT first and keeps the output for review.
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from tests import GROUPS  # noqa: E402

EXAMPLES = Path(__file__).resolve().parent.parent
PX4_DIR = Path(os.environ.get("PX4_DIR", Path.home() / "PX4-Autopilot"))
BUILD = PX4_DIR / "build" / "px4_sitl_default"


def start_sitl(instances, logdir, extra_env=None, model="sihsim_quadx", keep_params=False):
    procs = []
    for i in instances:
        workdir = BUILD / "rootfs" / str(i)
        workdir.mkdir(parents=True, exist_ok=True)
        if not keep_params:
            for f in [*workdir.glob("parameters*.bson"), workdir / "dataman"]:
                f.unlink(missing_ok=True)
        if model.startswith("gz_"):   # same environment as the make target gz_<model>
            env = dict(os.environ, PX4_SIM_MODEL=model, GZ_IP="127.0.0.1", HEADLESS="1")
        else:
            env = dict(os.environ, PX4_SIM_MODEL=model, PX4_SIMULATOR="sihsim",
                       HEADLESS="1", PX4_SIM_SPEED_FACTOR="1")
        env.update(extra_env or {})
        log = open(logdir / f"px4_{i}.log", "w")
        p = subprocess.Popen([str(BUILD / "bin" / "px4"), "-d", "-i", str(i)],
                             env=env, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
        procs.append((p, log, logdir / f"px4_{i}.log"))
    # wait until every instance says it can take off (SIH needs a few seconds for EKF)
    deadline = time.time() + (240 if model.startswith("gz_") else 120)
    pending = {path for _, _, path in procs}
    while pending and time.time() < deadline:
        for path in list(pending):
            if "Ready for takeoff" in path.read_text(errors="ignore"):
                pending.discard(path)
        time.sleep(1)
    time.sleep(2)
    return procs, sorted(str(p) for p in pending)


def stop_group(p, sig=signal.SIGINT, wait=15):
    if p.poll() is not None:
        return
    try:
        os.killpg(p.pid, sig)
        p.wait(timeout=wait)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        p.wait()


def run_test(t, outdir):
    name = t["name"]
    work = Path(os.environ.get("RUNNER_TEMP", "/tmp")) / "mavwork" / name
    shutil.rmtree(work, ignore_errors=True)
    for d in t.get("dirs", [t.get("dir", ".")]):
        shutil.copytree(EXAMPLES / d, work, dirs_exist_ok=True)
    logdir = outdir / name
    logdir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONUNBUFFERED="1", PX4_DIR=str(PX4_DIR), TEST_LOGDIR=str(logdir.resolve()))
    env.update(t.get("env", {}))
    rec = {"name": name, "doc": t.get("doc", ""), "files": t.get("files", []),
           "cmd": t["cmd"]}

    for pre in t.get("pre", []):
        subprocess.run(pre, shell=True, cwd=work, env=env)

    sitl, not_ready = [], []
    if t.get("sitl", True):
        sitl, not_ready = start_sitl(t.get("instances", [0]), logdir, t.get("sitl_env"),
                                     t.get("model", "sihsim_quadx"), t.get("keep_params", False))
        rec["sitl_not_ready"] = not_ready
        for c in t.get("after_sitl", []):
            r = subprocess.run(c, shell=True, cwd=work, env=env, capture_output=True, text=True)
            (logdir / "after_sitl.log").open("a").write(f"$ {c}\n{r.stdout}{r.stderr}\n")

    helpers = []
    for i, h in enumerate(t.get("helpers", [])):
        hl = open(logdir / f"helper_{i}.log", "w")
        helpers.append((subprocess.Popen(h, shell=True, cwd=work, env=env, stdout=hl,
                                         stderr=subprocess.STDOUT, start_new_session=True), hl))
    if helpers:
        time.sleep(t.get("helper_delay", 3))

    start = time.time()
    with open(logdir / "output.log", "w") as out:
        p = subprocess.Popen(t["cmd"], shell=True, cwd=work, env=env, stdout=out,
                             stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             start_new_session=True)
        try:
            rc = p.wait(timeout=t.get("timeout", 180))
            rec["timed_out"] = False
        except subprocess.TimeoutExpired:
            rec["timed_out"] = True
            stop_group(p, signal.SIGINT, 10)
            rc = p.returncode
    rec["rc"] = rc
    rec["seconds"] = round(time.time() - start, 1)

    for hp, hl in helpers:
        stop_group(hp, signal.SIGINT, 5)
        hl.close()
    for c in t.get("post", []):
        r = subprocess.run(c, shell=True, cwd=work, env=env, capture_output=True, text=True)
        (logdir / "post.log").open("a").write(f"$ {c}\n{r.stdout}{r.stderr}\n")
    for sp, log, _ in sitl:
        stop_group(sp, signal.SIGINT, 15)
        log.close()
    time.sleep(1)

    if t.get("expect_timeout"):
        rec["status"] = "RAN_UNTIL_TIMEOUT" if rec["timed_out"] else ("EXITED_0" if rc == 0 else "FAIL")
    else:
        rec["status"] = "TIMEOUT" if rec["timed_out"] else ("PASS" if rc == 0 else "FAIL")
    for f in t.get("collect", []):
        for src in work.glob(f):
            if src.is_file() and src.stat().st_size < 2_000_000:
                shutil.copy(src, logdir / src.name)
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("group")
    ap.add_argument("--out", default="results")
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()
    outdir = Path(a.out) / a.group
    outdir.mkdir(parents=True, exist_ok=True)
    results = []
    for t in GROUPS[a.group]:
        if a.only and t["name"] not in a.only:
            continue
        print(f"::group::{t['name']}", flush=True)
        rec = run_test(t, outdir)
        results.append(rec)
        out = (outdir / t["name"] / "output.log").read_text(errors="replace")
        print(out[-20000:])
        for extra in sorted((outdir / t["name"]).glob("*.log")):
            if extra.name == "output.log":
                continue
            lines = extra.read_text(errors="replace").splitlines()
            keep = 40 if extra.name.startswith(("px4_", "helper_")) else 120
            print(f"----- {extra.name} (last {keep} of {len(lines)} lines)")
            print("\n".join(lines[-keep:]))
        print(f"--> {rec['status']} rc={rec['rc']} {rec['seconds']}s", flush=True)
        print("::endgroup::", flush=True)
    (outdir / "results.json").write_text(json.dumps(results, ensure_ascii=False, indent=1))
    lines = [f"| {r['name']} | {r['status']} | {r['rc']} | {r['seconds']} |" for r in results]
    summary = "\n".join([f"### {a.group}", "| test | status | rc | s |", "|---|---|---|---|", *lines])
    print(summary)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a") as f:
            f.write(summary + "\n")


if __name__ == "__main__":
    main()

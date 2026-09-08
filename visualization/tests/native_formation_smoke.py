"""Native ZRDDS formation gate. Separate processes on test domain 85, no Mock fallback."""
import argparse
import json
from pathlib import Path
import subprocess
import time
from native_algorithm_smoke import Run, speed


def trial(node, feed, scenario, planner, logs, watchdog=False):
    run = Run(node, feed, planner, logs, scenario)
    ids = set(range(64001,64005 if scenario == "formation-recovery" else 64004))
    moving, commands, topics, shapes, states = set(), set(), set(), set(), set()
    stopped_at = None
    stopped_frames = 0
    deadline = time.monotonic()+80
    try:
        while time.monotonic() < deadline:
            kind, value = run.receive()
            if kind == "controller":
                if value.get("phase") == "FAILED": raise AssertionError("formation controller FAILED")
                f = value.get("formation")
                assert f and f.get("version") == 2, "formation-fusion metadata missing"
                assert f.get("control_source") == "MEASURED_LEADER" and f.get("leader_uav_id") == 64001
                assert [s["role"] for s in f["slots"]] == ["LEADER","FOLLOWER","FOLLOWER"]
                assert [s["uav_id"] for s in f["slots"]] == [64001,64002,64003]
                shapes.add(f["shape"]); states.add(f["tracking_state"])
                if not watchdog and value.get("phase") in ("COMPLETED", "TIMED_OUT"):
                    assert value["phase"] == "COMPLETED", "formation did not complete"
                    m = value["metrics"]
                    assert m["reached_uavs"] == len(ids) and m["commands_published"] > 0
                    assert f["available"] and f["max_error_m"] <= 0.5 and f["script_time_ms"] == 35000
                    if scenario == "formation-switch":
                        assert {"TRIANGLE","LINE","COLUMN"} <= shapes
                        assert m["collision_pairs"] == 0
                    elif planner == "none": assert m["collision_pairs"] > 0, "collision contrast missing"
                    else:
                        assert m["collision_pairs"] == 0, "ORCA formation collision"
                        assert f["recovery_count"] >= 1 and f["last_recovery_ms"] >= 2000
                        assert "AVOIDING" in states and "RECOVERING" in states
                    assert moving == ids and commands == ids, "missing native UAV state/command observations"
                    expected = {"UAV_STATE","AVOIDANCE_COMMAND","MISSION_COMMAND","SYSTEM_STATUS"}
                    if scenario == "formation-recovery": expected.add("COLLISION_ALERT")
                    assert expected <= topics, "missing native DDS Topics: " + str(expected-topics)
                    return value
            elif kind == "feed":
                assert value.get("dds",{}).get("domain_id") == 85
                for topic in value["dds"]["topics"]:
                    if topic.get("samples_total",0) > 0: topics.add(topic["name"])
                uavs = [u for u in value["uavs"] if u["uav_id"] in ids]
                for u in uavs:
                    if u["status"] == "ONLINE" and speed(u) > 0.2: moving.add(u["uav_id"])
                    if u["latest_command"]: commands.add(u["uav_id"])
                if watchdog and stopped_at is None and moving == ids and commands == ids:
                    run.controller_stopped = True
                    run.controller.terminate(); run.controller.wait(timeout=3)
                    stopped_at = time.monotonic()
                if stopped_at is not None and time.monotonic()-stopped_at > 1:
                    stopped_frames = stopped_frames+1 if len(uavs) == len(ids) and all(u["status"] == "ONLINE" and speed(u) < 1e-6 for u in uavs) else 0
                    if stopped_frames >= 5: return {"watchdog":"PASS", "uavs":sorted(ids), "domain":85}
                    assert time.monotonic()-stopped_at <= 6, "formation watchdog did not stop entire fleet"
        raise AssertionError("native formation trial timed out; inspect " + str(logs))
    finally:
        run.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", required=True, type=Path)
    parser.add_argument("--feed", required=True, type=Path)
    parser.add_argument("--log-dir", required=True, type=Path)
    parser.add_argument("--scenario", required=True, choices=("formation-switch","formation-recovery"))
    args = parser.parse_args()
    node, feed = args.node.resolve(), args.feed.resolve()
    probe = subprocess.run([str(node),"--describe"], check=True, stdout=subprocess.PIPE, universal_newlines=True, timeout=10)
    capability = json.loads(probe.stdout)
    assert capability.get("transport") == "ZRDDS" and capability.get("formation_version") == 2, "rebuild native formation-fusion node"
    trials = [("orca",False)] if args.scenario == "formation-switch" else [("none",False),("orca",False),("none",True)]
    directory = args.log_dir / (time.strftime("%Y%m%d-%H%M%S")+"-"+args.scenario)
    results = []
    for planner, watchdog in trials:
        label = "watchdog" if watchdog else planner
        results.append(trial(node,feed,args.scenario,planner,directory/label,watchdog))
        print("PASS native DDS formation / {} / {}".format(args.scenario,label),flush=True)
    path = directory / "results.json"
    path.write_text(json.dumps(results,indent=2),encoding="utf-8")
    print("Native formation evidence: " + str(path),flush=True)

if __name__ == "__main__": main()

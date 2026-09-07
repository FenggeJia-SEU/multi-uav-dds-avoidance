"""Native DDS state fault gate: application injection, independent Reader, domain 85."""
import argparse
import json
from pathlib import Path
import subprocess
import time
from native_algorithm_smoke import Run, speed


def trial(node, feed, fault, logs):
    run = Run(node, feed, "orca", logs, fault=fault)
    elapsed = 0
    missing = False
    stopped = False
    recovered = False
    other_fresh = False
    delayed_sample = False
    topics = set()
    deadline = time.monotonic()+80
    try:
        while time.monotonic() < deadline:
            kind, value = run.receive()
            if kind == "controller":
                elapsed = value["metrics"]["elapsed_ms"]
                if fault != "none":
                    assert value.get("fault",{}).get("profile") == fault, "fault configuration missing"
                assert value.get("phase") != "FAILED", "controller FAILED"
                if value.get("phase") in ("COMPLETED","TIMED_OUT"):
                    assert value["phase"] == "COMPLETED", "fault run did not recover and complete"
                    assert {"UAV_STATE","AVOIDANCE_COMMAND","MISSION_COMMAND","SYSTEM_STATUS"} <= topics
                    if fault in ("state-delay","state-outage"):
                        assert missing and stopped and recovered and other_fresh, "missing stale/stop/recovery evidence"
                        assert value["metrics"]["incomplete_state_ticks"] > 0
                    if fault == "state-delay": assert delayed_sample, "delayed original timestamp not observed"
                    return {"profile":fault,"result":value,"observed_stale":missing,"watchdog_stop":stopped,
                            "fresh_recovery":recovered,"delayed_sample":delayed_sample}
            elif kind == "feed":
                assert value.get("dds",{}).get("domain_id") == 85
                topics.update(t["name"] for t in value["dds"]["topics"] if t.get("samples_total",0)>0)
                uavs = {u["uav_id"]:u for u in value["uavs"]}
                peer, target = uavs.get(64001), uavs.get(64002)
                if 4500 <= elapsed < 6800:
                    other_fresh |= bool(peer and peer["status"] == "ONLINE")
                    missing |= bool(target and target["status"] == "STALE")
                    stopped |= bool(peer and peer["status"] == "ONLINE" and speed(peer)<1e-6)
                    delayed_sample |= bool(target and 500 <= target["state_age_ms"] < 900)
                if elapsed > 7500 and missing:
                    recovered |= bool(target and peer and target["status"] == "ONLINE" and peer["status"] == "ONLINE" and speed(peer)>0.2)
        raise AssertionError("fault trial timed out; inspect " + str(logs))
    finally:
        run.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node",required=True,type=Path)
    parser.add_argument("--feed",required=True,type=Path)
    parser.add_argument("--log-dir",required=True,type=Path)
    args=parser.parse_args()
    node,feed=args.node.resolve(),args.feed.resolve()
    probe=subprocess.run([str(node),"--describe"],check=True,stdout=subprocess.PIPE,universal_newlines=True,timeout=10)
    cap=json.loads(probe.stdout)
    assert cap.get("transport")=="ZRDDS" and cap.get("fault_version")==1, "rebuild PR6 native node"
    directory=args.log_dir/time.strftime("%Y%m%d-%H%M%S")
    results=[]
    for fault in ("none","state-loss","state-delay","state-outage"):
        results.append(trial(node,feed,fault,directory/fault))
        print("PASS native DDS fault / "+fault,flush=True)
    (directory/"results.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
    print("Native fault evidence: "+str(directory),flush=True)

if __name__ == "__main__": main()

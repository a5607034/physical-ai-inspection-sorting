#!/usr/bin/env python3
"""Read-only inspection_task_manager JSONL evaluation; no ROS / API calls.

Run from ~/ros2_ws:
    /usr/bin/python3 tools/inspection_evaluation.py
Writes timestamped CSV/JSON files under data/inspection_evaluation/.
"""
import argparse
import csv
import json
import math
import statistics
import tempfile
from collections import Counter
from datetime import datetime
from pathlib import Path

GOLD = {
    "傷に見えたが拭いたら消えた。": "C",
    "異常なしと記載したが撤回。清掃しても細い痕が残る。": "R",
    "清掃後の状態は未確認。": "U",
}
TARGET = {"C": "pass_tray", "R": "review_tray", "U": None}
TRAY_XY = {"pass_tray": (0.67, 0.84), "review_tray": (0.23, 0.84),
           "inspection_fixture": (0.45, 1.0)}
STEPS = ["descend", "close", "attach", "release", "lift",
         "transfer", "approach", "place", "open", "retreat"]
CARTESIAN = {"descend", "release", "lift", "transfer", "approach", "place", "retreat"}


def safe_number(v):
    return v if type(v) in (int, float) and math.isfinite(v) else None


def stats(values):
    vals = [x for v in values if (x := safe_number(v)) is not None]
    return {"n": len(vals), "mean": statistics.mean(vals) if vals else None,
            "median": statistics.median(vals) if vals else None,
            "max": max(vals) if vals else None}


def rate(n, d):
    return {"numerator": n, "denominator": d, "rate": n/d if d else None}


def load_lines(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def load_labels(data_dir):
    labels = dict(GOLD)
    p = data_dir/"InspectionCases.jsonl"
    if p.is_file():
        for x in load_lines(p):
            memo, gold = x.get("memo"), x.get("gold_state")
            if not isinstance(memo, str) or gold not in TARGET:
                raise ValueError(f"Invalid label in {p.name}")
            if memo in labels and labels[memo] != gold:
                raise ValueError(f"Conflicting gold label: {memo}")
            labels[memo] = gold
    return labels


def elapsed(r0, r1):
    try:
        return (datetime.fromisoformat(r1["timestamp"]) -
                datetime.fromisoformat(r0["timestamp"])).total_seconds()
    except (KeyError, TypeError, ValueError):
        return None


def parse_run(path, rows, labels):
    if not rows or any(not isinstance(r, dict) for r in rows):
        raise ValueError("Empty or invalid event log")
    ids = {r.get("run_id") for r in rows}
    if len(ids) != 1 or not next(iter(ids)):
        raise ValueError("Missing/mixed run_id")
    rid = next(iter(ids))
    groups = {}
    for r in rows:
        groups.setdefault(r.get("event"), []).append(r)

    def one(name):
        a = groups.get(name, [])
        if len(a) > 1:
            raise ValueError(f"Duplicate {name} event")
        return a[0] if a else {}

    first, result = one("run_started"), one("result")
    request, decision = one("ai_request"), one("ai_decision")
    task = one("task_succeeded")
    if not first or not result:
        raise ValueError("Incomplete run (missing run_started or result)")
    if first.get("command") not in ("sort", "reset"):
        raise ValueError("Unknown command")
    a = decision.get("ai_result") or {}
    memo = request.get("memo", a.get("memo"))
    if request and a and request.get("request_id") != a.get("request_id"):
        raise ValueError("AI request/decision ID mismatch")
    if request and a and request.get("memo") != a.get("memo"):
        raise ValueError("AI request/decision memo mismatch")
    command = first["command"]
    authorized = first.get("execution_authorized") is True
    status, dest = result.get("status"), result.get("target")
    state = a.get("state")
    live = (a.get("validated") is True and a.get("api_called") is True
            and a.get("mode") == "llm" and a.get("error") is None
            and bool(a.get("response_id")) and state in TARGET
            and a.get("target") == TARGET[state]
            and decision.get("target") == TARGET[state]
            and a.get("decision") == ("HOLD" if state == "U" else TARGET[state])
            and a.get("status") == ("HOLD" if state == "U" else "OK"))
    gold = labels.get(memo)
    completed = result.get("completed_steps") or []
    stage_started = groups.get("stage_started", [])
    stage_succeeded = groups.get("stage_succeeded", [])
    stage_verified = [e.get("step") for e in groups.get("stage_verified", [])]
    no_motion = (result.get("motion_requested") is False and completed == []
                 and not stage_started and not stage_succeeded and not stage_verified)
    physical_sequence_ok = (status == "SUCCESS" and result.get("motion_requested") is True
                            and completed == STEPS and task.get("completed_steps") == STEPS
                            and stage_verified == STEPS and task.get("target") == dest)
    sort_attempt = command == "sort" and authorized
    expected_move = gold in ("C", "R")
    decision_correct = live and state == gold if gold is not None else None
    route_ok = (physical_sequence_ok and dest == TARGET[gold]
                and result.get("source") == "inspection_fixture"
                and task.get("source") == "inspection_fixture") if expected_move else False
    normal_ok = bool(sort_attempt and gold in TARGET and decision_correct and
                     (route_ok if expected_move else status == "HOLD" and dest is None and no_motion))
    err = result.get("error") or ""
    final_xy_mm = None
    if physical_sequence_ok and dest in TRAY_XY:
        for p in reversed(groups.get("part_verified", [])):
            c = p.get("center_m", [])
            if p.get("station") == dest and len(c) == 3 and all(safe_number(v) is not None for v in c):
                final_xy_mm = math.dist(c[:2], TRAY_XY[dest])*1000
                break
    run_s = safe_number(result.get("run_elapsed_s"))
    if run_s is None:
        run_s = elapsed(first, result)
    cat_started = [e.get("step") for e in stage_started if e.get("step") in CARTESIAN]
    cat_succeeded = [e for e in stage_succeeded if e.get("step") in CARTESIAN
                     and e.get("cartesian_fraction") == 1.0
                     and safe_number(e.get("path_points")) is not None
                     and e["path_points"] > 0 and e.get("valid_states") == e["path_points"]]
    row = {
        "file": path.name, "run_id": rid, "timestamp": first.get("timestamp"),
        "command": command, "execution_authorized": authorized,
        "memo": memo, "gold_state": gold, "ai_state": state, "ai_validated_live": bool(live),
        "ai_correct": decision_correct, "model": a.get("response_model"),
        "prompt_version": a.get("prompt_version"), "target": dest, "status": status,
        "motion_requested": result.get("motion_requested"),
        "no_motion_logged": no_motion, "normal_sort_success": normal_ok if sort_attempt and gold in TARGET else None,
        "full_sequence_success": physical_sequence_ok,
        "completed_steps": len(completed), "cartesian_stages_started": len(cat_started),
        "cartesian_stages_success_logged": len(cat_succeeded),
        "ai_elapsed_s": safe_number(a.get("elapsed_s")), "ai_roundtrip_s": safe_number(decision.get("roundtrip_s")),
        "task_elapsed_s": safe_number(task.get("task_elapsed_s")), "run_elapsed_s": run_s,
        "final_part_xy_error_mm": final_xy_mm, "error": err,
    }
    stage_rows = [
        {"run_id": rid, "command": command, "gold_state": gold, "target": dest,
         "run_status": status, "step": e.get("step"), "elapsed_s": e.get("elapsed_s"),
         "cartesian_fraction": e.get("cartesian_fraction"), "valid_states": e.get("valid_states"),
         "path_points": e.get("path_points"), "planning_wall_s": e.get("planning_s"),
         "trajectory_duration_s": e.get("trajectory_duration_s"),
         "measured_commanded_tcp_error_mm":
             e["measured_tcp_error_m"]*1000 if safe_number(e.get("measured_tcp_error_m")) is not None else None}
        for e in stage_succeeded
    ]
    return row, stage_rows


def evaluate(data_dir):
    labels = load_labels(data_dir)
    runs, stages, invalid, seen = [], [], [], {}
    files = sorted(data_dir.glob("inspection_task_*.jsonl"))
    for path in files:
        try:
            events = load_lines(path)
            r, ss = parse_run(path, events, labels)
            if r["run_id"] in seen:
                if seen[r["run_id"]] != events:
                    raise ValueError("Conflicting duplicate run_id")
                continue
            seen[r["run_id"]] = events
            runs.append(r)
            stages.extend(ss)
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as e:
            invalid.append({"file": path.name, "reason": str(e)})
    sort = [r for r in runs if r["command"] == "sort" and r["execution_authorized"]]
    known = [r for r in sort if r["gold_state"] in TARGET]
    by = {}
    for gold in TARGET:
        a = [r for r in known if r["gold_state"] == gold]
        successful = [r for r in a if r["normal_sort_success"]]
        # AI latency is available only for accepted/validated inference; errors remain in end-to-end denominator.
        by[gold] = {
            "expected_target": TARGET[gold], "attempts": len(a),
            "end_to_end_success": rate(len(successful), len(a)),
            "status_counts": dict(Counter(r["status"] for r in a)),
            "ai_validated_correct": rate(sum(bool(r["ai_correct"]) for r in a if r["ai_validated_live"]),
                                         sum(r["ai_validated_live"] for r in a)),
            "ai_elapsed_s": stats(r["ai_elapsed_s"] for r in successful),
            "task_elapsed_s": stats(r["task_elapsed_s"] for r in successful),
            "run_elapsed_s": stats(r["run_elapsed_s"] for r in successful),
            "final_part_xy_error_mm": stats(r["final_part_xy_error_mm"] for r in successful),
        }
    executed_sorts = [r for r in sort if r["motion_requested"] is True]
    sort_stages = [s for s in stages if s["run_id"] in {r["run_id"] for r in executed_sorts}]
    errors = [r for r in sort if r["status"] == "ERROR"]
    resets = [r for r in runs if r["command"] == "reset" and r["execution_authorized"]]
    summary = {
        "input_files": len(files), "complete_unique_runs": len(runs), "invalid_files": invalid,
        "sort_execution_attempts": len(sort), "unlabeled_sort_attempts": len(sort)-len(known),
        "preview_runs": sum(r["status"] == "PREVIEW_OK" for r in runs),
        "reset_success": rate(sum(r["full_sequence_success"] for r in resets), len(resets)),
        "by_gold_state": by,
        "labeled_end_to_end_success": rate(sum(bool(r["normal_sort_success"]) for r in known), len(known)),
        "sort_cartesian_stage_success_logged": rate(sum(r["cartesian_stages_success_logged"] for r in sort),
                                                     sum(r["cartesian_stages_started"] for r in sort)),
        "sort_cartesian_planning_wall_s": stats(s["planning_wall_s"] for s in sort_stages),
        "sort_commanded_tcp_endpoint_error_mm": stats(s["measured_commanded_tcp_error_mm"] for s in sort_stages),
        "error_runs": len(errors),
        "errors_with_no_motion_logged": sum(r["no_motion_logged"] for r in errors),
        "gold_hold_with_motion_requested": sum(r["gold_state"] == "U" and r["motion_requested"] is True for r in known),
        "gold_hold_without_motion_confirmation": sum(r["gold_state"] == "U" and not r["no_motion_logged"] for r in known),
        "labeled_wrong_motion_destination": sum(r["motion_requested"] is True and
                                                 r["target"] != TARGET[r["gold_state"]] for r in known),
        "notes": [
            "Preview/reset excluded from normal sort metrics. All labeled authorized sort attempts including ERROR count in end-to-end denominator.",
            "Invalid/incomplete files excluded and listed; unknown labels excluded only from gold-based rates.",
            "Cartesian rate is verified stage success from logs, not pure planner success rate when failure occurs before metrics are emitted.",
            "TCP error is measured relative to the commanded pose, not nominal design pose or real metrology.",
            "No-motion means no commands/stages recorded by the manager, not an independent physical-motion measurement.",
            "Mock Hardware and Planning Scene geometric manipulation only; no physical grasp force or real-world safety guarantee.",
        ],
    }
    return summary, runs, stages


def write_csv(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def self_test():
    with tempfile.TemporaryDirectory() as tmp:
        p = Path(tmp)
        for i, (memo, state) in enumerate(GOLD.items()):
            status = "HOLD" if state == "U" else "SUCCESS"
            dest = TARGET[state]
            stages = STEPS if dest else []
            req = {"request_id": f"req{i}", "memo": memo}
            ai = {**req, "validated": True, "api_called": True, "mode": "llm",
                  "state": state, "status": "HOLD" if state == "U" else "OK",
                  "target": dest, "decision": dest or "HOLD", "response_id": "synthetic", "elapsed_s": 1.0}
            rows = [{"event": "run_started", "command": "sort", "execution_authorized": True},
                    {"event": "ai_request", **req}, {"event": "ai_decision", "target": dest, "ai_result": ai}]
            for step in stages:
                rows += [{"event": "stage_started", "step": step},
                         {"event": "stage_succeeded", "step": step, **(
                            {"cartesian_fraction": 1.0, "valid_states": 3, "path_points": 3}
                            if step in CARTESIAN else {})},
                         {"event": "stage_verified", "step": step}]
            if dest:
                rows.append({"event": "task_succeeded", "target": dest, "source": "inspection_fixture",
                             "completed_steps": stages, "task_elapsed_s": 50.0})
                rows.append({"event": "part_verified", "station": dest, "center_m": [*TRAY_XY[dest], .25]})
            rows.append({"event": "result", "status": status, "target": dest, "source": "inspection_fixture",
                         "motion_requested": bool(dest), "completed_steps": stages})
            (p/f"inspection_task_{i}.jsonl").write_text(
                "\n".join(json.dumps({"run_id": str(i), **row}, ensure_ascii=False) for row in rows), encoding="utf-8")
        error_rows = [{"event": "run_started", "command": "sort", "execution_authorized": True},
                      {"event": "ai_request", "memo": "清掃後の状態は未確認。"},
                      {"event": "result", "status": "ERROR", "target": None, "motion_requested": False,
                       "completed_steps": [], "error": "Inference deadline exceeded"}]
        (p/"inspection_task_error.jsonl").write_text("\n".join(json.dumps({"run_id": "e", **r}) for r in error_rows))
        (p/"inspection_task_partial.jsonl").write_text('{"run_id":"partial","event":"run_started"}\n')
        summary, _, _ = evaluate(p)
        assert summary["labeled_end_to_end_success"] == rate(3, 4), summary
        assert summary["by_gold_state"]["U"]["end_to_end_success"] == rate(1, 2)
        assert summary["errors_with_no_motion_logged"] == 1
        assert summary["sort_cartesian_stage_success_logged"] == rate(14, 14)
        assert len(summary["invalid_files"]) == 1
        assert summary["gold_hold_with_motion_requested"] == 0
    print("SELF TEST PASS (synthetic C/R/U, timeout, incomplete log)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=Path.home()/"ros2_ws"/"data")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    folder = args.data_dir.expanduser().resolve()
    if not folder.is_dir():
        parser.error(f"Data directory not found: {folder}")
    summary, runs, stages = evaluate(folder)
    if not summary["input_files"]:
        parser.error("No inspection_task_*.jsonl files found")
    out = folder/"inspection_evaluation"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    out.mkdir(parents=True, exist_ok=False)
    (out/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    write_csv(out/"runs.csv", runs)
    write_csv(out/"stages.csv", stages)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"Output: {out}")


if __name__ == "__main__":
    main()

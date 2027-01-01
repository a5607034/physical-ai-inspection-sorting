#!/usr/bin/env python3
"""Step 6A: ROS 2 bridge for the tested inspection AI (decision preview only).

Run next to the existing inspection_ai_test.py in ~/ros2_ws/tools.
This node does not create action clients, motion services, or motion topics.
Use only fictional inspection notes. Never connect this preview to an executor.
"""
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import re
import sys
import threading
import time

import inspection_ai_test as ai

REQUEST_TOPIC = "/inspection/request"
DECISION_TOPIC = "/inspection/decision"
PART_ID = "part_01"
ROUTE = {"C": "pass_tray", "R": "review_tray", "U": "HOLD"}
ID_PATTERN = re.compile(r"[A-Za-z0-9_.:-]{1,80}\Z")
MAX_REQUESTS = 10000


def decode_request(raw):
    if not isinstance(raw, str) or len(raw.encode("utf-8")) > 8192:
        raise ValueError("Request too large")
    obj = ai.parse_json(raw)
    if not isinstance(obj, dict) or set(obj) != {"request_id", "part_id", "memo"}:
        raise ValueError("Expected exactly request_id, part_id, memo")
    if not isinstance(obj["request_id"], str) or not ID_PATTERN.fullmatch(obj["request_id"]):
        raise ValueError("Invalid request_id")
    if obj["part_id"] != PART_ID:
        raise ValueError("Unsupported part_id")
    if not isinstance(obj["memo"], str) or not obj["memo"].strip() or len(obj["memo"]) > 1000:
        raise ValueError("Memo must be nonempty text up to 1000 characters")
    return obj


def envelope(req, mode, model):
    # The target is a PREVIEW, not an authorization to execute motion.
    return {
        "schema_version": 1,
        "request_id": req.get("request_id"),
        "part_id": req.get("part_id"),
        "memo": req.get("memo"),
        "mode": mode,
        "model": model if mode == "llm" else None,
        "prompt_version": None,
        "state": None, "quote": None,
        "decision": "ERROR", "target": None, "status": "ERROR",
        "validated": False, "dry_run": True, "motion_requested": False,
        "api_called": False, "elapsed_s": None, "error": None,
    }


def rejection(req, mode, model, reason):
    result = envelope(req, mode, model)
    result["error"] = reason
    return result


def accept_inference(req, mode, model, raw):
    """Validate the existing AI module's output once more at the ROS boundary."""
    result = envelope(req, mode, model)
    if not isinstance(raw, dict):
        raise ValueError("Inference result is not an object")
    elapsed = raw.get("elapsed_s")
    if not isinstance(elapsed, (int, float)) or not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("Invalid inference duration")
    if raw.get("memo") != req["memo"] or raw.get("mode") != mode:
        raise ValueError("Inference result does not match request")
    if raw.get("motion_requested") is not False:
        raise ValueError("Unexpected motion flag")
    result.update(elapsed_s=elapsed, api_called=bool(raw.get("api_called")),
                  prompt_version=raw.get("prompt_version"))
    if raw.get("status") == "ERROR":
        result["error"] = raw.get("error") or "Inference failed"
        return result
    state = raw.get("state")
    quote = raw.get("quote")
    if not isinstance(state, str) or state not in ROUTE:
        raise ValueError("Invalid inferred state")
    decision = ROUTE[state]
    target = None if state == "U" else decision
    expected_status = "HOLD" if state == "U" else "OK"
    if (raw.get("decision"), raw.get("target"), raw.get("status")) != (decision, target, expected_status):
        raise ValueError("State, route and status disagree")
    if mode == "llm":
        if raw.get("model") != model or raw.get("api_called") is not True:
            raise ValueError("Missing actual LLM inference metadata")
        if not isinstance(raw.get("response_model"), str) or not raw["response_model"]:
            raise ValueError("Missing response model")
        if not isinstance(raw.get("response_id"), str) or not raw["response_id"]:
            raise ValueError("Missing response ID")
        ai.validate_output(json.dumps({"state": state, "quote": quote}, ensure_ascii=False), req["memo"])
        for key in ("response_id", "response_model", "usage"):
            result[key] = raw.get(key)
    elif mode == "rule":
        if raw.get("api_called") is not False:
            raise ValueError("Unexpected API metadata in baseline")
        if not isinstance(quote, str) or (quote and quote not in req["memo"]):
            raise ValueError("Invalid baseline quote")
    else:
        raise ValueError("Unknown mode")
    result.update(state=state, quote=quote, decision=decision, target=target,
                  status=expected_status, validated=True)
    return result


class Gate:
    """One request at a time; no ROS APIs called from the worker thread."""
    def __init__(self, mode, model, timeout, inference=ai.inspect):
        self.mode, self.model, self.timeout = mode, model, timeout
        self.inference = inference
        self.seen = set()
        self.pending = None
        self.completed = Queue()

    def submit(self, text):
        try:
            req = decode_request(text)
        except (ValueError, TypeError, UnicodeError) as exc:
            return rejection({}, self.mode, self.model, f"Invalid request: {exc}")
        rid = req["request_id"]
        if rid in self.seen:
            return rejection(req, self.mode, self.model, "Duplicate request_id")
        if len(self.seen) >= MAX_REQUESTS:
            return rejection(req, self.mode, self.model, "Session request limit reached; restart preview node")
        self.seen.add(rid)
        if self.pending is not None:
            return rejection(req, self.mode, self.model, "Busy; submit with a new request_id after completion")
        started = time.monotonic()
        self.pending = {"req": req, "start": started, "reported_timeout": False}

        def work():
            try:
                raw = self.inference(req["memo"], self.mode, self.model, self.timeout)
                outcome = accept_inference(req, self.mode, self.model, raw)
            except Exception as exc:
                outcome = rejection(req, self.mode, self.model,
                                    f"Inference/validation failed: {type(exc).__name__}")
            self.completed.put((time.monotonic(), outcome))

        threading.Thread(target=work, daemon=True, name="inspection-worker").start()
        return None

    def poll(self):
        pending = self.pending
        if pending is None:
            return None
        try:
            finished, result = self.completed.get_nowait()
        except Empty:
            if not pending["reported_timeout"] and time.monotonic() - pending["start"] >= self.timeout:
                pending["reported_timeout"] = True
                out = rejection(pending["req"], self.mode, self.model,
                                "Inference deadline exceeded; late result will be discarded")
                out["elapsed_s"] = round(time.monotonic() - pending["start"], 6)
                return out
            return None
        self.pending = None
        if pending["reported_timeout"]:
            return None  # late worker output must never become an accepted decision
        if finished - pending["start"] > self.timeout:
            out = rejection(pending["req"], self.mode, self.model,
                            "Inference deadline exceeded; late result discarded")
            out["elapsed_s"] = round(finished - pending["start"], 6)
            return out
        return result


def self_test():
    """Pure Python tests; simulated results, never send API or motion requests."""
    req = {"request_id": "TEST-001", "part_id": PART_ID, "memo": "清掃しても痕が残る。"}
    text = json.dumps(req, ensure_ascii=False)
    assert decode_request(text) == req
    for invalid in ("null", "{}", '{"request_id":"x","request_id":"y","part_id":"part_01","memo":"a"}',
                    json.dumps({**req, "part_id": "unexpected"}),
                    json.dumps({**req, "memo": ""}), json.dumps({**req, "target": "pass_tray"})):
        try:
            decode_request(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid request accepted")
    fake = {
        "memo": req["memo"], "mode": "llm", "model": "gpt-6-luna",
        "elapsed_s": 0.1, "motion_requested": False, "api_called": True,
        "state": "R", "quote": "痕が残る", "decision": "review_tray",
        "target": "review_tray", "status": "OK",
        "response_id": "simulated", "response_model": "gpt-6-luna",
    }
    result = accept_inference(req, "llm", "gpt-6-luna", fake)
    assert result["validated"] and result["target"] == "review_tray"
    assert result["dry_run"] and result["motion_requested"] is False
    for state, decision, target, status in (
            ("C", "pass_tray", "pass_tray", "OK"), ("U", "HOLD", None, "HOLD")):
        row = {**fake, "state": state, "decision": decision, "target": target, "status": status}
        assert accept_inference(req, "llm", "gpt-6-luna", row)["target"] == target
    for invalid in ({**fake, "target": "pass_tray"}, {**fake, "quote": "偽の根拠"},
                    {**fake, "api_called": False}, {**fake, "state": "X"},
                    {**fake, "motion_requested": True}, {**fake, "memo": "different"}):
        try:
            accept_inference(req, "llm", "gpt-6-luna", invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid inference accepted")
    err = accept_inference(req, "llm", "gpt-6-luna", {**fake, "status": "ERROR", "error": "simulated"})
    assert err["target"] is None and not err["validated"]

    def await_poll(gate, limit=2.0):
        end = time.monotonic()+limit
        while time.monotonic() < end:
            result = gate.poll()
            if result is not None:
                return result
            time.sleep(0.005)
        raise AssertionError("Expected result not published")

    hold_worker = threading.Event()
    def held_inference(*_):
        hold_worker.wait(1.0)
        return fake
    gate = Gate("llm", "gpt-6-luna", 0.05, held_inference)
    assert gate.submit(text) is None
    assert gate.submit(text)["error"] == "Duplicate request_id"
    busy = gate.submit(json.dumps({**req, "request_id": "TEST-002"}))
    assert busy["target"] is None and busy["error"].startswith("Busy")
    timed_out = await_poll(gate)
    assert timed_out["target"] is None and timed_out["error"].startswith("Inference deadline exceeded")
    hold_worker.set()
    end = time.monotonic() + 2
    while gate.pending is not None and time.monotonic() < end:
        assert gate.poll() is None
        time.sleep(0.005)
    assert gate.pending is None
    print("SELF TEST PASS: request format, 3 routes, response validation, duplicate/busy, timeout and late-result discard")
    print("No live API call, no ROS motion, all model outputs in these tests are simulated.")


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String

    class InspectionNode(Node):
        def __init__(self):
            super().__init__("inspection_ai_node")
            model = self.declare_parameter("model", os.environ.get("LLM_MODEL", "gpt-6-luna")).value
            mode = self.declare_parameter("mode", "llm").value
            timeout = self.declare_parameter("timeout_sec", 10.0).value
            log_path = self.declare_parameter("log_path", "").value
            if mode not in ("llm", "rule") or not isinstance(model, str) or not model:
                raise ValueError("Unsupported mode/model")
            if not isinstance(timeout, (int, float)) or not 0.1 <= timeout <= 120.0:
                raise ValueError("Invalid timeout_sec")
            if mode == "llm" and not os.environ.get("OPENAI_API_KEY", "").strip():
                raise ValueError("OPENAI_API_KEY is not set")
            self.gate = Gate(mode, model, timeout)
            self.log = None
            if log_path:
                self.log = Path(log_path).expanduser().open("x", encoding="utf-8")
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.publisher = self.create_publisher(String, DECISION_TOPIC, qos)
            self.subscription = self.create_subscription(String, REQUEST_TOPIC, self.on_request, qos)
            # Poll real-time deadlines even if ROS simulation time is paused.
            self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(0.05, self.on_timer, clock=self.steady_clock)
            self.get_logger().info(f"READY: mode={mode}, model={model}, timeout={timeout:.1f}s")
            self.get_logger().info(f"{REQUEST_TOPIC} -> {DECISION_TOPIC}")
            self.get_logger().info("DRY RUN ONLY: no motion commands are implemented")

        def publish_result(self, result):
            encoded = json.dumps(result, ensure_ascii=False, allow_nan=False)
            if self.log:
                self.log.write(encoded + "\n")
                self.log.flush()
            message = String()
            message.data = encoded
            self.publisher.publish(message)
            self.get_logger().info(encoded)

        def on_request(self, message):
            result = self.gate.submit(message.data)
            if result is not None:
                self.publish_result(result)
            else:
                self.get_logger().info("Inspection request accepted; inference worker started")

        def on_timer(self):
            result = self.gate.poll()
            if result is not None:
                self.publish_result(result)

        def close_log(self):
            if self.log:
                self.log.close()
                self.log = None

    rclpy.init()
    node = None
    try:
        node = InspectionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_log()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        self_test()
    else:
        try:
            main()
        except (ValueError, OSError) as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            sys.exit(1)

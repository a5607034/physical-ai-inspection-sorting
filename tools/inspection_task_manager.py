#!/usr/bin/env python3
"""One-shot Physical AI sorting / explicit demo reset, for MOCK hardware only.

The manager initiates a fresh inspection request and validates the matching
preview. An operator must opt into execution for every run; unsolicited previews
never start motion. Existing C++ skills plan, validate and execute each stage.
No automatic retry or recovery from a partially completed task.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
import xml.etree.ElementTree as ET

PART = "part_01"
FIXTURE = "inspection_fixture"
TRAYS = ("pass_tray", "review_tray")
STATIONS = (FIXTURE, *TRAYS)
REQ_TOPIC = "/inspection/request"
DEC_TOPIC = "/inspection/decision"
FINGER = "gripper_left_finger_joint"
TOUCH = {"gripper_left_finger_link", "gripper_right_finger_link"}
ROUTE = {"C": "pass_tray", "R": "review_tray", "U": None}
MODEL = "gpt-6-luna"
PROMPT = "573decb6f44b"
# Revised, feasible layout, verified with the user's MoveIt setup.
SUPPORTS = {
    "work_table": ((0.45, 1.00, 0.16), (0.80, 0.60, 0.08)),
    FIXTURE: ((0.45, 1.00, 0.215), (0.16, 0.14, 0.03)),
    "pass_tray": ((0.67, 0.84, 0.21), (0.16, 0.16, 0.02)),
    "review_tray": ((0.23, 0.84, 0.21), (0.16, 0.16, 0.02)),
}
# The existing C++ programs are the sole arm motion executors.
# stage name, launch filename stem, success marker
SKILLS = {
    "descend": ("arm_repick_descent_test", "REPICK DESCENT EXECUTION SUCCESS"),
    "release": ("arm_repick_lift_test", "REPICK LIFT EXECUTION SUCCESS: stage=release"),
    "lift": ("arm_repick_lift_test", "REPICK LIFT EXECUTION SUCCESS: stage=lift"),
    "transfer": ("arm_transfer_test", "TRANSFER EXECUTION SUCCESS"),
    "approach": ("arm_place_test", "APPROACH SUCCESS: part attached, strict ACM"),
    "place": ("arm_place_test", "PLACEMENT SUCCESS: world object verified; original ACM restored"),
    "retreat": ("arm_retreat_test", "RETREAT EXECUTION SUCCESS"),
}
STEPS = ("descend", "close", "attach", "release", "lift",
         "transfer", "approach", "place", "open", "retreat")


class StopTask(RuntimeError):
    pass


def require(condition, message):
    if not condition:
        raise StopTask(message)


def strict_json(raw):
    def pairs(items):
        result = {}
        for k, v in items:
            if k in result:
                raise ValueError("duplicate JSON key")
            result[k] = v
        return result
    def bad_constant(value):
        raise ValueError(f"invalid JSON constant: {value}")
    return json.loads(raw, object_pairs_hook=pairs, parse_constant=bad_constant)


def validated_target(row, request, model, prompt_version):
    """Return allowed station or None for HOLD. A valid preview is NOT authorization."""
    require(isinstance(row, dict), "Invalid decision JSON")
    require(type(row.get("schema_version")) is int and row["schema_version"] == 1,
            "Unexpected decision schema")
    for key in ("request_id", "part_id", "memo"):
        require(row.get(key) == request[key], f"Decision does not match request: {key}")
    if row.get("status") == "ERROR":
        raise StopTask(f"AI rejected request: {str(row.get('error'))[:300]}")
    require(row.get("validated") is True and row.get("dry_run") is True and
            row.get("motion_requested") is False and row.get("error") is None,
            "Preview validation / motion flags are invalid")
    require(row.get("mode") == "llm" and row.get("api_called") is True and
            row.get("model") == model and row.get("response_model") == model and
            row.get("prompt_version") == prompt_version and
            isinstance(row.get("response_id"), str) and bool(row["response_id"]),
            "Actual expected LLM inference metadata not verified")
    elapsed = row.get("elapsed_s")
    require(type(elapsed) in (float, int) and math.isfinite(elapsed) and elapsed >= 0,
            "Invalid AI timing")
    state = row.get("state")
    quote = row.get("quote")
    require(isinstance(state, str) and state in ROUTE, "Unknown AI state")
    require(isinstance(quote, str) and bool(quote.strip()) and len(quote) <= 200 and
            quote in request["memo"], "Evidence is not a literal substring of this memo")
    target = ROUTE[state]
    require(row.get("target") == target and
            row.get("decision") == (target if target else "HOLD") and
            row.get("status") == ("OK" if target else "HOLD"),
            "State, status and allowed destination disagree")
    return target


def stage_command(ws, step, source, target, execute):
    require(source in STATIONS and target in STATIONS and source != target,
            "Unsupported source/target")
    script, marker = SKILLS[step]
    launch = ws / "src/my_robot_bringup_arm/launch" / f"{script}.launch.py"
    args = []
    if step in ("descend", "release", "lift"):
        args.append(f"source:={source}")
        if step != "descend":
            args.append(f"stage:={step}")
    else:
        args.append(f"target:={target}")
        if step in ("approach", "place"):
            args.append(f"stage:={step}")
        elif step == "retreat":
            args.append("tcp_z:=0.38")
    return ["ros2", "launch", str(launch), *args,
            f"execute_motion:={'true' if execute else 'false'}",
            "use_sim_time:=false"], marker


def validate_stage_output(code, lines, marker, execute=True):
    require(code == 0, f"Launch returned exit code {code}")
    output = "\n".join(lines)
    require("TEST COMPLETE" in output, "Child did not report TEST COMPLETE")
    require(marker in output if execute else "PLAN ONLY: no trajectory sent for execution" in output,
            "Child did not report expected success (launch exit alone is insufficient)")
    f = re.search(r"CARTESIAN FRACTION: ([0-9.]+)", output)
    require(f is not None and float(f.group(1)) >= 0.999999999,
            "Complete Cartesian path not demonstrated")
    v = re.search(r"valid_states=(\d+)/(\d+)", output)
    require(v is not None and int(v.group(1)) == int(v.group(2)) > 0,
            "Waypoint validity not demonstrated")
    if execute:
        require("Mode: EXECUTE" in output and "Execute request success!" in output,
                "Trajectory execution not demonstrated")
    metrics = {"cartesian_fraction": float(f.group(1)),
               "valid_states": int(v.group(1)), "path_points": int(v.group(2))}
    m = re.search(r"CARTESIAN FRACTION: [^\n]+wall=([0-9.]+) s", output)
    if m:
        metrics["planning_s"] = float(m.group(1))
    m = re.search(r"PATH VALIDATED:[^\n]+duration=([0-9.]+) s", output)
    if m:
        metrics["trajectory_duration_s"] = float(m.group(1))
    m = re.search(r"MEASURED (?:NOMINAL )?TCP:[^\n]+error=([0-9.]+) m", output)
    if m:
        metrics["measured_tcp_error_m"] = float(m.group(1))
    return metrics


def matrix_signature(matrix):
    names = list(matrix.entry_names)
    rows = [list(row.enabled) for row in matrix.entry_values]
    defaults = dict(zip(matrix.default_entry_names, matrix.default_entry_values))
    n = len(names)
    require(n and len(set(names)) == n and len(rows) == n and
            all(len(row) == n for row in rows) and
            len(defaults) == len(matrix.default_entry_names) == len(matrix.default_entry_values),
            "Malformed ACM")
    pairs = {}
    for i, a in enumerate(names):
        for j, b in enumerate(names):
            require(rows[i][j] == rows[j][i], "Asymmetric ACM")
            pairs[(a, b)] = bool(rows[i][j])
    for a in SUPPORTS:
        b = PART
        if (a, b) in pairs:
            enabled = pairs[(a, b)]
        elif a in defaults and b in defaults:
            enabled = defaults[a] and defaults[b]
        else:
            enabled = defaults.get(a, defaults.get(b, False))
        require(not enabled, f"ACM already permits {a}/{b}; inspect before running")
    return pairs, defaults


def xyz(point):
    values = (point.x, point.y, point.z)
    require(all(math.isfinite(v) for v in values), "Non-finite geometry")
    return values


def qxyzw(q):
    values = (q.x, q.y, q.z, q.w)
    norm = math.sqrt(sum(x*x for x in values))
    require(math.isfinite(norm) and abs(norm-1) <= 0.001, "Invalid quaternion")
    return tuple(x/norm for x in values)


def rotate(q, v):
    x, y, z, w = q
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def primitive(obj, shape, frame, dims):
    require(obj.header.frame_id == frame and len(obj.primitives) == len(obj.primitive_poses) == 1
            and not obj.meshes and not obj.planes, f"Unexpected geometry of {obj.id}")
    pr = obj.primitives[0]
    require(pr.type == shape and len(pr.dimensions) == len(dims) and
            all(math.isfinite(d) and abs(d-e) <= 1e-5 for d,e in zip(pr.dimensions, dims)),
            f"Unexpected dimensions of {obj.id}")
    a, b = obj.pose, obj.primitive_poses[0]
    qa, qb = qxyzw(a.orientation), qxyzw(b.orientation)
    center = tuple(x+y for x,y in zip(xyz(a.position), rotate(qa, xyz(b.position))))
    axis = rotate(qa, rotate(qb, (0.,0.,1.)))
    return center, axis


def world_part_at(world, station):
    center, axis = primitive(world[PART], 3, "base_link", (0.06, 0.04))
    support_center, support_dims = SUPPORTS[station]
    top = support_center[2] + support_dims[2]/2
    cosz = min(1.0, abs(axis[2]))
    bottom = center[2] - 0.03*cosz - 0.04*math.sqrt(max(0., 1-cosz*cosz))
    require(cosz >= 0.9999 and math.hypot(center[0]-support_center[0],
                                         center[1]-support_center[1]) <= 0.005 and
            abs(bottom-top) <= 0.0005, f"Part not seated on {station}: {center}")
    return center


class Journal:
    def __init__(self, ws):
        self.run_id = uuid.uuid4().hex
        datadir = ws / "data"
        datadir.mkdir(exist_ok=True, parents=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base = datadir / f"inspection_task_{stamp}_{self.run_id[:8]}"
        self.path = base.with_suffix(".jsonl")
        self.raw_path = base.with_suffix(".log")
        self.fp = self.path.open("x", encoding="utf-8")
        try:
            self.raw = self.raw_path.open("x", encoding="utf-8")
        except BaseException:
            self.fp.close()
            raise

    def event(self, event, **fields):
        row = {"timestamp": datetime.now(timezone.utc).isoformat(),
               "run_id": self.run_id, "event": event, **fields}
        msg = json.dumps(row, ensure_ascii=False, allow_nan=False)
        self.fp.write(msg + "\n")
        self.fp.flush()
        print(msg, flush=True)

    def line(self, text):
        self.raw.write(text + "\n")
        self.raw.flush()
        print(text, flush=True)

    def close(self):
        self.raw.close()
        self.fp.close()


def stop_process(proc):
    # Mock only. Interrupt a launch process group, and never run another stage.
    # This does not certify that a controller has cancelled an accepted goal.
    for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


class Manager:
    def __init__(self, ws, journal):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import String

        self.ros = rclpy
        self.String = String
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("inspection_task_manager")
        self.ws, self.j = ws, journal
        self.qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.motion_attempted = False
        self.completed = []
        self.baseline_acm = None

    def close(self):
        self.node.destroy_node()
        if self.ros.ok():
            self.ros.shutdown()

    def wait_future(self, future, timeout, label):
        end = time.monotonic()+timeout
        while not future.done():
            remaining = end-time.monotonic()
            if remaining <= 0:
                raise StopTask(f"{label}: response timeout; outcome may be unknown")
            self.ros.spin_once(self.node, timeout_sec=min(0.1, remaining))
        result = future.result()
        require(result is not None, f"{label}: no result")
        return result

    def call(self, srv, name, request, timeout=15.0):
        client = self.node.create_client(srv, name)
        try:
            require(client.wait_for_service(timeout_sec=15.0), f"Service unavailable: {name}")
            return self.wait_future(client.call_async(request), timeout, name)
        finally:
            self.node.destroy_client(client)

    def decision(self, memo, model, prompt_version):
        req = {"request_id": "SORT-"+self.j.run_id, "part_id": PART, "memo": memo}
        require(bool(memo.strip()) and len(memo) <= 1000 and
                len(json.dumps(req, ensure_ascii=False).encode("utf-8")) <= 8192,
                "Memo is empty or too long")
        matches = []
        sent = False

        def receive(message):
            if not sent or len(message.data.encode("utf-8")) > 32768:
                return
            try:
                row = strict_json(message.data)
            except (ValueError, TypeError):
                return
            if isinstance(row, dict) and row.get("request_id") == req["request_id"]:
                matches.append(row)

        sub = self.node.create_subscription(self.String, DEC_TOPIC, receive, self.qos)
        pub = self.node.create_publisher(self.String, REQ_TOPIC, self.qos)
        try:
            end = time.monotonic()+30
            while time.monotonic() < end:
                self.ros.spin_once(self.node, timeout_sec=0.2)
                pubs = self.node.get_publishers_info_by_topic(DEC_TOPIC)
                subs = self.node.get_subscriptions_info_by_topic(REQ_TOPIC)
                ai_pub = [p for p in pubs if p.node_name == "inspection_ai_node"
                          and p.node_namespace == "/"]
                ai_sub = [s for s in subs if s.node_name == "inspection_ai_node"
                          and s.node_namespace == "/"]
                require(len(pubs) <= 1 and len(ai_sub) <= 1, "Multiple AI decision endpoints")
                matched_pubs = (sub.get_publisher_count() if hasattr(sub, "get_publisher_count")
                                else self.node.count_publishers(DEC_TOPIC))
                if (len(pubs) == len(ai_pub) == len(ai_sub) == 1 and
                        pub.get_subscription_count() >= 1 and matched_pubs >= 1):
                    break
            else:
                raise StopTask("AI discovery timed out; start one inspection_ai_node in LLM mode")
            self.j.event("ai_request", **req)
            start = time.monotonic()
            msg = self.String()
            msg.data = json.dumps(req, ensure_ascii=False)
            sent = True
            pub.publish(msg)  # exactly once; no retry or cached decision
            end = start+25
            while not matches and time.monotonic() < end:
                self.ros.spin_once(self.node, timeout_sec=0.1)
            require(len(matches) == 1, "No unique matching fresh decision within deadline")
            row = matches[0]
            target = validated_target(row, req, model, prompt_version)
            self.j.event("ai_decision", target=target, ai_result=row,
                         roundtrip_s=round(time.monotonic()-start, 6))
            return target
        finally:
            self.node.destroy_subscription(sub)
            self.node.destroy_publisher(pub)

    def require_mock(self):
        from rcl_interfaces.srv import GetParameters
        req = GetParameters.Request()
        req.names = ["robot_description"]
        response = self.call(GetParameters, "/robot_state_publisher/get_parameters", req)
        require(len(response.values) == 1 and response.values[0].string_value,
                "Cannot verify live robot_description")
        root = ET.fromstring(response.values[0].string_value)
        systems = root.findall("./ros2_control")
        plugins = [s.findtext("./hardware/plugin", "").strip() for s in systems]
        require(root.get("name") == "my_robot" and plugins and
                all(p == "mock_components/GenericSystem" for p in plugins),
                f"Execution restricted to my_robot / GenericSystem mock hardware: {plugins}")
        self.j.event("mock_hardware_verified", plugins=plugins)

    def scene(self):
        from moveit_msgs.srv import GetPlanningScene
        req = GetPlanningScene.Request()
        req.components.components = 4 | 16 | 128
        return self.call(GetPlanningScene, "/get_planning_scene", req).scene

    def require_scene(self, attached, q, station=None, establish=False):
        scene = self.scene()
        world_objects = scene.world.collision_objects
        world = {obj.id: obj for obj in world_objects}
        expected = set(SUPPORTS) | (set() if attached else {PART})
        require(len(world_objects) == len(world) and set(world) == expected,
                f"Unexpected world IDs: {sorted(world)}; do not reset scene automatically")
        for name,(center,dims) in SUPPORTS.items():
            actual, axis = primitive(world[name], 1, "base_link", dims)
            require(math.dist(actual, center) <= 0.0001 and axis[2] > 0.99999,
                    f"Unexpected layout of {name}: {actual}; update YAML to revised workcell")
        sig = matrix_signature(scene.allowed_collision_matrix)
        if establish:
            self.baseline_acm = sig
        else:
            require(sig == self.baseline_acm, "Original ACM changed")
        items = scene.robot_state.attached_collision_objects
        if attached:
            require(len(items) == 1 and items[0].object.id == PART and
                    items[0].link_name == "tool_link" and
                    set(items[0].touch_links) - {"tool_link"} == TOUCH,
                    "Expected one verified attached part")
        else:
            require(not items, "Expected no attached bodies")
            if station:
                center = world_part_at(world, station)
                self.j.event("part_verified", station=station, center_m=center)
        js = scene.robot_state.joint_state
        values = dict(zip(js.name, js.position))
        require(len(js.name)==len(js.position)==len(values) and
                FINGER in values and math.isfinite(values[FINGER]) and
                abs(values[FINGER]-q) <= 0.0005,
                f"Unexpected gripper state; expected {q:.3f}, observed {values.get(FINGER)}")
        return scene

    def require_valid(self, finger=None):
        from moveit_msgs.srv import GetStateValidity
        req = GetStateValidity.Request()
        req.robot_state.is_diff = True
        if finger is not None:
            req.robot_state.joint_state.name = [FINGER]
            req.robot_state.joint_state.position = [float(finger)]
        req.group_name = ""
        result = self.call(GetStateValidity, "/check_state_validity", req)
        require(result.valid, "Whole robot state invalid; do not continue")

    def check_tools(self):
        for step in SKILLS:
            cmd, _ = stage_command(self.ws, step, FIXTURE, TRAYS[0], False)
            require(Path(cmd[2]).is_file(), f"Missing launch file: {cmd[2]}")

    def stage(self, step, source, target):
        cmd, marker = stage_command(self.ws, step, source, target, True)
        self.j.event("stage_started", step=step, command=cmd)
        self.motion_attempted = True
        started = time.monotonic()
        env = dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0", PYTHONUNBUFFERED="1")
        lines = []
        proc = subprocess.Popen(cmd, cwd=self.ws, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                errors="replace", bufsize=1, env=env, start_new_session=True)
        reader_error = []
        def read():
            try:
                for line in proc.stdout:
                    item = line.rstrip("\r\n")
                    lines.append(item)
                    self.j.line(item)
            except Exception as exc:
                reader_error.append(exc)
        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        try:
            try:
                proc.wait(timeout=120)
            except subprocess.TimeoutExpired:
                raise StopTask(f"{step} timed out; inspect motion and ACM before recovery")
        except BaseException:
            stop_process(proc)
            raise
        finally:
            reader.join(timeout=10)
            if not reader.is_alive() and proc.stdout:
                proc.stdout.close()
        require(not reader.is_alive() and not reader_error, "Child log incomplete")
        metrics = validate_stage_output(proc.returncode, lines, marker)
        self.j.event("stage_succeeded", step=step, elapsed_s=round(time.monotonic()-started,6),
                     **metrics)

    def gripper(self, q):
        from rclpy.action import ActionClient
        from action_msgs.msg import GoalStatus
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        step = "close" if q > 0 else "open"
        self.j.event("stage_started", step=step, requested_q_m=q)
        started = time.monotonic()
        client = ActionClient(self.node, FollowJointTrajectory,
                              "/gripper_controller/follow_joint_trajectory")
        handle = None
        try:
            require(client.wait_for_server(timeout_sec=15), "Gripper action server unavailable")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [FINGER]
            point = JointTrajectoryPoint()
            point.positions = [float(q)]
            point.time_from_start.sec = 2
            goal.trajectory.points = [point]
            self.motion_attempted = True
            handle = self.wait_future(client.send_goal_async(goal), 10, "Gripper goal")
            require(handle.accepted, "Gripper goal rejected")
            wrapped = self.wait_future(handle.get_result_async(), 15, "Gripper result")
            require(wrapped.status == GoalStatus.STATUS_SUCCEEDED and
                    wrapped.result.error_code == 0, "Gripper execution did not succeed")
        except BaseException:
            if handle is not None and handle.accepted:
                try:
                    self.wait_future(handle.cancel_goal_async(), 5, "Gripper cancel")
                except BaseException:
                    pass
            raise
        finally:
            client.destroy()
        self.j.event("stage_succeeded", step=step, elapsed_s=round(time.monotonic()-started,6))

    def attach(self):
        from moveit_msgs.srv import ApplyPlanningScene
        from moveit_msgs.msg import AttachedCollisionObject
        self.j.event("stage_started", step="attach")
        started = time.monotonic()
        msg = AttachedCollisionObject()
        msg.link_name = "tool_link"
        msg.object.id = PART
        # ROS 2's byte field defaults to ADD=0. Do not assign a mismatched
        # Python int to a byte field; existing geometry is reused by ID.
        require(msg.object.operation in (0, b"\x00"), "Unexpected ADD default")
        msg.touch_links = sorted(TOUCH)
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.robot_state.attached_collision_objects = [msg]
        self.motion_attempted = True  # planning-scene mutation also needs explicit authorization
        require(self.call(ApplyPlanningScene, "/apply_planning_scene", req).success,
                "Attach failed; inspect scene before retrying")
        self.j.event("stage_succeeded", step="attach",
                     elapsed_s=round(time.monotonic()-started,6))

    def run_task(self, source, target):
        require(source in STATIONS and target in STATIONS and source != target, "Invalid stations")
        self.check_tools()
        self.require_mock()
        self.require_scene(False, 0.0, station=source, establish=True)
        self.require_valid()
        self.j.event("task_started", source=source, target=target, steps=STEPS,
                     execution_authorized=True)
        started = time.monotonic()
        for step in STEPS:
            if step == "descend":
                self.stage(step, source, target)
                self.require_scene(False, 0.0, source)
            elif step == "close":
                self.gripper(0.019)
                self.require_scene(False, 0.019, source)
                self.require_valid()
            elif step == "attach":
                self.attach()
                # Contact with selected support can be valid or negligible
                # at this intermediate state; release C++ skill owns that check.
                self.require_scene(True, 0.019)
            elif step == "open":
                self.gripper(0.0)
                self.require_scene(False, 0.0, target)
                self.require_valid()
            else:
                self.stage(step, source, target)
                if step == "place":
                    self.require_scene(False, 0.019, target)
                elif step == "retreat":
                    self.require_scene(False, 0.0, target)
                else:
                    self.require_scene(True, 0.019)
                self.require_valid()
            self.completed.append(step)
            self.j.event("stage_verified", step=step, completed=len(self.completed))
        self.j.event("task_succeeded", source=source, target=target, completed_steps=self.completed,
                     task_elapsed_s=round(time.monotonic()-started,6))


def self_test():
    req = {"request_id": "SORT-test", "part_id": PART, "memo": "清掃しても痕が残る。"}
    row = {**req, "schema_version":1, "mode":"llm", "model":MODEL, "response_model":MODEL,
           "prompt_version":PROMPT, "response_id":"simulated", "api_called":True,
           "elapsed_s":0.2, "validated":True, "dry_run":True, "motion_requested":False,
           "error":None, "quote":"痕が残る", "status":"OK", "state":"R",
           "target":"review_tray", "decision":"review_tray"}
    assert validated_target(row, req, MODEL, PROMPT) == "review_tray"
    assert validated_target({**row,"state":"C","target":"pass_tray","decision":"pass_tray"},
                            req, MODEL, PROMPT) == "pass_tray"
    assert validated_target({**row,"state":"U","target":None,"decision":"HOLD","status":"HOLD"},
                            req, MODEL, PROMPT) is None
    for changes in ({"request_id":"stale"}, {"part_id":"part_02"}, {"memo":"other"},
                    {"quote":"invented"}, {"validated":False}, {"target":"pass_tray"},
                    {"status":"ERROR"}, {"motion_requested":True}, {"dry_run":False},
                    {"api_called":False}, {"mode":"rule"}, {"response_model":"wrong"},
                    {"prompt_version":"changed"}, {"elapsed_s":float("nan")}):
        try:
            validated_target({**row, **changes}, req, MODEL, PROMPT)
        except StopTask:
            pass
        else:
            raise AssertionError(f"Rejected decision accepted: {changes}")
    for source,target in ((FIXTURE,TRAYS[0]),(FIXTURE,TRAYS[1]),(TRAYS[1],FIXTURE),(TRAYS[0],FIXTURE)):
        for step in SKILLS:
            cmd, marker = stage_command(Path("/mock"), step, source, target, True)
            assert "execute_motion:=true" in cmd and marker
            assert ("source:="+source in cmd) if step in ("descend","release","lift") else ("target:="+target in cmd)
    out = ["Mode: EXECUTE", "CARTESIAN FRACTION: 1.000000 (100.00%), wall=0.01 s",
           "PATH VALIDATED: points=9, valid_states=9/9, duration=2.1 s",
           "Execute request success!", "TRANSFER EXECUTION SUCCESS", "TEST COMPLETE"]
    assert validate_stage_output(0,out,"TRANSFER EXECUTION SUCCESS")["path_points"] == 9
    for code,lines in ((1,out),(0,out[:-1]),(0,["TEST COMPLETE"]),
                       (0,[s.replace("1.000000","0.400000") for s in out])):
        try:
            validate_stage_output(code,lines,"TRANSFER EXECUTION SUCCESS")
        except StopTask:
            pass
        else:
            raise AssertionError("Failed motion accepted")
    # Test the real workflow method with isolated fake IO: fault must stop
    # immediately, and no gripper opening or subsequent stages may be triggered.
    class FakeJournal:
        def event(self, *args, **kwargs):
            pass
    class Fake(Manager):
        def __init__(self, fail=None):
            self.j = FakeJournal()
            self.completed = []
            self.called = []
            self.fail = fail
        def check_tools(self):
            pass
        def require_mock(self):
            pass
        def require_scene(self, *args, **kwargs):
            pass
        def require_valid(self, *args, **kwargs):
            pass
        def record(self, step):
            self.called.append(step)
            if self.fail == step:
                raise StopTask("simulated stage fault")
        def stage(self, step, *args):
            self.record(step)
        def gripper(self, q):
            self.record("close" if q else "open")
        def attach(self):
            self.record("attach")
    for a,b in ((FIXTURE,TRAYS[0]),(FIXTURE,TRAYS[1]),(TRAYS[1],FIXTURE)):
        fake = Fake()
        fake.run_task(a,b)
        assert fake.called == fake.completed == list(STEPS)
        for fail in STEPS:
            fake = Fake(fail)
            try:
                fake.run_task(a,b)
            except StopTask:
                assert fake.called == list(STEPS[:STEPS.index(fail)+1])
                assert fake.completed == list(STEPS[:STEPS.index(fail)])
            else:
                raise AssertionError("Injected stage fault did not stop")
    print("SELF TEST PASS: C/R/U, fail-closed decisions, both routes/reset, launch result gates, abort at every stage")
    print("No ROS, live AI API or robot motion was used in self-test.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--workspace", type=Path, default=Path.home()/"ros2_ws")
    sub = parser.add_subparsers(dest="command")
    sort = sub.add_parser("sort", help="Fresh live LLM decision, then optional sort from fixture")
    sort.add_argument("--memo", required=True)
    sort.add_argument("--model", default=MODEL)
    sort.add_argument("--prompt-version", default=PROMPT)
    sort.add_argument("--execute-motion", action="store_true", help="Authorize one MOCK sort")
    reset = sub.add_parser("reset", help="Explicit deterministic return from a tray to fixture")
    reset.add_argument("--source", required=True, choices=TRAYS)
    reset.add_argument("--execute-motion", action="store_true", help="Authorize one MOCK reset")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    if not args.command:
        parser.error("Choose sort, reset or --self-test")
    ws = args.workspace.expanduser().resolve()
    if not (ws/"src").is_dir():
        parser.error("ROS workspace not found")
    data = ws/"data"
    data.mkdir(exist_ok=True)
    # One cooperating task manager at a time. Do not use RViz/manual CLI motion concurrently.
    lock = (data/".inspection_task.lock").open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("ERROR: another inspection_task_manager is running", file=sys.stderr)
        lock.close()
        return 1
    j = None
    manager = None
    target = None
    start = time.monotonic()
    try:
        j = Journal(ws)
        print(f"JSONL: {j.path}\nChild log: {j.raw_path}", flush=True)
        j.event("run_started", command=args.command, execution_authorized=args.execute_motion)
        if args.command == "reset" and not args.execute_motion:
            j.event("result", status="PREVIEW_OK", source=args.source, target=FIXTURE,
                    planned_steps=STEPS, motion_requested=False)
            return 0
        manager = Manager(ws,j)
        if args.command == "sort":
            target = manager.decision(args.memo, args.model, args.prompt_version)
            source = FIXTURE
            if target is None:
                j.event("result", status="HOLD", target=None, motion_requested=False, completed_steps=[])
                return 0
            if not args.execute_motion:
                j.event("result", status="PREVIEW_OK", source=source, target=target,
                        planned_steps=STEPS, motion_requested=False)
                return 0
        else:
            source,target = args.source,FIXTURE
        manager.run_task(source,target)
        j.event("result", status="SUCCESS", source=source, target=target, motion_requested=True,
                completed_steps=manager.completed, run_elapsed_s=round(time.monotonic()-start,6))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        error = str(exc) or type(exc).__name__
        fields = {"status":"ERROR", "error":error, "target":target,
                  "motion_requested": bool(manager and manager.motion_attempted),
                  "completed_steps": manager.completed if manager else [],
                  "run_elapsed_s":round(time.monotonic()-start,6)}
        if j:
            j.event("result", **fields)
        else:
            print(f"ERROR: {error}", file=sys.stderr)
        print("STOP: no further commands. If motion/scene update was attempted, inspect current"
              " joint state, attachments, ACM and any recovery path before manual recovery.",
              file=sys.stderr, flush=True)
        return 1
    finally:
        try:
            if manager:
                manager.close()
        finally:
            if j:
                j.close()
            lock.close()


if __name__ == "__main__":
    sys.exit(main())

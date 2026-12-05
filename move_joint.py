#!/usr/bin/env python3
"""Move one or several NERO joints through the running agx_arm_ctrl ROS2 driver.

This is the unified version of move_joint.py (single joint) and
move_joints.py (multiple joints). One command-line interface covers both:

  * single joint:   --joint joint6 --delta 5 --deg
  * several joints: --delta joint1:5,joint3:-10 --deg
  * absolute moves: --to 1:0.2,4:-0.5

Why all seven joints are always published
-----------------------------------------
`agx_arm_ctrl_single_node._control_arm_joints()` builds its command as
`[arm_joints.get(name, 0) for name in arm_joint_names]`, so any joint missing
from the message is commanded to 0 rad. Publishing only the joint(s) you want
to change would send the whole arm to its zero pose. This script therefore
reads `/feedback/joint_states`, keeps the measured value for every untouched
joint and only replaces the selected one(s).

Moving several joints in one message makes the driver send the whole 7-element
list to `move_j()`, so the arm plans one synchronised motion. `--sequential`
sends one message per joint instead, waiting for each to arrive, which is the
safer way to test several joints for the first time.

Pre-flight checks
-----------------
A disabled joint keeps its brake engaged and silently ignores move commands, so
the script reads `/feedback/motor_status` and `/feedback/arm_status` first and
refuses to send a command the arm cannot execute. Use --enable to re-enable all
joints through `/enable_agx_arm` before moving.

The driver is started with `control_enabled:=false`, which makes it ignore all
control messages, so the script opens the `/control_enable` gate before moving
and closes it again afterwards (use --keep-gate-open to leave it open).

Examples
--------
    python3 move_joint.py --list
    python3 move_joint.py --joint joint6 --delta 5 --deg
    python3 move_joint.py --joint 3 --to -0.4
    python3 move_joint.py --joint joint1 --delta 0.1 --dry-run
    python3 move_joint.py --delta joint1:5,joint3:-10 --deg
    python3 move_joint.py --to 1:0.2,4:-0.5
    python3 move_joint.py --delta joint5:3,joint6:-3 --deg --sequential
    python3 move_joint.py --delta joint1:5 --deg --enable
"""

import argparse
import math
import os
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

# The driver on this host usually runs with ROS_LOCALHOST_ONLY=1 while this shell
# may already export ROS_LOCALHOST_ONLY=0, so the value is forced (not defaulted)
# before rclpy creates its participant. Override with NERO_ROS_LOCALHOST_ONLY=0/1.
PREFERRED_LOCALHOST_ONLY = os.environ.get("NERO_ROS_LOCALHOST_ONLY", "1")

ARM_JOINTS = [f"joint{index}" for index in range(1, 8)]

# Limits from pyAgxArm's NERO config (radians).
JOINT_LIMITS = {
    "joint1": (-2.705261, 2.705261),
    "joint2": (-1.745330, 1.745330),
    "joint3": (-2.757621, 2.757621),
    "joint4": (-1.012291, 2.146755),
    "joint5": (-2.757621, 2.757621),
    "joint6": (-0.733039, 0.872665),
    "joint7": (-1.570797, 1.570797),
}

FEEDBACK_TOPIC = "/feedback/joint_states"
CONTROL_TOPIC = "/control/move_j"
GATE_SERVICE = "/control_enable"
ENABLE_SERVICE = "/enable_agx_arm"
MOTOR_TOPIC = "/feedback/motor_status"
ARM_STATUS_TOPIC = "/feedback/arm_status"


class JointMover(Node):
    def __init__(self, control_topic):
        super().__init__("nero_move_joint")
        self._latest = {}
        self._motor_enabled = {}
        self._arm_message = None
        self._pub = self.create_publisher(JointState, control_topic, 10)
        self._gate = self.create_client(SetBool, GATE_SERVICE)
        self._enable = self.create_client(SetBool, ENABLE_SERVICE)
        self.create_subscription(JointState, FEEDBACK_TOPIC, self._on_feedback, 10)
        self.create_subscription(DiagnosticArray, MOTOR_TOPIC, self._on_motor_status, 10)
        self.create_subscription(DiagnosticArray, ARM_STATUS_TOPIC, self._on_arm_status, 10)

    def _on_feedback(self, msg):
        positions = {}
        for index, name in enumerate(msg.name):
            if index < len(msg.position) and not math.isnan(msg.position[index]):
                positions[name] = float(msg.position[index])
        self._latest = positions

    def _on_motor_status(self, msg):
        enabled = {}
        for entry in msg.status:
            for item in entry.values:
                if item.key == "enabled":
                    enabled[entry.name] = item.value.lower() == "true"
        if enabled:
            self._motor_enabled = enabled

    def _on_arm_status(self, msg):
        for entry in msg.status:
            self._arm_message = entry.message
            break

    def wait_for_feedback(self, timeout):
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(joint in self._latest for joint in ARM_JOINTS):
                return True
        return False

    def wait_for_status(self, timeout=3.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._motor_enabled and self._arm_message is not None:
                return True
        return False

    def positions(self):
        return {joint: self._latest[joint] for joint in ARM_JOINTS if joint in self._latest}

    def joint_enabled(self, joint):
        return self._motor_enabled.get(joint)

    def enabled_map(self):
        return dict(self._motor_enabled)

    def arm_message(self):
        return self._arm_message

    def _call_set_bool(self, client, service, value, timeout):
        if not client.wait_for_service(timeout_sec=min(timeout, 5.0)):
            return False, f"service {service} is not available"
        request = SetBool.Request()
        request.data = value
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            return False, f"{service} call timed out after {timeout}s"
        response = future.result()
        return bool(response.success), response.message

    def set_gate(self, open_gate, timeout=5.0):
        return self._call_set_bool(self._gate, GATE_SERVICE, open_gate, timeout)

    def enable_arm(self, timeout=60.0):
        # The driver may wait up to 30 s for low-speed feedback before enabling.
        return self._call_set_bool(self._enable, ENABLE_SERVICE, True, timeout)

    def publish_target(self, target):
        msg = JointState()
        msg.name = list(ARM_JOINTS)
        msg.position = [float(target[joint]) for joint in ARM_JOINTS]
        self._pub.publish(msg)

    def wait_until_reached(self, targets, tolerance, timeout):
        """Wait until every joint in `targets` (name -> rad) is within tolerance."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(
                self._latest.get(joint) is not None
                and abs(self._latest[joint] - value) <= tolerance
                for joint, value in targets.items()
            ):
                return True, {joint: self._latest[joint] for joint in targets}
        return False, {joint: self._latest.get(joint) for joint in targets}


def normalize_joint(name, parser):
    """Accept 'joint1' or '1' and return the canonical joint name."""
    name = name.strip().lower()
    if name.isdigit():
        name = f"joint{name}"
    if name not in JOINT_LIMITS:
        parser.error(f"unknown joint '{name}', expected one of {', '.join(ARM_JOINTS)}")
    return name


def parse_spec(text, parser):
    """Parse 'joint1:5,joint3:-10' or '1:5,3:-10' into {joint: value}."""
    values = {}
    for token in text.split(","):
        token = token.strip()
        if not token:
            continue
        if ":" not in token:
            parser.error(f"bad entry '{token}', expected <joint>:<value>")
        name, _, raw = token.partition(":")
        name = normalize_joint(name, parser)
        if name in values:
            parser.error(f"joint '{name}' given twice")
        try:
            values[name] = float(raw.strip())
        except ValueError:
            parser.error(f"bad value in '{token}', expected a number")
    if not values:
        parser.error("no joints given")
    # Keep a stable joint1..joint7 order regardless of the input order.
    return {joint: values[joint] for joint in ARM_JOINTS if joint in values}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Move one or several NERO joints via the agx_arm_ctrl ROS2 driver."
    )
    parser.add_argument("--joint", help="single joint to move: joint1..joint7 (or 1..7)")
    parser.add_argument("--list", action="store_true", help="print current joint positions and exit")
    parser.add_argument("--deg", action="store_true", help="interpret --delta/--to values as degrees")
    parser.add_argument("--sequential", action="store_true",
                        help="move one joint after another instead of all at once")
    parser.add_argument("--max-step", type=float, default=0.5,
                        help="refuse a per-joint move larger than this many radians (default 0.5)")
    parser.add_argument("--force", action="store_true", help="bypass --max-step")
    parser.add_argument("--tolerance", type=float, default=0.02,
                        help="arrival tolerance in radians (default 0.02)")
    parser.add_argument("--timeout", type=float, default=15.0,
                        help="seconds to wait for feedback and for the motion (default 15)")
    parser.add_argument("--topic", default=CONTROL_TOPIC, help=f"control topic (default {CONTROL_TOPIC})")
    parser.add_argument("--dry-run", action="store_true", help="print the command without publishing")
    parser.add_argument("--enable", action="store_true",
                        help="enable all joints through /enable_agx_arm before moving")
    parser.add_argument("--keep-gate-open", action="store_true",
                        help="do not close the control gate after the move")
    parser.add_argument("--no-gate", action="store_true",
                        help="do not touch the control gate (driver must already have it open)")
    parser.add_argument("--yes", action="store_true", help="skip the interactive confirmation")
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--delta",
                        help="relative move: a number with --joint, or joint:value list "
                             "(e.g. joint1:5,joint3:-10)")
    target.add_argument("--to",
                        help="absolute target: a number with --joint, or joint:value list "
                             "(e.g. 1:0.2,4:-0.5)")
    args = parser.parse_args()

    if args.list:
        return args
    if args.delta is None and args.to is None:
        parser.error("one of --delta or --to is required (or use --list)")

    text = args.delta if args.delta is not None else args.to
    args.absolute = args.to is not None
    if args.joint:
        # Single-joint scalar form: --joint joint6 --delta 5
        joint = normalize_joint(args.joint, parser)
        if ":" in text:
            parser.error("--joint takes a single number; drop --joint to use the joint:value list")
        try:
            args.values = {joint: float(text.strip())}
        except ValueError:
            parser.error(f"bad value '{text}', expected a number")
    else:
        if ":" not in text:
            parser.error("--joint is required for a single number, otherwise use <joint>:<value>")
        args.values = parse_spec(text, parser)
    return args


def to_radians(value, use_degrees):
    return math.radians(value) if use_degrees else value


def print_positions(title, positions, highlight=(), enabled=None):
    print(title)
    for joint in ARM_JOINTS:
        if joint not in positions:
            continue
        marker = " <-- target" if joint in highlight else ""
        state = ""
        if enabled and joint in enabled:
            state = "  enabled" if enabled[joint] else "  DISABLED"
        print(f"  {joint}: {positions[joint]:+.4f} rad ({math.degrees(positions[joint]):+7.2f} deg)"
              f"{state}{marker}")


def print_command(current, targets):
    print("\nCommand:")
    for joint, value in targets.items():
        step = value - current[joint]
        print(f"  {joint}: {current[joint]:+.4f} -> {value:+.4f} rad "
              f"({math.degrees(step):+.2f} deg)")
    untouched = [joint for joint in ARM_JOINTS if joint not in targets]
    if untouched:
        print(f"  {', '.join(untouched)}: keep their current values")


def connect(args):
    """Start a node and wait for joint feedback, retrying with the other
    ROS_LOCALHOST_ONLY setting if the driver cannot be discovered."""
    fallback = "0" if PREFERRED_LOCALHOST_ONLY == "1" else "1"
    for value in (PREFERRED_LOCALHOST_ONLY, fallback):
        os.environ["ROS_LOCALHOST_ONLY"] = value
        rclpy.init()
        node = JointMover(args.topic)
        if node.wait_for_feedback(args.timeout):
            print(f"connected to the driver (ROS_LOCALHOST_ONLY={value})\n")
            return node
        node.destroy_node()
        rclpy.shutdown()
        print(f"no feedback with ROS_LOCALHOST_ONLY={value}, retrying ...", file=sys.stderr)
    return None


def build_targets(current, values, args):
    """Return (targets, clamped) where targets holds the clamped rad values."""
    targets = {}
    clamped = []
    for joint, raw in values.items():
        wanted = to_radians(raw, args.deg) if args.absolute else current[joint] + to_radians(raw, args.deg)
        low, high = JOINT_LIMITS[joint]
        value = min(max(wanted, low), high)
        if value != wanted:
            clamped.append((joint, wanted, low, high))
        targets[joint] = value
    return targets, clamped


def report_result(joint, final, target, tolerance):
    if final is None:
        print(f"  {joint}: no feedback while waiting for the motion")
        return False
    error = final - target
    ok = abs(error) <= tolerance
    print(f"  {joint}: {final:+.4f} rad ({math.degrees(final):+7.2f} deg), "
          f"error {error:+.4f} rad -> {'reached' if ok else 'TIMEOUT'}")
    return ok


def main():
    args = parse_args()
    node = connect(args)
    if node is None:
        print(f"ERROR: no joint feedback on {FEEDBACK_TOPIC} within {args.timeout}s", file=sys.stderr)
        return 2

    try:
        current = node.positions()
        node.wait_for_status(3.0)
        enabled = node.enabled_map()
        arm_message = node.arm_message()

        if args.list:
            print_positions("Current joint positions:", current, enabled=enabled)
            print(f"\nArm status: {arm_message}")
            return 0

        targets, clamped = build_targets(current, args.values, args)
        selected = list(targets)

        print_positions("Current joint positions:", current, highlight=selected, enabled=enabled)
        print(f"\nArm status: {arm_message}")

        too_large = [
            (joint, targets[joint] - current[joint])
            for joint in selected
            if abs(targets[joint] - current[joint]) > args.max_step
        ]
        if too_large and not args.force:
            for joint, step in too_large:
                print(f"ERROR: {joint} step {step:+.4f} rad exceeds --max-step {args.max_step} rad",
                      file=sys.stderr)
            print("use --force to override", file=sys.stderr)
            return 3

        for joint, wanted, low, high in clamped:
            print(f"WARNING: {joint} clamped from {wanted:+.4f} to its limit "
                  f"[{low:+.4f}, {high:+.4f}] rad")

        if len(targets) == 1:
            joint, value = next(iter(targets.items()))
            step = value - current[joint]
            print(f"Command: {joint} {current[joint]:+.4f} -> {value:+.4f} rad "
                  f"({math.degrees(step):+.2f} deg), other joints keep their current values")
        else:
            print_command(current, targets)
        if len(targets) > 1:
            mode = "one joint at a time" if args.sequential else "all at once"
            print(f"Mode:    {mode}")
        print(f"Topic:   {args.topic}")

        if args.enable:
            print("\nenabling all joints through /enable_agx_arm ...")
            ok, message = node.enable_arm()
            print(f"enable: {message}")
            node.wait_for_status(3.0)
            enabled = node.enabled_map()

        disabled = [joint for joint in selected if enabled.get(joint) is False]
        if disabled:
            print(f"\nERROR: {', '.join(disabled)} disabled, their brakes stay engaged and the "
                  "arm will ignore this command.", file=sys.stderr)
            print(
                "hint: re-enable the arm, e.g. "
                'ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: true}" '
                "or rerun with --enable",
                file=sys.stderr,
            )
            return 6

        if args.dry_run:
            print("\n--dry-run: nothing published")
            return 0

        if not args.yes and sys.stdin.isatty():
            answer = input("\nSend this command to the arm? [y/N] ").strip().lower()
            if answer not in ("y", "yes"):
                print("Aborted.")
                return 1

        if not args.no_gate:
            ok, message = node.set_gate(True)
            print(f"control gate open : {message}")
            if not ok:
                print("ERROR: could not open the control gate", file=sys.stderr)
                return 4

        all_reached = True
        if args.sequential and len(selected) > 1:
            for joint in selected:
                # Re-read the feedback so a slow joint cannot accumulate error.
                node.wait_for_feedback(2.0)
                current = node.positions()
                single, _ = build_targets(current, {joint: args.values[joint]}, args)
                step_target = dict(current)
                step_target[joint] = single[joint]
                print(f"\nmoving {joint} -> {single[joint]:+.4f} rad ...")
                node.publish_target(step_target)
                reached, final = node.wait_until_reached(
                    {joint: single[joint]}, args.tolerance, args.timeout)
                all_reached = report_result(joint, final.get(joint), single[joint], args.tolerance) and all_reached
                if not reached:
                    node.wait_for_status(2.0)
                    print(f"arm status after the move: {node.arm_message()}", file=sys.stderr)
                    break
        else:
            step_target = dict(current)
            step_target.update(targets)
            print("\ncommand published, waiting for the arm to reach the target(s) ...")
            node.publish_target(step_target)
            reached, final = node.wait_until_reached(targets, args.tolerance, args.timeout)
            for joint in selected:
                ok = report_result(joint, final.get(joint), targets[joint], args.tolerance)
                all_reached = ok and all_reached
            if not reached:
                node.wait_for_status(2.0)
                print(f"arm status after the move: {node.arm_message()}", file=sys.stderr)

        if not args.no_gate and not args.keep_gate_open:
            ok, message = node.set_gate(False)
            print(f"control gate close: {message}")

        return 0 if all_reached else 5
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())

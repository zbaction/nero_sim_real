"""Send deliberate MuJoCo arm-joint changes through the local NERO ROS driver."""

import code
import json
import math
import os
import subprocess
import time
from collections.abc import Mapping
from contextlib import contextmanager

from nero_control import ARM_JOINTS
from nero_feedback import FeedbackPose, SocketCanFeedback


COMMAND_TOPIC = "/control/move_j"
DRIVER_NAME = "agx_arm_ctrl_single_node"
STEP_PERIOD = 0.05
MIN_MOVE = math.radians(0.005)
MAX_MOVE = math.radians(1.0)
COMMAND_RATE = math.radians(1.0)
MAX_COMMAND_RATE = math.radians(20.0)
MAX_TARGET_INCREMENT = math.radians(0.5)
MAX_TRACKING_ERROR = math.radians(0.45)
ARRIVAL_TOLERANCE = math.radians(0.10)
STATUS_MAX_AGE = 0.5
START_STATUS_TIMEOUT = 1.0


def checked_target(start, requested, limits, *, max_move=MAX_MOVE):
    if not requested or requested.keys() - set(ARM_JOINTS):
        raise ValueError("Supply one or more arm joints joint1 through joint7 in radians")
    result = []
    for name, current in zip(ARM_JOINTS, start, strict=True):
        target = float(requested.get(name, current))
        lower, upper = limits[name]
        if not lower <= current <= upper:
            raise ValueError(f"{name}: measured angle is outside the shared command limits")
        if not math.isfinite(target) or not lower <= target <= upper:
            raise ValueError(f"{name}: target is outside the shared command limits")
        if abs(target - current) > max_move + 1e-12:
            raise ValueError(f"{name}: each command may move at most {math.degrees(max_move):g} degrees")
        result.append(target)
    return tuple(result)


def sdk_limits(channel):
    # The ROS driver uses system Python, where its installed SDK is available.
    script = (
        "import json, sys; "
        "from pyAgxArm import ArmModel, NeroFW, create_agx_arm_config; "
        "print(json.dumps(create_agx_arm_config(robot=ArmModel.NERO, "
        "firmeware_version=NeroFW.V111, channel=sys.argv[1])['joint_limits']))"
    )
    return json.loads(
        subprocess.check_output(["/usr/bin/python3", "-c", script, channel], text=True, timeout=5)
    )


class RosJointOutput:
    def __init__(self, channel):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.duration import Duration
        from rclpy.qos import QoSProfile
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from std_srvs.srv import SetBool

        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        self.ros = rclpy
        self.joint_message = JointState
        self.gate_message = SetBool
        self.hardware_id = f"{channel}:arm"
        self.status = None
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(f"nero_mujoco_joint_output_{os.getpid()}")
        self.publisher = self.node.create_publisher(
            JointState, COMMAND_TOPIC, QoSProfile(depth=1, lifespan=Duration(seconds=0.2))
        )
        self.node.create_subscription(DiagnosticArray, "/feedback/arm_status", self.receive_status, 1)
        self.gate_service = self.node.create_client(SetBool, "/control_enable")

    def wait_ready(self):
        deadline = time.monotonic() + 3
        pending = RuntimeError("ROS 2 NERO command subscriber or arm status is unavailable")
        while time.monotonic() < deadline:
            self.ros.spin_once(self.node, timeout_sec=0.05)
            if self.status is not None and self.publisher.get_subscription_count():
                try:
                    self.check_driver()
                    self.check_status()
                except RuntimeError as error:
                    pending = error
                else:
                    return
        raise pending

    def receive_status(self, message):
        for entry in message.status:
            if entry.hardware_id == self.hardware_id:
                values = {item.key: item.value for item in entry.values}
                stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                self.status = stamp, entry.level == entry.OK, values

    def check_driver(self):
        subscribers = self.node.get_subscriptions_info_by_topic(COMMAND_TOPIC)
        if len(subscribers) != 1 or subscribers[0].node_name != DRIVER_NAME:
            raise RuntimeError("Expected one local NERO ROS 2 joint command subscriber")
        for topic, _ in self.node.get_topic_names_and_types():
            if topic.startswith("/control/"):
                for endpoint in self.node.get_publishers_info_by_topic(topic):
                    if endpoint.node_name != self.node.get_name():
                        raise RuntimeError(f"Another ROS controller is publishing to {topic}")

    def check_status(self, *, timeout=0.0):
        deadline = time.monotonic() + timeout
        wait = 0.0
        while True:
            self.ros.spin_once(self.node, timeout_sec=wait)
            if self.status is not None:
                stamp, level_ok, values = self.status
                age = self.node.get_clock().now().nanoseconds / 1e9 - stamp
                if -0.1 <= age <= STATUS_MAX_AGE:
                    break
            wait = deadline - time.monotonic()
            if wait <= 0:
                if self.status is None:
                    raise RuntimeError("No NERO arm status from ROS 2")
                raise RuntimeError("NERO arm status is stale")

        if not level_ok or values.get("arm_status") != "0" or values.get("err_status") != "0":
            raise RuntimeError("NERO reported an arm fault")
        if values.get("ctrl_mode") != "1":
            raise RuntimeError("NERO is not in CAN control mode")

    def set_gate(self, enabled):
        if not self.gate_service.wait_for_service(timeout_sec=0.5):
            raise RuntimeError("ROS 2 /control_enable service is unavailable")
        request = self.gate_message.Request()
        request.data = enabled
        future = self.gate_service.call_async(request)
        self.ros.spin_until_future_complete(self.node, future, timeout_sec=1)
        if not future.done() or not future.result() or not future.result().success:
            raise RuntimeError(f"NERO control gate did not acknowledge {'open' if enabled else 'close'}")

    def publish(self, positions):
        message = self.joint_message()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = list(ARM_JOINTS)
        message.position = list(positions)
        self.publisher.publish(message)

    def close(self):
        self.node.destroy_node()
        self.ros.shutdown()


class JointDrive:
    def __init__(self, arm, viewer, feedback, output, hardware_limits, *, max_move=MAX_MOVE):
        self.arm, self.viewer, self.feedback, self.output = arm, viewer, feedback, output
        self.max_move = max_move
        self.pose = FeedbackPose(arm)
        model_limits = arm.get_limits()
        self.limits = {
            name: (max(model_limits[name][0], hardware_limits[name][0]),
                   min(model_limits[name][1], hardware_limits[name][1]))
            for name in ARM_JOINTS
        }

    def receive(self):
        deadline = time.monotonic() + 0.25
        while (remaining := deadline - time.monotonic()) > 0:
            if not self.viewer.is_running():
                raise InterruptedError("MuJoCo command window closed")
            sample = self.feedback.poll(timeout=remaining)
            if sample is not None:
                return sample
        raise RuntimeError("No fresh seven-axis CAN feedback")

    def align(self):
        # Discard buffered samples collected while the command console was idle.
        self.feedback.poll(timeout=0)
        sample = self.receive()
        with self.viewer.lock():
            self.pose.apply(sample)
        self.viewer.sync(state_only=True)
        return dict(zip(ARM_JOINTS, sample.angles))

    def status(self):
        current = self.align()
        print({name: round(math.degrees(position), 3) for name, position in current.items()}, flush=True)
        return current

    def set_positions(self, requested: Mapping[str, float], *, rate=COMMAND_RATE):
        return self._move_joints(requested, relative=False, rate=rate)

    def _move_joints(self, requested: Mapping[str, float], *, relative: bool, rate: float):
        if not COMMAND_RATE <= rate <= MAX_COMMAND_RATE:
            lower, upper = map(math.degrees, (COMMAND_RATE, MAX_COMMAND_RATE))
            raise ValueError(f"Command rate must be between {lower:g} and {upper:g} degrees per second")
        # The ROS executor is idle at the Python prompt. Wait for a fresh status
        # before opening the control gate, while keeping active-motion checks immediate.
        self.output.check_status(timeout=START_STATUS_TIMEOUT)
        self.output.check_driver()
        current = self.align()
        start = tuple(current.values())
        if relative:
            requested = {name: current[name] + value for name, value in requested.items()}
        target = checked_target(start, requested, self.limits, max_move=self.max_move)
        travel = tuple(end - begin for begin, end in zip(start, target))
        distance = max(map(abs, travel))
        if distance + 1e-12 < MIN_MOVE:
            return dict(zip(ARM_JOINTS, start))

        self.viewer.set_texts((None, None, "DRIVE | Sending MuJoCo targets", None))
        try:
            self.output.set_gate(True)
            after_gate = self.receive().angles
            if self.error(after_gate, start) > ARRIVAL_TOLERANCE:
                raise RuntimeError("The arm moved while starting the command")
            duration = distance / rate
            increment = min(rate * STEP_PERIOD, MAX_TARGET_INCREMENT)
            steps = math.ceil(distance / increment)
            interval = duration / steps
            previous = start
            for index in range(1, steps + 1):
                time.sleep(interval)
                self.wait_for_pose(previous, MAX_TRACKING_ERROR, timeout=0.75)
                self.output.check_driver()
                fraction = index / steps
                position = tuple(begin + delta * fraction for begin, delta in zip(start, travel))
                with self.viewer.lock():
                    self.arm.set_positions(dict(zip(ARM_JOINTS, position)))
                self.viewer.sync(state_only=True)
                if not self.viewer.is_running():
                    raise InterruptedError("MuJoCo command window closed")
                self.output.publish(position)
                previous = position
            measured = self.wait_for_pose(target, ARRIVAL_TOLERANCE, timeout=2)
            print("NERO reached target; maximum error "
                  f"{math.degrees(self.error(measured, target)):.3f} deg", flush=True)
            return dict(zip(ARM_JOINTS, measured))
        finally:
            try:
                self.output.set_gate(False)
            finally:
                self.viewer.set_texts((None, None, "DRIVE | Idle", None))
                self.viewer.sync(state_only=True)

    @staticmethod
    def error(actual, target):
        return max(abs(measured - goal) for measured, goal in zip(actual, target, strict=True))

    def wait_for_pose(self, target, tolerance, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            measured = self.receive().angles
            self.output.check_status()
            if self.error(measured, target) <= tolerance:
                return measured
            time.sleep(STEP_PERIOD)
        raise RuntimeError("NERO did not follow its last commanded position")

    def jog(self, joint, degrees):
        return self.jog_joints({joint: degrees})

    def jog_joints(self, degrees: Mapping[str, float], *, rate=COMMAND_RATE):
        if not degrees or degrees.keys() - set(ARM_JOINTS):
            raise ValueError("Choose one or more arm joints joint1 through joint7")
        offsets = {name: math.radians(float(value)) for name, value in degrees.items()}
        return self._move_joints(offsets, relative=True, rate=rate)


@contextmanager
def connected_drive(arm, viewer, channel, *, max_move=MAX_MOVE):
    limits = sdk_limits(channel)
    feedback = SocketCanFeedback(channel)
    try:
        output = RosJointOutput(channel)
        try:
            yield JointDrive(arm, viewer, feedback, output, limits, max_move=max_move)
        finally:
            output.close()
    finally:
        feedback.close()


def drive_console(arm, viewer, channel):
    with connected_drive(arm, viewer, channel) as drive:
        drive.align()
        drive.output.wait_ready()
        viewer.set_texts((None, None, "DRIVE | Idle", None))
        viewer.sync(state_only=True)
        code.interact(
            banner="status() reads real angles. set_positions({...}) commands radians."
                   " jog('joint6', 0.5) commands a relative angle in degrees.",
            local={"status": drive.status, "set_positions": drive.set_positions,
                   "jog": drive.jog, "drive": drive},
        )

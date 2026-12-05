"""Receive NERO CAN feedback and mirror the measured pose in MuJoCo."""

import errno
import math
import select
import socket
import struct
import time
from dataclasses import dataclass

import mujoco

from nero_control import ARM_JOINTS, FINGER_JOINTS


CAN_FRAME = struct.Struct("=IB3x8s")
JOINT_FRAMES = {0x2A5: ">ii", 0x2A6: ">ii", 0x2A7: ">ii", 0x2A9: ">i"}
GRIPPER_FRAME = 0x2A8
# CAN_ERR_FLAG selects the kernel's error-frame filter list and must stay clear.
STANDARD_DATA_MASK = 0xC00007FF
GROUP_WINDOW = 0.05
FEEDBACK_TIMEOUT = 0.5


@dataclass(frozen=True)
class Feedback:
    angles: tuple[float, ...]
    opening: float | None


class FeedbackDecoder:
    def __init__(self):
        self.groups = {}
        self.gripper = None

    def feed(self, frame, received):
        if len(frame) != CAN_FRAME.size:
            return None
        can_id, dlc, payload = CAN_FRAME.unpack(frame)
        if dlc != 8:
            return None
        if can_id == GRIPPER_FRAME:
            width = struct.unpack_from(">i", payload)[0]
            if payload[7] == 0 and 0 <= width <= 100_000:
                self.gripper = received, width / 1_000_000
            else:
                self.gripper = None
            return None
        if can_id not in JOINT_FRAMES:
            return None

        values = struct.unpack_from(JOINT_FRAMES[can_id], payload)
        if any(abs(value) > 180_000 for value in values):
            self.groups.clear()
            return None
        self.groups = {
            key: group for key, group in self.groups.items() if received - group[0] <= GROUP_WINDOW
        }
        if can_id in self.groups:
            self.groups.clear()
        self.groups[can_id] = received, values
        if len(self.groups) != len(JOINT_FRAMES):
            return None

        angles = tuple(
            math.radians(value / 1_000)
            for key in JOINT_FRAMES
            for value in self.groups[key][1]
        )
        self.groups.clear()
        opening = None
        if self.gripper is not None and received - self.gripper[0] <= FEEDBACK_TIMEOUT:
            opening = self.gripper[1]
        return Feedback(angles, opening)


class SocketCanFeedback:
    def __init__(self, channel):
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("NERO CAN follow requires Linux SocketCAN")
        identifiers = (*JOINT_FRAMES, GRIPPER_FRAME)
        filters = b"".join(struct.pack("=II", can_id, STANDARD_DATA_MASK) for can_id in identifiers)
        with_socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            with_socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            with_socket.bind((channel,))
            with_socket.setblocking(False)
        except OSError:
            with_socket.close()
            raise
        self.socket = with_socket
        self.decoder = FeedbackDecoder()

    def poll(self, timeout=0):
        if not select.select([self.socket], [], [], timeout)[0]:
            return None
        latest = None
        for _ in range(1024):
            try:
                frame = self.socket.recv(CAN_FRAME.size)
            except BlockingIOError:
                break
            feedback = self.decoder.feed(frame, time.monotonic())
            if feedback is not None:
                latest = feedback
        return latest

    def close(self):
        self.socket.close()


class FeedbackPose:
    def __init__(self, arm):
        self.model, self.data = arm.model, arm.data
        arm_ids = [self.model.joint(name).id for name in ARM_JOINTS]
        finger_ids = [self.model.joint(name).id for name in ("gripper", *FINGER_JOINTS)]
        self.arm_positions = self.model.jnt_qposadr[arm_ids]
        self.arm_velocities = self.model.jnt_dofadr[arm_ids]
        self.finger_positions = self.model.jnt_qposadr[finger_ids]
        self.finger_velocities = self.model.jnt_dofadr[finger_ids]
        self.model_limits = self.model.jnt_range[arm_ids]

    def apply(self, sample):
        # This view mirrors encoder positions even past the URDF's simulation limits.
        self.data.qpos[self.arm_positions] = sample.angles
        self.data.qvel[self.arm_velocities] = 0
        if sample.opening is not None:
            half = sample.opening / 2
            self.data.qpos[self.finger_positions] = (sample.opening, half, -half)
            self.data.qvel[self.finger_velocities] = 0
        mujoco.mj_forward(self.model, self.data)

    def exceeded_limits(self, sample):
        return ", ".join(
            f"J{index}" for index, (angle, (lower, upper)) in
            enumerate(zip(sample.angles, self.model_limits), start=1)
            if not lower <= angle <= upper
        )


def follow_hardware(arm, viewer, channel):
    mirror = FeedbackPose(arm)
    bus = latest = None
    last_received = -math.inf
    last_status = ""
    next_open = 0
    transient = {errno.ENETDOWN, errno.ENODEV, errno.ENXIO, errno.ENETRESET}
    try:
        while viewer.is_running():
            now = time.monotonic()
            sample = None
            if bus is None and now >= next_open:
                try:
                    bus = SocketCanFeedback(channel)
                except OSError as error:
                    if error.errno not in transient:
                        raise
                    next_open = now + FEEDBACK_TIMEOUT
            if bus is not None:
                try:
                    sample = bus.poll()
                except OSError as error:
                    if error.errno not in transient:
                        raise
                    bus.close()
                    bus = None
                    next_open = now + FEEDBACK_TIMEOUT

            if sample is not None:
                with viewer.lock():
                    mirror.apply(sample)
                latest, last_received = sample, now

            if now - last_received <= FEEDBACK_TIMEOUT:
                status = f"LIVE | {channel}"
                out_of_range = mirror.exceeded_limits(latest)
                if out_of_range:
                    status += f" | outside model range: {out_of_range}"
            elif latest is None:
                status = f"WAITING | {channel} joint feedback"
            else:
                status = f"STALE | {channel} | holding last pose"

            if status != last_status:
                print(status, flush=True)
            if sample is not None or status != last_status:
                readback = ""
                if latest is not None:
                    readback = "\n".join(
                        f"J{index}  {math.degrees(angle):+7.2f} deg"
                        for index, angle in enumerate(latest.angles, start=1)
                    )
                    if latest.opening is not None:
                        readback += f"\nGrip  {latest.opening * 1000:.1f} mm"
                viewer.set_texts((None, None, status + "\n" + readback, None))
            last_status = status
            viewer.sync(state_only=True)
            time.sleep(max(0, 1 / 60 - (time.monotonic() - now)))
    finally:
        if bus is not None:
            bus.close()

"""Pick up the three cubes and drop them into the basket."""

import math
import time
from contextlib import nullcontext

import mujoco
import numpy as np

from nero_control import ARM_JOINTS, FINGER_JOINTS, JOINT_NAMES


GRASP_OFFSET = np.array([0.0, 0.0, 0.116])
OPENING = 0.10
GRIP_WIDTH = 0.0675
TRANSFER_HEIGHT = 0.23
FRAME_PERIOD = 0.02
DROP_OFFSETS = {
    "green": (-0.078, -0.046),
    "yellow": (0.065, -0.049),
    "red": (0.0, 0.048),
}


def closing_coordinates(opening):
    half = opening / 2
    return {"gripper": opening, FINGER_JOINTS[0]: half, FINGER_JOINTS[1]: -half}


class GraspTask:
    def __init__(self, arm, viewer=None):
        self.model, self.data = arm.model, arm.data
        self.viewer = viewer
        self.preview = mujoco.MjData(self.model)
        self.wrist = self.model.body("gripper_base").id
        self.anchor = self.model.body("grasp_anchor").mocapid[0]
        self.basket = self.model.body("basket").pos.copy()
        joint_ids = [self.model.joint(name).id for name in JOINT_NAMES]
        self.qpos = self.model.jnt_qposadr[joint_ids]
        self.qvel = self.model.jnt_dofadr[joint_ids]
        self.arm_range = self.model.jnt_range[joint_ids[:len(ARM_JOINTS)]]
        self.finger_geoms = [
            self.model.geom(name).id
            for name in ("gripper_link1_collision", "gripper_link2_collision")
        ]
        self.jac_pos = np.zeros((3, self.model.nv))
        self.jac_rot = np.zeros_like(self.jac_pos)
        self.rotation_error = np.zeros(3)
        self.physics_steps = round(FRAME_PERIOD / self.model.opt.timestep)

    def wrist_pose(self, data):
        rotation = data.xmat[self.wrist].reshape(3, 3)
        center = data.xpos[self.wrist] + rotation @ GRASP_OFFSET
        return center, rotation

    def inverse_kinematics(self, target, quaternion, seed):
        arm_qpos = self.qpos[:len(ARM_JOINTS)]
        arm_qvel = self.qvel[:len(ARM_JOINTS)]
        joints = seed.copy()
        lo, hi = self.arm_range.T
        for _ in range(180):
            self.preview.qpos[arm_qpos] = joints
            mujoco.mj_kinematics(self.model, self.preview)
            mujoco.mj_comPos(self.model, self.preview)
            center, rotation = self.wrist_pose(self.preview)
            error = target - center
            mujoco.mju_subQuat(self.rotation_error, quaternion, self.preview.xquat[self.wrist])
            if np.linalg.norm(error) < 0.0005 and np.linalg.norm(self.rotation_error) < 0.006:
                return joints

            mujoco.mj_jac(self.model, self.preview, self.jac_pos, self.jac_rot, center, self.wrist)
            weight = 0.15
            jacobian = np.vstack((self.jac_pos[:, arm_qvel], weight * self.jac_rot[:, arm_qvel]))
            residual = np.concatenate((error, weight * (rotation @ self.rotation_error)))
            normal = jacobian @ jacobian.T + 0.000064 * np.eye(6)
            step = jacobian.T @ np.linalg.solve(normal, residual)
            joints = np.clip(joints + np.clip(step, -0.18, 0.18), lo, hi)
        return None

    def plan(self, cube_position, release, current_joints):
        approach = cube_position.copy()
        approach[2] = TRANSFER_HEIGHT
        candidates = []
        for heading in (0.0, math.pi, math.pi / 2, -math.pi / 2):
            quaternion = np.array([0, math.cos(heading / 2), math.sin(heading / 2), 0])
            for seed in (current_joints, np.zeros_like(current_joints)):
                start = self.inverse_kinematics(approach, quaternion, seed)
                if start is None:
                    continue
                descend = [start]
                carry = [start]
                for path, end in ((descend, cube_position), (carry, release)):
                    for waypoint in np.linspace(approach, end, 12)[1:]:
                        solution = self.inverse_kinematics(waypoint, quaternion, path[-1])
                        if solution is None:
                            break
                        path.append(solution)
                if len(descend) == len(carry) == 12:
                    distance = np.linalg.norm(start - current_joints)
                    candidates.append((distance, np.array(descend), np.array(carry)))

        if not candidates:
            raise RuntimeError(f"No reachable top-down grasp and transfer for {cube_position.round(3)}")
        _, descend, carry = min(candidates, key=lambda candidate: candidate[0])
        return descend, carry

    def frame(self, arm_angles, opening):
        if self.viewer is not None and not self.viewer.is_running():
            raise InterruptedError("Grasp window closed")
        started = time.monotonic()
        gripper = closing_coordinates(opening)
        commanded = np.concatenate(
            (arm_angles, [gripper[name] for name in JOINT_NAMES[len(ARM_JOINTS):]])
        )
        with self.viewer.lock() if self.viewer is not None else nullcontext():
            self.data.qpos[self.qpos] = commanded
            mujoco.mj_kinematics(self.model, self.data)
            self.data.mocap_pos[self.anchor], _ = self.wrist_pose(self.data)
            self.data.mocap_quat[self.anchor] = self.data.xquat[self.wrist]
            for _ in range(self.physics_steps):
                self.data.qpos[self.qpos] = commanded
                self.data.qvel[self.qvel] = 0
                mujoco.mj_step(self.model, self.data)
            self.data.qpos[self.qpos] = commanded
            self.data.qvel[self.qvel] = 0
            mujoco.mj_forward(self.model, self.data)
        if self.viewer is not None:
            self.viewer.sync(state_only=True)
            time.sleep(max(0.0, FRAME_PERIOD - (time.monotonic() - started)))

    def travel(self, path, opening, duration):
        frames = math.ceil(duration / FRAME_PERIOD)
        for index in range(1, frames + 1):
            fraction = (1 - math.cos(math.pi * index / frames)) / 2
            location = fraction * (len(path) - 1)
            segment = min(int(location), len(path) - 2)
            blend = location - segment
            joints = path[segment] * (1 - blend) + path[segment + 1] * blend
            self.frame(joints, opening)

    def change_opening(self, joints, start, end, duration):
        frames = math.ceil(duration / FRAME_PERIOD)
        for opening in np.linspace(start, end, frames + 1)[1:]:
            self.frame(joints, opening)

    def attach(self, color):
        name = f"block_{color}"
        cube = self.data.body(name)
        geom = self.model.geom(name).id
        center, rotation = self.wrist_pose(self.data)
        distances = [
            mujoco.mj_geomDistance(self.model, self.data, finger, geom, 0.10, None)
            for finger in self.finger_geoms
        ]
        if np.linalg.norm(cube.xpos - center) > 0.006 or not all(-0.005 <= d <= 0.003 for d in distances):
            raise RuntimeError(f"{color} cube did not fit between both fingers: {distances}")

        weld = self.model.equality(f"hold_{color}").id
        inverse = np.zeros(4)
        relative = np.zeros(4)
        mujoco.mju_negQuat(inverse, self.data.xquat[self.wrist])
        mujoco.mju_mulQuat(relative, inverse, cube.xquat)
        with self.viewer.lock() if self.viewer is not None else nullcontext():
            self.model.eq_data[weld, 3:6] = rotation.T @ (cube.xpos - center)
            self.model.eq_data[weld, 6:10] = relative
            self.data.eq_active[weld] = True
        print(f"{color}: grasped, finger distances {np.round(distances, 4)} m", flush=True)
        return weld

    def verify_in_basket(self, color):
        name = f"block_{color}"
        geom = self.model.geom(name)
        pose = self.data.geom(name)
        half_extent = np.abs(pose.xmat.reshape(3, 3)) @ geom.size
        local = pose.xpos - self.basket
        floor = self.model.geom("basket_floor")
        floor_top = floor.pos[2] + floor.size[2]
        x_wall = self.model.geom("basket_right")
        y_wall = self.model.geom("basket_back")
        interior = np.array([x_wall.pos[0] - x_wall.size[0], y_wall.pos[1] - y_wall.size[1]])
        cube_bottom = local[2] - half_extent[2]
        if (np.any(np.abs(local[:2]) + half_extent[:2] > interior + 0.003)
                or abs(cube_bottom - floor_top) > 0.004
                or np.linalg.norm(self.data.body(name).cvel) > 0.03):
            raise RuntimeError(f"{color} cube did not settle in the basket: {pose.xpos.round(3)}")
        return pose.xpos.copy()

    def run(self):
        joints = self.data.qpos[self.qpos[:len(ARM_JOINTS)]].copy()
        self.change_opening(joints, OPENING, OPENING, 0.25)
        for color, offset in DROP_OFFSETS.items():
            block = self.data.body(f"block_{color}")
            cube = block.xpos.copy()
            release = self.basket + np.array([*offset, TRANSFER_HEIGHT])
            descend, carry = self.plan(cube, release, joints)
            self.travel(np.array([joints, descend[0]]), OPENING, 1.05)
            self.travel(descend, OPENING, 0.85)
            self.change_opening(descend[-1], OPENING, GRIP_WIDTH, 0.45)
            weld = self.attach(color)
            self.travel(descend[::-1], GRIP_WIDTH, 0.95)
            lift = block.xpos[2] - cube[2]
            if lift < 0.14:
                raise RuntimeError(f"{color} cube slipped during lift")
            self.travel(carry, GRIP_WIDTH, 1.3)
            if np.linalg.norm(block.xpos - release) > 0.02:
                raise RuntimeError(f"{color} cube did not reach its release point")
            joints = carry[-1]
            with self.viewer.lock() if self.viewer is not None else nullcontext():
                self.data.eq_active[weld] = False
            self.change_opening(joints, GRIP_WIDTH, OPENING, 0.35)
            self.change_opening(joints, OPENING, OPENING, 0.65)
            settled = self.verify_in_basket(color)
            print(f"{color}: lifted {lift:.3f} m, settled in basket at {settled.round(3)} m", flush=True)
        for color in DROP_OFFSETS:
            self.verify_in_basket(color)
        print("PASS: 3/3 cubes placed in the basket", flush=True)

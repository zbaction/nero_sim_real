"""Read and set the NERO simulation state in radians and metres."""

import math
from collections.abc import Mapping
from pathlib import Path

import mujoco


ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 8))
FINGER_JOINTS = ("gripper_joint1", "gripper_joint2")
JOINT_NAMES = (*ARM_JOINTS, "gripper", *FINGER_JOINTS)


class NeroArm:
    def __init__(self, scene_path: str | Path | None = None):
        scene = Path(scene_path) if scene_path is not None else Path(__file__).with_name("scene.xml")
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self._joint_ids = {name: self.model.joint(name).id for name in JOINT_NAMES}
        self.reset()

    def get_positions(self) -> dict[str, float]:
        """Return all joint coordinates, including the auxiliary gripper joint."""
        return {
            name: float(self.data.qpos[self.model.jnt_qposadr[joint_id]])
            for name, joint_id in self._joint_ids.items()
        }

    def get_arm_angles(self, *, degrees: bool = False) -> dict[str, float]:
        positions = self.get_positions()
        return {
            name: math.degrees(positions[name]) if degrees else positions[name]
            for name in ARM_JOINTS
        }

    def get_velocities(self) -> dict[str, float]:
        """Return joint velocities in radians per second or metres per second."""
        return {
            name: float(self.data.qvel[self.model.jnt_dofadr[joint_id]])
            for name, joint_id in self._joint_ids.items()
        }

    def get_limits(self) -> dict[str, tuple[float, float]]:
        return {
            name: (float(self.model.jnt_range[joint_id, 0]), float(self.model.jnt_range[joint_id, 1]))
            for name, joint_id in self._joint_ids.items()
        }

    def set_positions(
        self, positions: Mapping[str, float], *, velocities: Mapping[str, float] | None = None
    ) -> None:
        """Apply a partial joint state. Updated joints default to zero velocity."""
        rates = {} if velocities is None else velocities
        if rates.keys() - positions.keys():
            raise ValueError("Each velocity requires a position for the same joint")
        limits = self.get_limits()
        targets = {}
        for name, value in positions.items():
            if name not in self._joint_ids:
                raise ValueError(f"Unknown NERO joint: {name}")
            lower, upper = limits[name]
            position = float(value)
            if not math.isfinite(position) or not lower <= position <= upper:
                raise ValueError(f"{name}: {position:g} is outside [{lower:g}, {upper:g}]")
            velocity = float(rates.get(name, 0))
            if not math.isfinite(velocity):
                raise ValueError(f"{name}: velocity must be finite")
            targets[self._joint_ids[name]] = (position, velocity)

        for joint_id, (position, velocity) in targets.items():
            self.data.qpos[self.model.jnt_qposadr[joint_id]] = position
            self.data.qvel[self.model.jnt_dofadr[joint_id]] = velocity
        mujoco.mj_forward(self.model, self.data)

    def set_gripper_opening(self, opening_m: float) -> None:
        """Set total finger travel symmetrically, from 0 to 0.10 metres."""
        half = float(opening_m) / 2
        self.set_positions({"gripper": 2 * half, FINGER_JOINTS[0]: half, FINGER_JOINTS[1]: -half})

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)

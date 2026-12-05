"""Open the NERO pose viewer with an optional console or joint-motion demo."""

import argparse
import code
import math
import threading
import time
from pathlib import Path

import mujoco.viewer

from grasp_nero import GraspTask
from nero_control import JOINT_NAMES, NeroArm
from nero_feedback import follow_hardware


DISPLAY_POSE = {
    "joint1": 0.6, "joint2": 0.9, "joint3": -0.6, "joint4": 1.1,
    "joint5": 0.5, "joint6": 0.4, "joint7": 0.4,
    "gripper": 0.07, "gripper_joint1": 0.035, "gripper_joint2": -0.035,
}


def follow_joint_samples(arm, viewer, label, target, duration) -> bool:
    start = arm.get_positions()
    travel = {name: value - start[name] for name, value in target.items()}
    started = time.monotonic()
    logged_midpoint = False
    print(label, flush=True)

    while viewer.is_running():
        progress = min((time.monotonic() - started) / duration, 1)
        blend = (1 - math.cos(math.pi * progress)) / 2
        blend_rate = math.pi * math.sin(math.pi * progress) / (2 * duration)
        positions = {
            name: start[name] + distance * blend for name, distance in travel.items()
        }
        velocities = {name: distance * blend_rate for name, distance in travel.items()}
        if progress == 1:
            positions = target
            velocities = dict.fromkeys(target, 0.0)
        with viewer.lock():
            arm.set_positions(positions, velocities=velocities)
            readback = arm.get_positions()
            speed = arm.get_velocities()
        viewer.sync(state_only=True)
        for name in target:
            if readback[name] != positions[name] or speed[name] != velocities[name]:
                raise RuntimeError(f"{name}: joint state readback did not match the Python sample")

        if progress >= 0.5 and not logged_midpoint:
            logged_midpoint = True
            print("  qvel sample:", {name: round(speed[name], 4) for name in target}, flush=True)
        if progress == 1:
            print("  qpos target:", {name: readback[name] for name in target}, flush=True)
            return True
        time.sleep(1 / 60)
    return False


def run_joint_demo(arm, viewer) -> None:
    model = arm.model
    print(f"nq={model.nq} nv={model.nv} nu={model.nu} ctrl={arm.data.ctrl.tolist()}", flush=True)
    print("Joint addresses and ranges (hinge: rad, slide: m)", flush=True)
    for name, limits in arm.get_limits().items():
        joint_id = model.joint(name).id
        print(f"  {name:<15} qpos[{model.jnt_qposadr[joint_id]}] "
              f"qvel[{model.jnt_dofadr[joint_id]}] {limits}", flush=True)

    start = arm.get_positions()
    limit = arm.get_limits()["joint1"][1]
    shift = 0.55 if start["joint1"] + 0.55 <= limit else -0.55
    coordinated = {
        "joint1": 0.20, "joint2": 0.65, "joint3": -0.25, "joint4": 0.80,
        "joint5": 0.70, "joint6": 0.12, "joint7": 0.70,
        "gripper": 0.025, "gripper_joint1": 0.0125, "gripper_joint2": -0.0125,
    }
    stages = (
        ("J1 only", {"joint1": start["joint1"] + shift}, 2.5),
        ("J1 returns", {"joint1": start["joint1"]}, 2.5),
        ("Seven arm joints and both fingers", coordinated, 3.5),
    )
    for label, target, duration in stages:
        if not follow_joint_samples(arm, viewer, label, target, duration):
            return
    print("PASS: sample readback matched qpos and qvel. Holding the final pose.", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", help="Path to the NERO MuJoCo scene")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--interactive", action="store_true", help="Open a Python console")
    mode.add_argument("--demo", action="store_true", help="Demonstrate joint-state following")
    mode.add_argument("--grasp", action="store_true", help="Pick all three cubes into the basket")
    mode.add_argument("--follow", action="store_true", help="Mirror live NERO CAN feedback")
    mode.add_argument("--drive", action="store_true", help="Drive NERO from deliberate MuJoCo joint changes")
    mode.add_argument("--panel", action="store_true", help="Open a desktop panel for real NERO joint control")
    mode.add_argument("--panel-demo", action="store_true", help="Open the joint panel with simulated feedback")
    parser.add_argument("--can", default="can0", help="Linux SocketCAN interface for --follow, --drive or --panel")
    parser.add_argument("--zero", action="store_true", help="Use the model's zero pose")
    parser.add_argument("--set", nargs=2, action="append", default=[], metavar=("JOINT", "VALUE"),
                        help="Set a joint in radians or metres. Can be repeated.")
    args = parser.parse_args()
    if (args.drive or args.panel) and args.set:
        parser.error("Real control starts at the measured robot pose")

    scene = args.scene
    if args.grasp and scene is None:
        scene = Path(__file__).with_name("grasp_scene.xml")
    arm = NeroArm(scene)
    zero_pose = args.zero or args.follow or args.drive or args.panel
    pose = {} if zero_pose else DISPLAY_POSE.copy()
    pose.update(dict(args.set))
    try:
        arm.set_positions(pose)
    except (ValueError, TypeError) as error:
        parser.error(str(error))

    existing_threads = set(threading.enumerate())
    viewer = mujoco.viewer.launch_passive(
        arm.model, arm.data, show_left_ui=False, show_right_ui=False
    )
    viewer_threads = set(threading.enumerate()) - existing_threads
    try:
        with viewer.lock():
            if args.grasp:
                viewer.cam.lookat[:] = (-0.025, -0.145, 0.23)
                viewer.cam.distance = 1.36
                viewer.cam.elevation = -26
            else:
                viewer.cam.lookat[:] = (0, 0, 0.42) if zero_pose else (-0.15, -0.03, 0.29)
                viewer.cam.distance = 1.65 if zero_pose else 1.32
                viewer.cam.elevation = -12
            viewer.cam.azimuth = 125
        viewer.sync()
        print(f"NERO viewer ready. Joints: {', '.join(JOINT_NAMES)}", flush=True)

        if args.interactive:
            def set_positions(positions, *, velocities=None):
                with viewer.lock():
                    arm.set_positions(positions, velocities=velocities)
                viewer.sync()

            def set_gripper_opening(opening_m):
                with viewer.lock():
                    arm.set_gripper_opening(opening_m)
                viewer.sync()

            def reset():
                with viewer.lock():
                    arm.reset()
                viewer.sync()

            code.interact(
                banner="Use arm.get_arm_angles(degrees=True), arm.get_positions(), "
                       "set_positions({...}), set_gripper_opening(m), or reset().",
                local={"arm": arm, "viewer": viewer, "set_positions": set_positions,
                       "set_gripper_opening": set_gripper_opening, "reset": reset},
            )
        elif args.follow:
            follow_hardware(arm, viewer, args.can)
        elif args.drive:
            from nero_drive import drive_console

            drive_console(arm, viewer, args.can)
        elif args.panel or args.panel_demo:
            from nero_panel import run_panel

            run_panel(arm, viewer, args.can, preview=args.panel_demo)
        else:
            if args.demo:
                run_joint_demo(arm, viewer)
            if args.grasp:
                GraspTask(arm, viewer).run()
            while viewer.is_running():
                viewer.sync(state_only=True)
                time.sleep(1 / 60)
    except InterruptedError:
        if viewer.is_running():
            raise
    finally:
        viewer.close()
        # Let the native render thread release the GL context before Python exits.
        for thread in viewer_threads:
            thread.join()


if __name__ == "__main__":
    main()

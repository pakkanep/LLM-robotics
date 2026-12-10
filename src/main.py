import argparse
import time

import pybullet as p

from controller import SKILLS, prepare_plan, start_command
from environment import TIME_STEP, setup_scene
from robot import initialize_arm


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a window.")
    parser.add_argument("--steps", type=int, help="Stop after this many physics steps.")
    parser.add_argument(
        "--instruction", action="append", default=[],
        help="Add one cube move to the OpenAI plan. Repeat to run moves in order.",
    )
    args = parser.parse_args()
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")
    if any(not instruction.strip() for instruction in args.instruction):
        parser.error("--instruction must contain text")

    client_id = p.connect(p.DIRECT if args.headless else p.GUI)
    if client_id < 0:
        raise RuntimeError("Could not connect to PyBullet.")

    try:
        robot_id, cube_ids = setup_scene(client_id)

        initialize_arm(robot_id, client_id)

        action = None
        ready_step = 0
        if args.instruction:
            from planner import plan_instructions

            print(f"Requesting one plan for {len(args.instruction)} instruction(s).", flush=True)
            try:
                plan = plan_instructions(
                    args.instruction,
                    {name: details for name, (details, _) in SKILLS.items()},
                    list(cube_ids),
                )
                action = prepare_plan(plan, len(args.instruction), robot_id, client_id, cube_ids)
            except ValueError as exc:
                parser.error(str(exc))
            ready_step = round(1 / TIME_STEP)

        buttons = {}
        button_values = {}
        if not args.headless:
            p.resetDebugVisualizerCamera(
                cameraDistance=1.5,
                cameraYaw=45,
                cameraPitch=-30,
                cameraTargetPosition=(0.25, 0, 0.35),
                physicsClientId=client_id,
            )

            for name in cube_ids:
                controls = (
                    (f"Move {name} cube around base", {"action": "shift_cube_arc", "cube": name}),
                    (
                        f"Orbit {name} cube 90 deg CCW",
                        {"action": "orbit_cube", "cube": name, "degrees": 90},
                    ),
                )
                for label, command in controls:
                    button = p.addUserDebugParameter(
                        label, 1, 0, 0, physicsClientId=client_id
                    )
                    buttons[button] = command
                    button_values[button] = p.readUserDebugParameter(
                        button, physicsClientId=client_id
                    )

        print("Simulation running. Press Ctrl+C to stop.", flush=True)
        steps = 0
        while p.isConnected(client_id) and (args.steps is None or steps < args.steps):
            for button, command in buttons.items():
                value = p.readUserDebugParameter(button, physicsClientId=client_id)
                if value != button_values[button] and action is None:
                    action = start_command(command, robot_id, client_id, cube_ids)
                button_values[button] = value

            if action is not None and steps >= ready_step and next(action, None) is None:
                action = None
            p.stepSimulation(physicsClientId=client_id)
            steps += 1
            if not args.headless or args.steps is None:
                time.sleep(TIME_STEP)
        if args.steps is not None and steps >= args.steps and action is not None:
            print("Simulation step limit reached while a move or plan was active.", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if p.isConnected(client_id):
            p.disconnect(client_id)


if __name__ == "__main__":
    main()

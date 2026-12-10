import argparse
import time

import pybullet as p

from environment import TIME_STEP, setup_scene
from robot import initialize_arm
from skills import shift_cube_right, shift_cube_arc


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a window.")
    parser.add_argument("--steps", type=int, help="Stop after this many physics steps.")
    args = parser.parse_args()
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")

    client_id = p.connect(p.DIRECT if args.headless else p.GUI)
    if client_id < 0:
        raise RuntimeError("Could not connect to PyBullet.")

    try:
        robot_id, cube_ids = setup_scene(client_id)

        initialize_arm(robot_id, client_id)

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
                button = p.addUserDebugParameter(
                    f"Move {name} cube right", 1, 0, 0, physicsClientId=client_id
                )
                buttons[name] = button
                button_values[name] = p.readUserDebugParameter(
                    button, physicsClientId=client_id
                )

        print("Simulation running. Press Ctrl+C to stop.", flush=True)
        action = None
        steps = 0
        while p.isConnected(client_id) and (args.steps is None or steps < args.steps):
            for name, button in buttons.items():
                value = p.readUserDebugParameter(button, physicsClientId=client_id)
                if value != button_values[name] and action is None:
                    action = shift_cube_arc(robot_id, client_id, cube_ids, name)
                button_values[name] = value

            if action is not None and next(action, None) is None:
                action = None
            p.stepSimulation(physicsClientId=client_id)
            steps += 1
            if not args.headless or args.steps is None:
                time.sleep(TIME_STEP)
    except KeyboardInterrupt:
        pass
    finally:
        if p.isConnected(client_id):
            p.disconnect(client_id)


if __name__ == "__main__":
    main()

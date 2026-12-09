import argparse
import time

import pybullet as p

from environment import TIME_STEP, setup_scene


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
        setup_scene(client_id)
        if not args.headless:
            p.resetDebugVisualizerCamera(
                cameraDistance=1.5,
                cameraYaw=45,
                cameraPitch=-30,
                cameraTargetPosition=(0.25, 0, 0.35),
                physicsClientId=client_id,
            )

        print("Simulation running. Press Ctrl+C to stop.", flush=True)
        steps = 0
        while p.isConnected(client_id) and (args.steps is None or steps < args.steps):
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

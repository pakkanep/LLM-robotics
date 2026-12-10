# LLM-Controlled Robotic Arm in PyBullet

This project asks how the abstraction level of robotic actions affects the
reliability and computational efficiency of LLM-based robot control. Phase 1
establishes the simulation that later experiments will share.

## Setup

From the repository root, using Python 3.10 (the version used for this phase):

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## Run the simulation

```bash
python src/main.py
```

The PyBullet window shows a fixed-base Franka Panda and three colored cubes.
Click **Move red cube right**, **Move green cube right**, or **Move blue cube
right** in the debug panel. The arm grasps the selected cube, lifts it, and
places it 10 cm farther along world +Y, which takes it toward the right side
of the initial camera view. Each move takes about eight simulated seconds.
Wait for the placement result in the terminal before starting another move.
Press Ctrl+C in the terminal to stop.

For a quick check without a display:

```bash
python src/main.py --headless --steps 240
```

This advances one simulated second and exits. A bounded headless run advances
as fast as the machine allows.

## How the scene works

- `src/environment.py` configures physics and loads the plane, Panda and cubes
  from PyBullet's bundled assets. `src/main.py` owns the connection, camera,
  stepping loop and cleanup.
- The world frame uses metres with +Z pointing up. The Panda base is at the
  origin and the cubes start 10 cm above the plane so gravity visibly pulls
  them down before the arm picks them up.
- Each physics step advances simulated time by 1/240 second. PyBullet applies
  gravity along −Z and resolves contact between the cube and plane. The GUI
  loop pauses between steps to approximate real-time playback.
- A joint position describes an angle for a rotating arm joint or a displacement
  for a sliding gripper joint. `src/robot.py` uses inverse kinematics to
  compute arm joint targets for a desired hand pose. `src/skills.py` sequences
  those poses and finger commands to pick up and place a cube.

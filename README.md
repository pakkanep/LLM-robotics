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

The PyBullet window shows a fixed-base Franka Panda and a small cube dropping
onto a ground plane. The simulation runs continuously. Press Ctrl+C in the
terminal to stop it.

For a quick check without a display:

```bash
python src/main.py --headless --steps 240
```

This advances one simulated second and exits. A bounded headless run advances
as fast as the machine allows.

## How the scene works

- `src/environment.py` configures physics and loads the plane, Panda and cube
  from PyBullet's bundled assets. `src/main.py` owns the connection, camera,
  stepping loop and cleanup.
- The world frame uses metres with +Z pointing up. The Panda base is at the
  origin and the cube starts at `(0.45, 0.10, 0.10)`, about 46 cm horizontally
  from the base. Its initial height lets gravity visibly pull it onto the plane.
- Each physics step advances simulated time by 1/240 second. PyBullet applies
  gravity along −Z and resolves contact between the cube and plane. The GUI
  loop pauses between steps to approximate real-time playback.
- A joint position describes an angle for a rotating arm joint or a displacement
  for a sliding gripper joint. Inverse kinematics will later compute arm joint
  positions for a desired hand pose. This phase loads the model and steps the
  scene.

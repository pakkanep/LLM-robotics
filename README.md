# LLM-Controlled Robotic Arm in PyBullet

This project asks how the abstraction level of robotic actions affects the
reliability and computational efficiency of LLM-based robot control.

## Control with natural-language instructions

"Move the green cube to the right" or "Move the green cube 90 degrees clockwise around the arm"


![Franka Panda and three colored cubes in PyBullet](docs/images/pybullet-scene.png)

## LLM Control

The LLM translates natural-language instructions into structured robot
commands. The Python controller will validate those commands and execute them
in PyBullet using the existing arm controller and manipulation skills.

### Where the model runs

- **Remote model** The planner uses the OpenAI Responses API. PyBullet and
  the robot controller run locally.
- **Local model** A future Ollama planner could return the same command format.


## How this works

The user provides an instruction such as “Move the green cube to the right.” The OpenAI planner translates it into a structured command:

```json
{"action": "shift_cube_right", "cube": "green"}
```

The controller checks that the action is supported and the cube exists, then dispatches the command to a scripted skill. The skill uses inverse kinematics and gripper control to grasp, lift, carry, and release the cube. PyBullet simulates the grasp through finger contact and reports the placement error after the move. Ambiguous or unsupported instructions can produce `no_action`.

| Module | Responsibility |
| --- | --- |
| `src/environment.py` | Set up the physics scene, Panda, and colored cubes |
| `src/robot.py` | Control arm joints and fingers and solve inverse kinematics |
| `src/skills.py` | Execute scripted pick-and-place sequences |
| `src/controller.py` | Validate commands and dispatch skills from GUI or LLM input |
| `src/planner.py` | Request structured commands from OpenAI |
| `src/main.py` | Run the simulation loop and handle GUI and command-line input |


## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## Run the simulation with GUI controls (requires no API key)

```bash
python src/main.py
```

Click **Orbit red cube 90 deg CCW**, **Orbit green cube 90 deg CCW**, or
**Orbit blue cube 90 deg CCW** to carry that cube a quarter turn
counterclockwise around the Panda's base, viewed from above.

## Send an instruction through OpenAI

Create an API key in your OpenAI API project and set it in the current shell.


## Run with a natural-language instruction

```bash
python src/main.py --instruction "Move the green cube to the right"
```
To move a cube through a specified angle around the base:

```bash
python src/main.py --instruction "Move the green cube 90 degrees clockwise around the arm"
```

- The planner uses `orbit_cube` with a signed angle in degrees. 

- Positive means counterclockwise viewed from above.

- Negative means clockwise.

- A 360-degree command requests one lap through 24 waypoints while carrying the cube. The
current inverse kinematics controller may miss waypoints on large arcs and
stop partway through. The terminal reports the last confirmed angle.

### Run a sequence of moves

Pass one `--instruction` per move, in execution order:

```bash
python src/main.py \
  --instruction "Move the red cube 90 degrees counterclockwise around the arm" \
  --instruction "Move the green cube 90 degrees counterclockwise around the arm" \
  --instruction "Move the blue cube 90 degrees counterclockwise around the arm"
```

The planner sends the full list in one OpenAI request. The controller checks
every command before any move starts, then runs the moves in the same scene.
Each skill reads the current cube position when it starts. A failed grasp,
missed waypoint, or placement more than 2 cm from the target stops the
sequence. The terminal identifies the failed command and the number skipped.

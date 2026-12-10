

# LLM-Controlled Robotic Arm in PyBullet

This project asks how the abstraction level of robotic actions affects the
reliability and computational efficiency of LLM-based robot control.


![Franka Panda and three colored cubes in PyBullet](docs/images/pybullet-scene.png)

## Plan for LLM Integration

The LLM will translate natural-language instructions into structured robot
commands. The Python controller will validate those commands and execute them
in PyBullet using the existing arm controller and manipulation skills.

### Where the model runs

- **Local model:** Run a pretrained model on the same machine using Ollama.
  The Python planner sends HTTP requests to the local Ollama server.
- **Remote model:** Send HTTPS requests to a hosted model API. PyBullet and
  the robot controller still run locally.


<!-- ### Implementation steps

1. **Verify the scripted baseline.** Run the same cube moves directly in Python
   and record which ones succeed and how close each cube lands to its target.
2. **Add high-level planning.** Give the model the available skills and cube
   names. For “Move the green cube to the right,” expect a response such as
   `{"action": "shift_cube_right", "cube": "green"}`. Print the response first,
   then connect valid commands to the same skill the GUI button uses.
3. **Add low-level planning.** Give the model the cube positions and grasp-point
   pose. Have it choose Cartesian hand targets and gripper commands. Reuse the
   existing inverse kinematics and motor control.
4. **Report execution results.** Return observations such as the final cube
   position, placement error, or a failed grasp. These observations can inform
   the model’s next action in a closed-loop trial. -->

### Evaluation

Compare high-level and low-level control with the same model, task instructions,
and initial scenes. Record task success, invalid commands, model response time,
total task time, and token usage. Track whether the model chose the intended
action separately from whether the arm completed it successfully.


## Setup

From the repository root, using Python 3.10:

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
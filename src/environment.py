import pybullet as p
import pybullet_data

TIME_STEP = 1 / 240


def setup_scene(client_id: int) -> None:
    p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client_id)
    p.setGravity(0, 0, -9.81, physicsClientId=client_id)
    p.setTimeStep(TIME_STEP, physicsClientId=client_id)
    p.loadURDF("plane.urdf", useFixedBase=True, physicsClientId=client_id)
    p.loadURDF(
        "franka_panda/panda.urdf", useFixedBase=True, physicsClientId=client_id
    )
    p.loadURDF(
        "cube_small.urdf", basePosition=(0.45, 0.10, 0.10), physicsClientId=client_id
    )

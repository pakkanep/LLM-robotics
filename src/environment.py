import pybullet as p
import pybullet_data

TIME_STEP = 1 / 240


def setup_scene(client_id: int) -> tuple[int, dict[str, int]]:
    p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client_id)
    p.setGravity(0, 0, -9.81, physicsClientId=client_id)
    p.setTimeStep(TIME_STEP, physicsClientId=client_id)

    p.loadURDF( "plane.urdf", useFixedBase=True, physicsClientId=client_id )
    cubes = [
        ("red", (0.45, 0.10, 0.10), (1.0, 0.0, 0.0, 1.0)),
        ("green", (0.45, -0.10, 0.10), (0.0, 0.8, 0.0, 1.0)),
        ("blue", (0.60, 0.00, 0.10), (0.0, 0.3, 1.0, 1.0)),
    ]
    cube_ids = {}
    for name, position, color in cubes:
        cube_id = p.loadURDF(
            "cube_small.urdf",
            basePosition=position,
            physicsClientId=client_id,
        )

        p.changeVisualShape(
            cube_id,
            -1,
            rgbaColor=color,
            physicsClientId=client_id,
        )
        cube_ids[name] = cube_id

    robot_id = p.loadURDF( "franka_panda/panda.urdf", useFixedBase=True, physicsClientId=client_id )
    return robot_id, cube_ids

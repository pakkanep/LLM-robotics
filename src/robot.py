import pybullet as p

GRASP_LINK_INDEX = 11
FINGER_JOINTS = (9, 10)


def initialize_arm(robot_id: int, client_id: int) -> None:
    """Start with a bent elbow for the downward-facing IK solution."""
    for joint_index, angle in enumerate((0.0, -0.5, 0.0, -2.4, 0.0, 2.0, 0.785)):
        p.resetJointState(robot_id, joint_index, angle, physicsClientId=client_id)
        set_arm_joint_target(robot_id, client_id, joint_index, angle)

# reads and prints the joints
def print_joints(robot_id: int, client_id: int) -> None:
    for index in range(p.getNumJoints(robot_id, physicsClientId=client_id)):
        info = p.getJointInfo(robot_id, index, physicsClientId=client_id)
        name = info[1].decode("utf-8")
        joint_type = info[2]

        if joint_type == p.JOINT_FIXED:
            print(f"{index}: {name} (fixed)")
            continue

        lower_limit, upper_limit = info[8:10]
        position, *_ = p.getJointState(
            robot_id, index, physicsClientId=client_id
        )
        unit = "rad" if joint_type == p.JOINT_REVOLUTE else "m"
        print(
            f"{index}: {name}, position={position:.3f} {unit}, "
            f"limits=[{lower_limit:.3f}, {upper_limit:.3f}] {unit}"
        )

def set_arm_joint_target(
        robot_id: int, 
        client_id: int, 
        joint_index: int, 
        target_angle: float) -> None:
    
    p.setJointMotorControl2(
        bodyUniqueId=robot_id,
        jointIndex=joint_index,
        controlMode=p.POSITION_CONTROL,
        targetPosition=target_angle,
        maxVelocity=1.5,
        physicsClientId=client_id,
    )


def move_arm(
    robot_id: int,
    client_id: int,
    target_position: tuple[float, float, float],
    orientation: tuple[float, float, float, float] | None = None,
) -> None:
    """Command arm joint targets for a grasp point in world coordinates."""
    orientation_arg = {} if orientation is None else {"targetOrientation": orientation}
    joint_targets = p.calculateInverseKinematics(
        bodyUniqueId=robot_id,
        endEffectorLinkIndex=GRASP_LINK_INDEX,
        targetPosition=target_position,
        maxNumIterations=300,
        residualThreshold=1e-5,
        physicsClientId=client_id,
        **orientation_arg,
    )
    for joint_index, target_angle in enumerate(joint_targets[:7]):
        set_arm_joint_target(robot_id, client_id, joint_index, target_angle)


def set_gripper_opening(robot_id: int, client_id: int, finger_position: float) -> None:
    """Set each Panda finger's travel from fully closed, in metres."""
    if not 0.0 <= finger_position <= 0.04:
        raise ValueError("Finger position must be between 0.0 and 0.04 metres.")

    for joint_index in FINGER_JOINTS:
        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=finger_position,
            force=35,
            physicsClientId=client_id,
        )

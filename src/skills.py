"""Scripted manipulation skills executed one physics step at a time."""

import math
from collections.abc import Iterator

import pybullet as p

from environment import TIME_STEP
from robot import FINGER_JOINTS, move_arm, set_gripper_opening

RIGHT_SHIFT = 0.10
ARC_SHIFT = 0.25
STEPS_PER_STAGE = round(1 / TIME_STEP)


def shift_cube_right(
    robot_id: int,
    client_id: int,
    cube_ids: dict[str, int],
    name: str
) -> Iterator[int]:
    """Grasp a cube and shift it along world +Y using finger contact."""
    cube_id = cube_ids[name]
    (x, y, z), _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    destination = (x, y + RIGHT_SHIFT)
    # Keep repeat moves inside the workspace used by this floor-level demo.
    if math.hypot(*destination) > 0.72:
        print(f"{name.capitalize()} cube is too close to the edge of the demo workspace.")
        return

    for other_id in cube_ids.values():
        if other_id != cube_id:
            position, _ = p.getBasePositionAndOrientation( other_id, physicsClientId=client_id )
            
            if math.dist( position[:2], destination ) < 0.075:
                print(f"The destination for the {name} cube is occupied.")
                return

    orientation = p.getQuaternionFromEuler( (math.pi, 0, math.pi / 4) )
    above_cube = (x, y, z + 0.15)
    above_destination = (*destination, z + 0.15)

    set_gripper_opening(robot_id, client_id, 0.04)
    move_arm(robot_id, client_id, above_cube, orientation)

    yield from range(STEPS_PER_STAGE)

    move_arm(robot_id, client_id, (x, y, z), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.0)
    yield from range(STEPS_PER_STAGE)

    contacts = p.getContactPoints(robot_id, cube_id, physicsClientId=client_id)
    touching_links = {contact[3] for contact in contacts if contact[9] > 0}
    if not touching_links.issuperset(FINGER_JOINTS):
        set_gripper_opening(robot_id, client_id, 0.04)
        move_arm(robot_id, client_id, above_cube, orientation)
        yield from range(STEPS_PER_STAGE)
        print(f"Could not grasp the {name} cube with both fingers.")
        return

    move_arm(robot_id, client_id, above_cube, orientation)
    yield from range(STEPS_PER_STAGE)
    (lift_x, lift_y, lift_z), _ = p.getBasePositionAndOrientation(
        cube_id, physicsClientId=client_id
    )
    if lift_z < z + 0.08:
        set_gripper_opening(robot_id, client_id, 0.04)
        print(f"Could not lift the {name} cube.")
        return

    # Compensate for small differences between the grasp point and cube center.
    place_x = destination[0] - (lift_x - x)
    place_y = destination[1] - (lift_y - y)
    move_arm(robot_id, client_id, (place_x, place_y, above_destination[2]), orientation)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, (place_x, place_y, z + 0.003), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.04)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, above_destination, orientation)
    yield from range(STEPS_PER_STAGE)

    position, _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    error_cm = math.dist(position[:2], destination) * 100
    print(f"{name.capitalize()} cube placement error: {error_cm:.1f} cm.")


def shift_cube_arc(
    robot_id: int,
    client_id: int,
    cube_ids: dict[str, int],
    name: str
) -> Iterator[int]:
    """Grasp a cube and shift it along world+X, world +Y using finger contact."""
    cube_id = cube_ids[name]
    (x, y, z), _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    radius = math.hypot(x, y)
    if radius < 0.05:  # 5 cm from the base center
        print(f"The {name} cube is too close to the base for an arc move.")
        return
    
    angle = math.atan2(y, x)
    next_angle = angle + ARC_SHIFT / radius

    destination = (
        radius * math.cos(next_angle),
        radius * math.sin(next_angle),
    )
    # Keep repeat moves inside the workspace used by this floor-level demo.
    if math.hypot(*destination) > 0.72:
        print(f"{name.capitalize()} cube is too close to the edge of the demo workspace.")
        return

    for other_id in cube_ids.values():
        if other_id != cube_id:
            position, _ = p.getBasePositionAndOrientation( other_id, physicsClientId=client_id )
            
            if math.dist( position[:2], destination ) < 0.075:
                print(f"The destination for the {name} cube is occupied.")
                return

    orientation = p.getQuaternionFromEuler( (math.pi, 0, math.pi / 4) )
    above_cube = (x, y, z + 0.15)
    above_destination = (*destination, z + 0.15)

    set_gripper_opening(robot_id, client_id, 0.04)
    move_arm(robot_id, client_id, above_cube, orientation)
    
    yield from range(STEPS_PER_STAGE)

    move_arm(robot_id, client_id, (x, y, z), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.0)
    yield from range(STEPS_PER_STAGE)

    contacts = p.getContactPoints(robot_id, cube_id, physicsClientId=client_id)
    touching_links = {contact[3] for contact in contacts if contact[9] > 0}
    if not touching_links.issuperset(FINGER_JOINTS):
        set_gripper_opening(robot_id, client_id, 0.04)
        move_arm(robot_id, client_id, above_cube, orientation)
        yield from range(STEPS_PER_STAGE)
        print(f"Could not grasp the {name} cube with both fingers.")
        return

    move_arm(robot_id, client_id, above_cube, orientation)
    yield from range(STEPS_PER_STAGE)
    (lift_x, lift_y, lift_z), _ = p.getBasePositionAndOrientation(
        cube_id, physicsClientId=client_id
    )
    if lift_z < z + 0.08:
        set_gripper_opening(robot_id, client_id, 0.04)
        print(f"Could not lift the {name} cube.")
        return

    # Compensate for small differences between the grasp point and cube center.
    place_x = destination[0] - (lift_x - x)
    place_y = destination[1] - (lift_y - y)
    move_arm(robot_id, client_id, (place_x, place_y, above_destination[2]), orientation)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, (place_x, place_y, z + 0.003), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.04)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, above_destination, orientation)
    yield from range(STEPS_PER_STAGE)

    position, _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    error_cm = math.dist(position[:2], destination) * 100
    print(f"{name.capitalize()} cube placement error: {error_cm:.1f} cm.")
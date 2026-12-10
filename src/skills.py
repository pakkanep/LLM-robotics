"""Scripted manipulation skills executed one physics step at a time."""

import math
from collections.abc import Generator

import pybullet as p

from environment import TIME_STEP
from robot import FINGER_JOINTS, move_arm, set_gripper_opening

RIGHT_SHIFT = 0.10
ARC_SHIFT = 0.25
STEPS_PER_STAGE = round(1 / TIME_STEP)
PLACEMENT_TOLERANCE = 0.02
Skill = Generator[int, None, bool]


def shift_cube_right(
    robot_id: int,
    client_id: int,
    cube_ids: dict[str, int],
    name: str
) -> Skill:
    """Grasp a cube and shift it along world +Y using finger contact."""
    (x, y, z), _ = p.getBasePositionAndOrientation(cube_ids[name], physicsClientId=client_id)
    return (yield from _carry_cube(robot_id, client_id, cube_ids, name, (x, y, z), [(x, y + RIGHT_SHIFT)]))


def shift_cube_arc(
    robot_id: int,
    client_id: int,
    cube_ids: dict[str, int],
    name: str
) -> Skill:
    """Move a cube to the next position on its circle around the base."""
    cube_id = cube_ids[name]
    (x, y, z), _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    radius = math.hypot(x, y)
    if radius < 0.05:
        print(f"The {name} cube is too close to the base for an arc move.")
        return False

    angle = math.atan2(y, x) + ARC_SHIFT / radius
    destination = (radius * math.cos(angle), radius * math.sin(angle))
    return (yield from _carry_cube(robot_id, client_id, cube_ids, name, (x, y, z), [destination]))


def orbit_cube(
    robot_id: int, client_id: int, cube_ids: dict[str, int], name: str, degrees: float
) -> Skill:
    """Carry the cube around the base through waypoints on a horizontal circle."""
    if not 0 < abs(degrees) <= 360:
        raise ValueError("Orbit degrees must be a nonzero number from -360 to 360.")
    start, _ = p.getBasePositionAndOrientation(cube_ids[name], physicsClientId=client_id)
    x, y, _ = start
    radius = math.hypot(x, y)
    if radius < 0.05:
        print(f"The {name} cube is too close to the base for an arc move.")
        return False

    start_angle = math.atan2(y, x)
    segments = max(1, math.ceil(abs(degrees) / 5))
    waypoints = []
    for step in range(1, segments + 1):
        angle = start_angle + math.radians(degrees) * step / segments
        waypoints.append((radius * math.cos(angle), radius * math.sin(angle)))
    return (yield from _carry_cube(robot_id, client_id, cube_ids, name, start, waypoints, degrees))


def _carry_cube(
    robot_id: int,
    client_id: int,
    cube_ids: dict[str, int],
    name: str,
    start: tuple[float, float, float],
    waypoints: list[tuple[float, float]],
    orbit_degrees: float | None = None,
) -> Skill:
    cube_id = cube_ids[name]
    x, y, z = start
    destination = waypoints[-1]
    # Keep moves inside the workspace used by this floor-level demo.
    if math.hypot(*destination) > 0.72:
        print(f"{name.capitalize()} cube is too close to the edge of the demo workspace.")
        return False

    for other_id in cube_ids.values():
        if other_id != cube_id:
            position, _ = p.getBasePositionAndOrientation(other_id, physicsClientId=client_id)
            if math.dist(position[:2], destination) < 0.075:
                print(f"The destination for the {name} cube is occupied.")
                return False

    reference_yaw = math.pi / 4
    orientation = p.getQuaternionFromEuler((math.pi, 0, reference_yaw))
    above_cube = (x, y, z + 0.15)

    set_gripper_opening(robot_id, client_id, 0.04)
    move_arm(robot_id, client_id, above_cube, orientation)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, (x, y, z), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.0)
    yield from range(STEPS_PER_STAGE)

    if not _has_grasp(robot_id, client_id, cube_id):
        # A missed approach can push the cube away from its original pose.
        set_gripper_opening(robot_id, client_id, 0.04)
        move_arm(robot_id, client_id, above_cube, orientation)
        yield from range(STEPS_PER_STAGE)
        (x, y, z), cube_orientation = p.getBasePositionAndOrientation(
            cube_id, physicsClientId=client_id
        )
        cube_yaw = p.getEulerFromQuaternion(cube_orientation)[2]
        # All four side grasps are equivalent. Pick the yaw closest to the wrist's previous target.
        grasp_yaw = reference_yaw + math.remainder(cube_yaw - reference_yaw, math.pi / 2)
        orientation = p.getQuaternionFromEuler((math.pi, 0, grasp_yaw))
        above_cube = (x, y, z + 0.15)
        print(f"Retrying the {name} cube pickup with the fingers aligned to its faces.")
        move_arm(robot_id, client_id, above_cube, orientation)
        yield from range(STEPS_PER_STAGE)
        for clearance in (0.10, 0.05, 0.0):
            move_arm(robot_id, client_id, (x, y, z + clearance), orientation)
            yield from range(STEPS_PER_STAGE // 3)
        set_gripper_opening(robot_id, client_id, 0.0)
        yield from range(STEPS_PER_STAGE)
        if not _has_grasp(robot_id, client_id, cube_id):
            set_gripper_opening(robot_id, client_id, 0.04)
            move_arm(robot_id, client_id, above_cube, orientation)
            yield from range(STEPS_PER_STAGE)
            print(f"Could not grasp the {name} cube with both fingers.")
            return False

    move_arm(robot_id, client_id, above_cube, orientation)
    yield from range(STEPS_PER_STAGE)
    (lift_x, lift_y, lift_z), _ = p.getBasePositionAndOrientation(
        cube_id, physicsClientId=client_id
    )
    if lift_z < z + 0.08:
        set_gripper_opening(robot_id, client_id, 0.04)
        print(f"Could not lift the {name} cube.")
        return False

    # Compensate for small differences between the grasp point and cube center.
    offset = (lift_x - x, lift_y - y)
    last_reached = (x, y)
    reached_all_waypoints = True
    for index, waypoint in enumerate(waypoints, start=1):
        target = (waypoint[0] - offset[0], waypoint[1] - offset[1], z + 0.15)
        move_arm(robot_id, client_id, target, orientation)

        if orbit_degrees is not None and index < len(waypoints):
            yield from range(STEPS_PER_STAGE // 4)
        else:
            yield from range(STEPS_PER_STAGE)
        if orbit_degrees is not None:
            carried, _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
            completed = abs(orbit_degrees) * (index - 1) / len(waypoints)
            if carried[2] < z + 0.08:
                set_gripper_opening(robot_id, client_id, 0.04)
                print(f"Orbit stopped after {completed:g} degrees. The {name} cube slipped.")
                return False
            if math.dist(carried[:2], waypoint) > 0.035:
                print(f"Orbit stopped after {completed:g} degrees. The arm missed a waypoint.")
                reached_all_waypoints = False
                destination = last_reached
                move_arm(
                    robot_id, client_id,
                    (destination[0] - offset[0], destination[1] - offset[1], z + 0.15),
                    orientation,
                )
                yield from range(STEPS_PER_STAGE)
                break
        last_reached = waypoint

    place_x, place_y = destination[0] - offset[0], destination[1] - offset[1]
    move_arm(robot_id, client_id, (place_x, place_y, z + 0.003), orientation)
    yield from range(STEPS_PER_STAGE)
    set_gripper_opening(robot_id, client_id, 0.04)
    yield from range(STEPS_PER_STAGE)
    move_arm(robot_id, client_id, (*destination, z + 0.15), orientation)
    yield from range(STEPS_PER_STAGE)

    position, _ = p.getBasePositionAndOrientation(cube_id, physicsClientId=client_id)
    error_cm = math.dist(position[:2], destination) * 100
    print(f"{name.capitalize()} cube placement error: {error_cm:.1f} cm.")
    return reached_all_waypoints and math.dist(position, (*destination, z)) <= PLACEMENT_TOLERANCE


def _has_grasp(robot_id: int, client_id: int, cube_id: int) -> bool:
    contacts = p.getContactPoints(robot_id, cube_id, physicsClientId=client_id)
    touching_links = {contact[3] for contact in contacts if contact[9] > 0}
    return touching_links.issuperset(FINGER_JOINTS)

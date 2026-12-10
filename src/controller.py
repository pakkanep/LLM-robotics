"""Validate commands and dispatch them to the simulator's existing skills."""

from collections.abc import Iterator

from skills import orbit_cube, shift_cube_arc, shift_cube_right

SKILLS = {
    "shift_cube_right": ("Move the cube 10 cm along world +Y.", shift_cube_right),
    "shift_cube_arc": ("Move the cube one step counterclockwise around the base.", shift_cube_arc),
    "orbit_cube": (
        "Move the cube around the base by the requested degrees. "
        "Use positive degrees for counterclockwise, negative for clockwise, "
        "and 360 for one full counterclockwise lap.",
        orbit_cube,
    ),
}


def start_command(
    command: object, robot_id: int, client_id: int, cube_ids: dict[str, int]
) -> Iterator[int] | None:
    if not isinstance(command, dict) or not {"action", "cube"} <= command.keys() <= {
        "action", "cube", "degrees"
    }:
        raise ValueError("Expected action and cube fields, with degrees for an orbit.")

    action, cube = command["action"], command["cube"]
    degrees = command.get("degrees")
    if action == "no_action" and cube is None and degrees is None:
        return None
    if not isinstance(action, str) or action not in SKILLS:
        raise ValueError("Unsupported robot action.")
    if not isinstance(cube, str) or cube not in cube_ids:
        raise ValueError("Unknown cube.")

    _, skill = SKILLS[action]
    if action == "orbit_cube":
        if type(degrees) not in (int, float) or not 0 < abs(degrees) <= 360:
            raise ValueError("Orbit degrees must be a nonzero number from -360 to 360.")
        return orbit_cube(robot_id, client_id, cube_ids, cube, degrees)
    if degrees is not None:
        raise ValueError("Only orbit_cube accepts degrees.")
    return skill(robot_id, client_id, cube_ids, cube)

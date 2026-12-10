"""Translate an ordered list of instructions into a proposed robot plan."""

import json
import os

from openai import APIError, OpenAI

DEFAULT_MODEL = "gpt-4.1-mini"


def plan_instructions(
    instructions: list[str], actions: dict[str, str], cube_names: list[str]
) -> object:
    if not os.environ.get("OPENAI_API_KEY", "").strip():
        raise ValueError("Set OPENAI_API_KEY before using --instruction.")

    action_details = "\n".join(f"{name}: {detail}" for name, detail in actions.items())
    schema = {
        "type": "object",
        "properties": {
            "action": {"type": "string", "enum": [*actions, "no_action"]},
            "cube": {"enum": [*cube_names, None], "type": ["string", "null"]},
            "degrees": {"type": ["number", "null"]},
        },
        "required": ["action", "cube", "degrees"],
        "additionalProperties": False,
    }
    try:
        with OpenAI(timeout=20, max_retries=0) as client:
            response = client.responses.create(
                model=os.environ.get("OPENAI_MODEL", DEFAULT_MODEL),
                instructions=(
                    "The input is a JSON array with one instruction per item. "
                    "Return exactly one command per item, in the same order. "
                    "For any item that is unsupported, ambiguous, negated, or "
                    "asks for multiple moves, return no_action with null cube "
                    "and degrees for that item. Use orbit_cube for a "
                    "specified angle or a full lap. Unless clockwise is requested, "
                    "use counterclockwise. Use null degrees for other actions.\n"
                    f"Supported actions:\n{action_details}"
                ),
                input=json.dumps(instructions),
                text={
                    "format": {
                        "type": "json_schema",
                        "name": "robot_plan",
                        "strict": True,
                        "schema": {
                            "type": "object",
                            "properties": {"commands": {"type": "array", "items": schema}},
                            "required": ["commands"],
                            "additionalProperties": False,
                        },
                    }
                },
                max_output_tokens=128 + 64 * len(instructions),
                store=False,
            )
    except APIError as exc:
        status = getattr(exc, "status_code", None)
        details = [f"HTTP {status}" if status is not None else type(exc).__name__]
        if exc.code:
            details.append(exc.code)
        elif status == 429 and exc.type:
            details.append(exc.type)
        detail = ", ".join(details)
        raise ValueError(f"OpenAI request failed ({detail}).") from exc

    if response.status != "completed" or not response.output_text:
        raise ValueError("OpenAI returned no complete robot plan.")
    try:
        return json.loads(response.output_text)
    except json.JSONDecodeError as exc:
        raise ValueError("OpenAI returned an invalid JSON plan.") from exc

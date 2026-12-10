"""Translate one natural-language instruction into a proposed robot command."""

import json
import os

from openai import APIError, OpenAI

DEFAULT_MODEL = "gpt-4.1-mini"


def plan_instruction(
    instruction: str, actions: dict[str, str], cube_names: list[str]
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
                    "Translate the user's instruction into exactly one supported "
                    "robot action on one named cube. If the request is unsupported, "
                    "ambiguous, negated, or asks for multiple moves, return "
                    "no_action with null cube and degrees. Use orbit_cube for a "
                    "specified angle or a full lap. Unless clockwise is requested, "
                    "use counterclockwise. Use null degrees for other actions.\n"
                    f"Supported actions:\n{action_details}"
                ),
                input=instruction,
                text={
                    "format": {
                        "type": "json_schema",
                        "name": "robot_command",
                        "strict": True,
                        "schema": schema,
                    }
                },
                max_output_tokens=256,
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
        raise ValueError("OpenAI returned no complete robot command.")
    try:
        return json.loads(response.output_text)
    except json.JSONDecodeError as exc:
        raise ValueError("OpenAI returned an invalid JSON command.") from exc

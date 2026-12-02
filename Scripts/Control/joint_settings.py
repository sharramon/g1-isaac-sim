"""Read the joint configuration shared by robot drives and the policy."""

import json
import re
from pathlib import Path


def load_joint_settings():
    settings_path = (
        Path(__file__).resolve().parent.parent
        / "Joints"
        / "wholebody_policy_settings.json"
    )
    with settings_path.open(encoding="utf-8") as file:
        return json.load(file)


def joint_setting(setting, name, default=None):
    """Resolve a scalar or a joint-name regular expression to one value."""
    if isinstance(setting, dict):
        for pattern, value in setting.items():
            if re.fullmatch(pattern, name):
                return float(value)

        if default is not None:
            return float(default)

        raise ValueError(f"No setting found for {name}")

    return float(setting)

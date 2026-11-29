"""robots/{종류}/config/{종류}.yaml 로더."""

from __future__ import annotations

from pathlib import Path

import yaml

from dure_tools import REPO_ROOT
from dure_tools.virtual_robot.node import JointSpec

DEFAULT_ARM_CONFIG = REPO_ROOT / "robots" / "arm" / "config" / "arm.yaml"


def load_joints(path: Path = DEFAULT_ARM_CONFIG) -> list[JointSpec]:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    return [
        JointSpec(
            name=j["name"],
            min_rad=float(j["min_rad"]),
            max_rad=float(j["max_rad"]),
            max_vel_rad_s=float(j["max_vel_rad_s"]),
        )
        for j in data["joints"]
    ]

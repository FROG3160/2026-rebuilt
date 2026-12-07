"""Central loader for 2026-rebuilt's declarative YAML robot configuration."""

from functools import lru_cache
from pathlib import Path
from typing import Optional

from froglib.config import RobotConfig

_LOCAL_DEPLOY_DIR = Path(__file__).resolve().parent / "deploy"


@lru_cache(maxsize=1)
def get_robot_config(overlay: Optional[str] = None) -> RobotConfig:
    """Loads and caches ``deploy/robot.yaml`` (with optional profile overlay).

    Uses ``wpilib.getDeployDirectory()`` on the roboRIO and in simulation,
    falling back to the local ``roborio/deploy`` directory when running unit
    tests outside the robot deploy root.
    """
    try:
        return RobotConfig.from_deploy("robot.yaml", overlay=overlay)
    except FileNotFoundError:
        return RobotConfig.from_deploy(
            "robot.yaml", overlay=overlay, deploy_dir=_LOCAL_DEPLOY_DIR
        )

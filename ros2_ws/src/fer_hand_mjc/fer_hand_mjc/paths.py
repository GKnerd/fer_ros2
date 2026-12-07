"""Paths inside the installed share directory of fer_hand_mjc (no MuJoCo)."""
import os

from ament_index_python.packages import get_package_share_directory


def share_path(*parts: str) -> str:
    """Path inside the installed share directory of fer_hand_mjc."""
    return os.path.join(get_package_share_directory('fer_hand_mjc'), *parts)

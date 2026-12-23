"""PSVR2 bimanual teleoperator plugin.

LeRobot discovers this package by the `lerobot_teleoperator_` prefix and imports
it so `PSVR2BimanualConfig` can register `psvr2_bimanual`. Mapping and kinematics
stay importable even when lerobot is not installed.
"""

__all__ = ["PSVR2BimanualConfig", "PSVR2Bimanual"]

try:
    from .config_psvr2_bimanual import PSVR2BimanualConfig
    from .psvr2_bimanual import PSVR2Bimanual
except ImportError:  # Windows publisher / unit tests without LeRobot
    PSVR2BimanualConfig = None
    PSVR2Bimanual = None

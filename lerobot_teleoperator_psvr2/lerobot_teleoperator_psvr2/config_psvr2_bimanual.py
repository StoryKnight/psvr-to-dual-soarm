from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("psvr2_bimanual")
@dataclass(kw_only=True)
class PSVR2BimanualConfig(TeleoperatorConfig):
    udp_host: str = "0.0.0.0"
    udp_port: int = 5555
    watchdog_s: float = 0.25
    urdf_path: str | None = None
    scale: float = 0.5
    grip_threshold: float = 0.5
    ema_alpha: float = 0.35
    max_deg_per_sec: float = 45.0
    use_degrees: bool = True
    arms: str = "both"
    bimanual_keys: bool | None = None
    prefer_placo: bool = True
    joint_signs: dict[str, float] = field(default_factory=dict)
    joint_offsets: dict[str, float] = field(default_factory=dict)

from typing import Any

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_psvr2_bimanual import PSVR2BimanualConfig
from .pipeline import BimanualPipeline, action_keys
from .receiver import PoseReceiver


class PSVR2Bimanual(Teleoperator):
    config_class = PSVR2BimanualConfig
    name = "psvr2_bimanual"

    def __init__(self, config: PSVR2BimanualConfig):
        super().__init__(config)
        self.config = config
        self._receiver: PoseReceiver | None = None
        self._pipeline: BimanualPipeline | None = None
        self._connected = False

    @property
    def action_features(self) -> dict[str, type]:
        return {key: float for key in action_keys(self.config.arms, self.config.bimanual_keys)}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {key: float for key in action_keys(self.config.arms, self.config.bimanual_keys)}

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self._receiver = PoseReceiver(
            host=self.config.udp_host,
            port=self.config.udp_port,
            watchdog_s=self.config.watchdog_s,
        )
        self._pipeline = BimanualPipeline(
            urdf_path=self.config.urdf_path,
            scale=self.config.scale,
            grip_threshold=self.config.grip_threshold,
            ema_alpha=self.config.ema_alpha,
            max_deg_per_sec=self.config.max_deg_per_sec,
            use_degrees=self.config.use_degrees,
            arms=self.config.arms,
            bimanual_keys=self.config.bimanual_keys,
            joint_signs=self.config.joint_signs,
            joint_offsets=self.config.joint_offsets,
            prefer_placo=self.config.prefer_placo,
        )
        self._receiver.start()
        self._connected = True
        if calibrate:
            self.calibrate()

    def calibrate(self) -> None:
        print("PSVR2 teleop ready. Hold L1/R1 to clutch each arm; L2/R2 open the grippers.")

    def configure(self) -> None:
        return

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        assert self._receiver is not None
        assert self._pipeline is not None
        return self._pipeline.step(self._receiver.latest())

    @check_if_not_connected
    def send_feedback(self, feedback: dict[str, Any]) -> None:
        # LeRobot calls this with the measured joints before each get_action().
        if self._pipeline is not None:
            self._pipeline.apply_feedback(feedback)

    def disconnect(self) -> None:
        if self._receiver is not None:
            self._receiver.stop()
        self._receiver = None
        self._pipeline = None
        self._connected = False

from __future__ import annotations

from enum import IntEnum
from typing import Any, Mapping

import numpy as np


CONTRACT_VERSION = 1
OBSERVATION_SIZE = 14
CONTROL_FREQUENCY_HZ = 10.0


class ObservationIndex(IntEnum):
    OBSTACLE_IR_LEFT_CLEARANCE = 0
    OBSTACLE_IR_CENTER_CLEARANCE = 1
    OBSTACLE_IR_RIGHT_CLEARANCE = 2
    ROTATING_LONG_RANGE_IR_CLEARANCE = 3
    TARGET_IR_IN_CLAW = 4
    BALL_OFFSET_X = 5
    BALL_CONFIDENCE = 6
    BALL_VISIBLE = 7
    LAST_BALL_DIRECTION = 8
    TIME_SINCE_BALL_SEEN = 9
    SENSOR_HEAD_YAW = 10
    PREVIOUS_THROTTLE = 11
    PREVIOUS_STEERING = 12
    PREVIOUS_HEAD_COMMAND = 13


DEFAULTS = np.array(
    [1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0],
    dtype=np.float32,
)


def _clip(value: Any, low: float, high: float, default: float) -> float:
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        numeric = default
    if not np.isfinite(numeric):
        numeric = default
    return float(np.clip(numeric, low, high))


def build_observation(packet: Mapping[str, Any]) -> np.ndarray:
    """Build the exact observation_contract_v1 vector from normalized inputs."""
    vector = DEFAULTS.copy()
    fields = (
        ("obstacle_ir_left_clearance", 0, 0.0, 1.0),
        ("obstacle_ir_center_clearance", 1, 0.0, 1.0),
        ("obstacle_ir_right_clearance", 2, 0.0, 1.0),
        ("rotating_long_range_ir_clearance", 3, 0.0, 1.0),
        ("target_ir_in_claw", 4, 0.0, 1.0),
        ("ball_offset_x", 5, -1.0, 1.0),
        ("ball_confidence", 6, 0.0, 1.0),
        ("ball_visible", 7, 0.0, 1.0),
        ("last_ball_direction", 8, -1.0, 1.0),
        ("time_since_ball_seen", 9, 0.0, 1.0),
        ("sensor_head_yaw", 10, -1.0, 1.0),
        ("previous_throttle", 11, -1.0, 1.0),
        ("previous_steering", 12, -1.0, 1.0),
        ("previous_head_command", 13, -1.0, 1.0),
    )
    for name, index, low, high in fields:
        vector[index] = _clip(packet.get(name), low, high, DEFAULTS[index])
    return vector


def normalize_yolo_offset(bbox_center_x_px: float, image_width_px: float) -> float:
    if image_width_px <= 0:
        return 0.0
    return _clip(2.0 * bbox_center_x_px / image_width_px - 1.0, -1.0, 1.0, 0.0)


def normalize_clearance(distance_m: float, maximum_range_m: float) -> float:
    if maximum_range_m <= 0:
        return 1.0
    return _clip(distance_m / maximum_range_m, 0.0, 1.0, 1.0)

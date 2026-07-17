from __future__ import annotations

import argparse
import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional

import numpy as np

from .contracts import OBSERVATION_SIZE, build_observation


@dataclass
class SafeAction:
    throttle: float = 0.0
    body_steering: float = 0.0
    sensor_head_yaw: float = 0.0
    stop_reason: str = "none"


class SafetyLimiter:
    def __init__(self, maximum_action_rate_per_second: float = 4.0) -> None:
        self.maximum_action_rate_per_second = maximum_action_rate_per_second
        self.previous = np.zeros(3, dtype=np.float32)

    def filter(
        self,
        requested: np.ndarray,
        packet: Mapping[str, Any],
        delta_time: float,
        ranges_fresh: bool,
        inference_alive: bool = True,
        emergency_stop: bool = False,
        manual_override: bool = False,
    ) -> SafeAction:
        if emergency_stop:
            return self._stop("emergency_stop")
        if manual_override:
            return self._stop("manual_override")
        if not inference_alive:
            return self._stop("inference_watchdog")
        if not ranges_fresh:
            return self._stop("stale_obstacle_sensors")

        action = np.clip(np.asarray(requested, dtype=np.float32), -1.0, 1.0)
        nearest = min(
            float(packet.get("obstacle_ir_left_clearance", 1.0)),
            float(packet.get("obstacle_ir_center_clearance", 1.0)),
            float(packet.get("obstacle_ir_right_clearance", 1.0)),
        )
        reason = "none"
        if action[0] > 0 and nearest <= 0.12:
            action[0] = 0.0
            reason = "obstacle_stop"
        elif action[0] > 0 and nearest < 0.45:
            action[0] *= (nearest - 0.12) / (0.45 - 0.12)
            reason = "obstacle_slowdown"

        if (
            action[0] > 0.25
            and float(packet.get("rotating_long_range_ir_clearance", 1.0)) < 0.18
        ):
            action[0] = 0.25
            reason = "near_object_speed_limit"

        max_delta = self.maximum_action_rate_per_second * max(delta_time, 1e-3)
        action = self.previous + np.clip(action - self.previous, -max_delta, max_delta)
        self.previous = action
        return SafeAction(float(action[0]), float(action[1]), float(action[2]), reason)

    def _stop(self, reason: str) -> SafeAction:
        self.previous.fill(0.0)
        return SafeAction(stop_reason=reason)


class OnnxPolicy:
    """Small ML-Agents ONNX adapter supporting feed-forward and recurrent exports."""

    def __init__(self, model_path: str | Path) -> None:
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise RuntimeError("Install requirements-runtime.txt first") from exc
        self.session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        self.memory: Dict[str, np.ndarray] = {}

    def reset(self) -> None:
        self.memory.clear()

    def act(self, observation: np.ndarray) -> np.ndarray:
        observation = np.asarray(observation, dtype=np.float32)
        if observation.shape != (OBSERVATION_SIZE,):
            raise ValueError(f"expected observation shape ({OBSERVATION_SIZE},), got {observation.shape}")

        feeds: Dict[str, np.ndarray] = {}
        observation_used = False
        for input_meta in self.session.get_inputs():
            name = input_meta.name
            lowered = name.lower()
            if not observation_used and ("obs" in lowered or "vector" in lowered):
                feeds[name] = observation.reshape(1, -1)
                observation_used = True
            elif "memory" in lowered or "recurrent" in lowered:
                feeds[name] = self.memory.get(name, self._zeros_for(input_meta.shape))
            elif "action_mask" in lowered:
                feeds[name] = self._zeros_for(input_meta.shape)
            else:
                feeds[name] = self._zeros_for(input_meta.shape)

        outputs = self.session.run(None, feeds)
        metas = self.session.get_outputs()
        action: Optional[np.ndarray] = None
        for meta, value in zip(metas, outputs):
            lowered = meta.name.lower()
            array = np.asarray(value, dtype=np.float32)
            if "memory" in lowered or "recurrent" in lowered:
                input_name = meta.name.replace("output", "input").replace("out", "in")
                self.memory[input_name] = array
            if action is None and "continuous" in lowered and "action" in lowered:
                action = array.reshape(-1)[:3]

        if action is None:
            for value in outputs:
                flat = np.asarray(value, dtype=np.float32).reshape(-1)
                if flat.size >= 3:
                    action = flat[:3]
                    break
        if action is None:
            raise RuntimeError("could not find a three-value continuous action output")
        return np.clip(action, -1.0, 1.0)

    @staticmethod
    def _zeros_for(shape: Iterable[Any]) -> np.ndarray:
        resolved = [1 if not isinstance(value, int) or value <= 0 else value for value in shape]
        return np.zeros(resolved, dtype=np.float32)


def run_replay(model: OnnxPolicy, replay_path: Path) -> None:
    limiter = SafetyLimiter()
    previous_timestamp: Optional[float] = None
    with replay_path.open("r", encoding="utf-8") as stream:
        for line in stream:
            if not line.strip():
                continue
            packet = json.loads(line)
            timestamp = float(packet["timestamp_s"])
            delta = 0.1 if previous_timestamp is None else max(0.001, timestamp - previous_timestamp)
            previous_timestamp = timestamp
            observation = build_observation(packet)
            requested = model.act(observation)
            safe = limiter.filter(
                requested,
                packet,
                delta,
                ranges_fresh=bool(packet.get("ranges_fresh", True)),
            )
            print(json.dumps(safe.__dict__, sort_keys=True))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--replay", required=True, type=Path)
    args = parser.parse_args()
    run_replay(OnnxPolicy(args.model), args.replay)


if __name__ == "__main__":
    main()

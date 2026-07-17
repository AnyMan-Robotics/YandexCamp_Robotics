# Raspberry Pi inference runtime

`contracts.py` is the Python mirror of `RobotContracts.cs`. `inference_wrapper.py` runs an exported ML-Agents ONNX model, preserves recurrent state when present, and applies an independent safety limiter. `ros_adapter.py` publishes safe `/cmd_vel` and `/cmd_camera_pan` commands at 10 Hz.

The existing robot-specific `/sensor/data` message schema was not included in the supplied documentation. The robot bridge must convert it, the claw IR result, the head angle, and Raspberry Pi YOLO output into a JSON `std_msgs/String` on `/policy/input_v1`. Field names and ranges are fixed by `Contracts/observation_contract_v1.yaml`.

Run the preprocessing/safety tests without ONNX Runtime:

```bash
.venv-runtime/bin/python -m unittest robot_runtime.test_contracts
```

Replay a trained model:

```bash
.venv-runtime/bin/python -m robot_runtime.inference_wrapper \
  --model results/gfsx_final/GFSXBallApproach-v1.onnx \
  --replay robot_runtime/replay_example.jsonl
```

The adapter stops the rover if obstacle data is older than 0.35 s, inference is unavailable, manual override is active, or emergency stop is asserted. Wire the physical emergency stop and manual override into the same safety decision before field operation.

# Scale stability decision

The digital twin keeps every external contract in meters and uses a single conversion at the Unity physics boundary.

| Variant | Ball diameter | Robot body W x L x H | Room | Result |
|---|---:|---:|---:|---|
| 1 unit/m | 0.05 | 0.15 x 0.265 x 0.15 | 5 x 6 | Settled in the isolated primitive test, but leaves little margin for the imported compound rover and claw contacts. |
| 2 units/m | 0.10 | 0.30 x 0.53 x 0.30 | 10 x 12 | Stable boundary option. |
| 4 units/m | 0.20 | 0.60 x 1.06 x 0.60 | 20 x 24 | Selected: stable geometry with moderate scene size. |
| 8 units/m | 0.40 | 1.20 x 2.12 x 1.20 | 40 x 48 | Stable, but needlessly increases travel distances and broad-phase scene size. |

The PlayMode settling test produced zero persistent vertical jitter for all four isolated balls. The 4x variant is selected because it also keeps the 5 cm ball comfortably above the project's 0.1-unit critical-geometry floor while avoiding the oversized 8x room.

Selected conversion:

```text
1 real meter = 4 Unity units
5 cm ball = 0.20 Unity units
15 x 26.5 x 15 cm body = 0.60 x 1.06 x 0.60 Unity units
20 cm gripper = 0.80 Unity units
```

Changing `SimulationScale.UnitsPerMeter` changes only Unity geometry and dynamics. It must not change the observation or action contracts.

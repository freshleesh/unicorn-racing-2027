# unicorn_mppi_msgs

| Message | Publisher | Content |
|---|---|---|
| `MppiDiagnostics` | `mppi_node` on `/mppi/diagnostics` | Cycle validity and braking reason, solve time, delays, predicted `s`/`d`, command, ESS, per-term costs, obstacles used. |
| `GtState` | the Gazebo plugin on `/sim/gt_state` | True body state, tyre slips and forces, accelerations; for evaluation only. |
| `ObstacleCircles` | `obstacle_adapter` on `/obstacles/circles` | Obstacle centres and diameters for MPPI (racestack mode, `obstacle_msg: circles`). |
| `ReferenceLine` | `lane_changer` on `/lane_changer/reference` | Closed line with speed and distances to the track bounds, for MPPI (`reference_topic`). |
| `LaneState` | `lane_changer` on `/lane_changer/state` | State, lane the car is in, target line, offsets. |

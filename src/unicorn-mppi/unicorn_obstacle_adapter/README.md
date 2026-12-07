# unicorn_obstacle_adapter

`/obstacle_map/obstacles` (`ur_msgs/ObstacleArray`, racestack's obstacle map) to `/obstacles/circles`
(`unicorn_mppi_msgs/ObstacleCircles`), which `mppi_node` reads with `obstacle_msg: circles`.
`racestack.launch.py` starts it. Without `ur_msgs` (the old stack) the package builds nothing.

| Parameter | Default | |
|---|---|---|
| `min_diameter` | 0.30 m | Smaller clusters are enlarged to this (the old fixed MPPI circle). |
| `include_dynamic` | true | Also pass obstacles the map marks as moving. They are treated as standing where they are now. |

Why the obstacle list and not the point clouds or `/tracking/obstacles`: it is in the map frame with a position and size per
object, already confirmed over three scans, kept while hidden and cleared when the lidar sees through it, and it needs
neither the Frenet conversion nor the opponent tracker.

Limits: one circle per cluster, and MPPI clamps its diameter to `max_size` (0.45 m), so the ends of a long object
(a board) are not covered. No velocity or prediction.

The map's `size` is twice the farthest point from the cluster centre and read 0.5 to 0.6 m for a 0.3 m box in racestack's simulator.
Forwarding it is the cautious choice: at one spot on a curve MPPI crept past for about 30 s, and passed normally with `max_size: 0.30`
(the old stack's circle) set for `mppi` in the overrides file. That setting under-covers objects larger than 0.3 m.

MPPI uses the raceline's `d_left`/`d_right` as the walls, which are 0.1 to 0.4 m tighter than the `map_1127_1959` occupancy map.
Where an obstacle leaves no passage that can be reached within those bounds, it stops short and waits.

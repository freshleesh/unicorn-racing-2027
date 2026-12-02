# unicorn_mppi_core

ROS-independent MPPI library: optimizer (information-theoretic weights, Savitzky-Golay smoothing, retry policy), cost terms (`critics.hpp`),
track and raceline (`track.hpp`, loader for `maps/<map>/raceline/raceline.csv`), latency compensation, and the driver that wires them to a vehicle model.
Parts derive from Nav2's `nav2_mppi_controller` (Apache-2.0); see `../THIRD_PARTY.md` and `LICENSE.Apache-2.0`.

Parameters are declared once in `parameters.hpp` and can be set by name from a ROS node. `tools/mppi_track_sim.cpp` runs the optimizer closed loop without ROS;
`tools/export_track.py` converts a map folder to the binary track file that program reads.

Tests include the closed-loop equivalence with the pre-port core (`Equivalence.*`) and the raceline loader (`Raceline.*`).

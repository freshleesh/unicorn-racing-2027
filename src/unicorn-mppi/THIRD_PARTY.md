# Third-party sources

Same convention as `src/drivers/VENDORED.md`: what was copied, from where, under which license.

| Where | Upstream | Version | License |
|---|---|---|---|
| `unicorn_mppi_core/include/unicorn_mppi_core/nav2_derived.hpp` (optimizer update, fallback, Savitzky-Golay filter; rewritten without xtensor, two control channels) | https://github.com/ros-navigation/navigation2, `nav2_mppi_controller` | tag 1.3.11, commit 6e0958affab9bc6c2367aa68c3bead164c2bc697 | Apache-2.0 (file headers; the package-level `LICENSE.md` upstream says MIT, the file headers are followed). Text: `unicorn_mppi_core/LICENSE.Apache-2.0` |

The Magic Formula tyre model is the published formula (Pacejka); no code was copied for it.
For the Gazebo side see `src/sim-gazebo/THIRD_PARTY.md`.

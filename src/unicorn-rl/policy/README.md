# policy

Exported policies, one file per policy: `<name>.pt` and its `<name>.json`. `policy:=<name>` (launch argument,
manager profile `rl`) picks one; the default is `e0_0.33`. Files here are not in git by default (`.gitignore`): export them on the server with
rl-racing `scripts/tools/export_policy.py` (commands in `../README.md`) and copy them to the car. Exception: `e0_0.33_mirror` and
`e0_0.33_mirror_acc` were added with `git add -f` (about 750 KB each) so they can be pulled onto a laptop that is not on the PC's network.

| Name | Sweep config | Meaning | Validation (900 runs, sweep `main`, 2026-12) |
|---|---|---|---|
| `e0_0.33` | `e0_0.33_s102` | Reward error distance e0 = 0.33 m: more accurate | finish 100 %, lap 32.04 s, lateral RMS 0.083 m |
| `e0_0.33_mirror` | `e0_0.33_s102` + `--mirror-prob 0.5` | Same as `e0_0.33`, trained with left-right mirrored episodes (half of the envs) so it has no left/right bias | normal direction: finish 100 %, lap 32.10 s, lateral RMS 0.086 m; mirrored track: lap 33.60 s, lateral RMS 0.075 m (906 runs each, eval_suite, 2026-12, Isaac only; Gazebo not yet checked) |
| `e0_0.33_mirror_acc` | `e0_0.33_mirror` + accuracy penalty fine-tune (`--acc-th 0.03 --acc-e 0.03 --actor-lr 1e-4`, 20 001 steps) | Same as `e0_0.33_mirror`, but errors beyond 3 cm are penalised harder: smaller lateral error and wheel slip, slower laps | eval_suite 906 runs per direction (2026-12, Isaac only; Gazebo not yet checked): finish 100 % for mu >= 0.5 both directions (2 of 906 fail at mu 0.3, mirrored); lateral RMS 3.0 cm, max 8.8 cm (`e0_0.33_mirror`: 8.0 / 22.2 cm); lap 12.21 s vs 10.34 s (+18 %) |
| `e0_0.6` | `e0_0.6_s101` | e0 = 0.6 m: tolerates more lateral error, faster | finish 100 %, lap 31.76 s, lateral RMS 0.113 m |

e0 is the distance over which the training reward decays with the lateral error (the "mult" reward of rl-racing):
a larger e0 trades tracking accuracy for lap time. Lap time and lateral error are means over the environments every
candidate finished. `e0_0.33_s101` (seed 101) has a lower lateral error (0.073 m) and a slower lap (32.21 s);
`e0_0.6` has only seed 101 (seed 102 was not trained to the end).

`<name>.json` says where a file comes from: run, checkpoint hash, git commit, car.yaml hash and the ranking.

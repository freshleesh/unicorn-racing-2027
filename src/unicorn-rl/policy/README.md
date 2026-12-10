# policy

Put the exported policy here as `policy.pt` (with its `policy.json`); `rl.launch.py` loads it by default.
Files here are not in git: export them on the server with rl-racing `scripts/tools/export_policy.py`
(see `../README.md`) and copy them to the car.

`policy.json` says where the file comes from: run, checkpoint hash, git commit, car.yaml hash and why this run was chosen.

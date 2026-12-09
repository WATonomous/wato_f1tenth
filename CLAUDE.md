# CLAUDE.md

All agent instructions live in `AGENTS.md`, so every tool shares one source. Read it first.

@AGENTS.md

What this person can reach, if set up (git-ignored, written by `repo-setup`):

@agents/local-access.md

Your own standing permissions for this checkout, if you have written any (git-ignored; copy
`agents/local.example.md` to create it):

@agents/local.md

Skills in `.claude/skills/` wrap the shared workflows: `repo-setup` (first-time access and SSH
setup), `add-a-node`, `add-controller`, `add-local-planner`, `port-to-jazzy`,
`update-legacy-branch`, `car-ssh` (run commands on the Jetson over SSH from this machine),
`vesc-firmware` (VESC Tool, motor settings and tuning on the car), `ml-data` (annotation and
training with the model farm in `tools/`) and `watcloud` (SLURM jobs and GPUs on the cluster).
Three run the staged pipelines in `agents/pipelines/`: `car-session` (a test session on the car),
`review-pr` and `raceline` (the raceline generator in `tools/`).

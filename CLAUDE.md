# CLAUDE.md

All agent instructions live in `AGENTS.md`, so every tool shares one source. Read it first.

@AGENTS.md

What this person can reach, if set up (git-ignored, written by `repo-setup`):

@agents/local-access.md

Your own standing permissions for this checkout, if you have written any (git-ignored; copy
`agents/local.example.md` to create it):

@agents/local.md

Skills in `.claude/skills/` wrap the shared workflows: `repo-setup` (first-time access and SSH
setup), `add-a-node`, `port-to-jazzy` and `car-ssh` (run commands on the Jetson over SSH from this
machine). The rest run the staged pipelines in `agents/pipelines/`: `car-session` (a test session
on the car), `review-pr`, `raceline` (the raceline generator in `tools/`), `update-legacy-branch`,
`add-controller` and `add-local-planner`, `vesc-firmware` (VESC motor settings and tuning on the
car), `ml-data` (from a drive to a labelled dataset in the model farm in `tools/`) and `watcloud`
(SLURM jobs and GPUs on the cluster). `just-execute` approves the initial plan once, then executes
without explanations or confirmation dialogs.

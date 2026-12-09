# 01_preflight: see the car's state and agree the plan

One job: know what is on the car and what this session is for, before anything starts.

## Inputs

- From the human: the goal (a controller, a gain, a dataset), the car's SSH host, the checkout
- Reference: `agents/workflows/remote-car.md` sections 1, 2 and 6
- Reference: the last run's `05_wrapup.md` in `runs/car-session/`, if there is one (open items,
  values left on the car)

Do NOT load: `deploy-to-car.md`'s old-layout checklist, `vesc-firmware.md` (VESC changes are
their own job), earlier runs' analyses.

## Process

1. `ssh -o BatchMode=yes -o ConnectTimeout=5 <host> true`. If it fails, stop (`remote-car.md` section 1).
2. In the car's checkout: `git fetch -q && git status -sb && git log --oneline -1`.
3. `docker ps --format '{{.Names}} {{.Status}}'`. Read the settings that pick the run from the car's
   `watod-config.local.sh`: `CONTROLLER`, `LOCAL_PLANNER`, `TRACK`, `DIRECTION`,
   `REALSENSE_MODE`, `BAG_PRESET`.
4. Check free disk with `df -h ~` (`car_data` bags take about 400 MiB a minute). If the stack is
   up, read the battery from `/hal/battery` (`remote-car.md` section 6).
5. Write the file with a plan for the goal, and ask the human to confirm it.

## Output: `01_preflight.md`

```markdown
check: waiting: the human confirms the plan
- Car: <host>, <checkout>, <branch> @ <sha>, <clean | changed files>, <n> behind its remote
- Running: <containers | nothing>
- Settings: CONTROLLER=.. TRACK=.. DIRECTION=.. REALSENSE_MODE=.. BAG_PRESET=..
- Disk free: .. Battery: ..
- Plan: <goal>. Before bring-up: <pull, settings to change, modules to rebuild>
```

## Check

The human confirms or edits the plan. Then set the first line to `check: pass`.

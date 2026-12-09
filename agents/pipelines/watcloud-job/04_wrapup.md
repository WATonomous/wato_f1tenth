# 04_wrapup: results out, nothing of ours left running

One job: report how it ended, get the results where they belong, and leave nothing running.

## Inputs

- Working: `02_plan.md` (where results go), `03_run.md` (the ID and how it ended)
- Reference: `agents/workflows/watcloud.md` section 4 (the end report) and section 5 (storage)

Do NOT load: the job's source, other runs.

## Process

1. Report the end: `sacct -X -j <id> --format=JobID,JobName%20,State,ExitCode,Elapsed,NodeList%15`.
2. Copy the results to where `02_plan.md` said, and check them (file count, checksums for anything
   copied off). A farm labelling run: `farm job pull <run>` brings it to the farm's
   `data/autolabel/<run>/`. Anything else: a throttled `rsync` from `/mnt/wato-drive2/<user>/`.
3. Stop what this run started: `./asd-dev stop --name <name>`, then `./asd-dev status` must not
   list it. `squeue --me` must not list this run's jobs.
4. If something new was proven, mark it *(checked)* in `watcloud.md` and fix what was wrong.

## Output: `04_wrapup.md`

```markdown
check: pass | fail: <still running: what> | waiting: the human on the results
- Ended: job <id> <state> exit <code> after <elapsed> on <node>
- Results: <where>, <n files>, checked
- Left running: nothing (squeue --me and asd-dev status checked at <time>)
- watcloud.md: <unchanged | marked checked: what>
```

## Check

`squeue --me` and `asd-dev status` show nothing from this run, and the results are where the plan
said. Then `check: pass`.

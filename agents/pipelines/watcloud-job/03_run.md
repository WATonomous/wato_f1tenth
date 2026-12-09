# 03_run: submit, record the ID, watch it

One job: run exactly the approved request, and keep track of it until it ends.

## Inputs

- Working: `02_plan.md` (must be `check: pass`): the approved request, word for word
- Reference: `agents/workflows/watcloud.md` section 4 (submit, watch, cancel)

Do NOT load: section 2 again unless the job won't start (then look at why).

## Process

1. Submit exactly what `02_plan.md` approved: `sbatch <script>`, `farm job ... --submit`, or the
   `asd-dev start` line. Any change to the request goes back to `02_plan.md`.
2. Record the job ID (or session name) at once.
3. Watch with `squeue --me` and `sacct -X -j <id> ...`, and read the log under `logs/`. A farm job:
   `farm job status` and `farm job logs <id>` (it sees only its own jobs). In a session, long
   commands run with `setsid nohup`, a log in home and an exit marker.
4. A session never sits idle: when its work is done, go to `04_wrapup.md` and stop it.
5. If it misbehaves (memory past its shard, stuck), tell the human, and after their OK cancel it by
   ID: `scancel <id>`, or `farm job cancel <id>` for a farm job.

## Output: `03_run.md`

```markdown
check: pass | waiting: the job is running | fail: <failed, cancelled, timed out: why>
- Submitted: <time>, job <id> | session <name>
| Time | State | Node | Note (log line, progress) |
| --- | --- | --- | --- |
```

## Check

`sacct` shows an end state (COMPLETED, FAILED, CANCELLED, TIMEOUT), or the session's work is done.
COMPLETED is `pass`; any other end state is `fail` with the reason from the log.

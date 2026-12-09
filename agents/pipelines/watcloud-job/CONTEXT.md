# watcloud-job: one piece of work on the WATcloud cluster, started and stopped cleanly

One run is one piece of work: a batch job, a `farm job`, or an `asd-dev` session:
`runs/watcloud-job/<date>-<name>/`. The agent works from the developer's machine over SSH, one
command at a time.

| Stage | Job | Check |
| --- | --- | --- |
| `01_look.md` | access, what is free, what is already running | SSH works |
| `02_plan.md` | the tool, the exact resources, a dry run | the human approves the request |
| `03_run.md` | submit, record the ID, watch it | the job reaches an end state |
| `04_wrapup.md` | state and exit code, results out, nothing left running | queue and sessions empty |

Reference for every stage: `agents/workflows/watcloud.md` "Rules" and "Use the ASD tooling first".
Questions that aren't a job (access, quotas, free GPUs) don't need a run: use the workflow.

At every stage:

- **Ask before submitting anything**, with the exact resources and time limit. Looking is free.
- **Login nodes only submit.** No installs, training or big copies there.
- **Only your own jobs and sessions:** cancel by ID after looking; never `scancel -u`, `pkill` or
  `asd-dev stop --all`. Never touch another person's folder on `/mnt/wato-drive*`.
- No passwords, tokens or webhook URLs in scripts, logs, run files or this repo.

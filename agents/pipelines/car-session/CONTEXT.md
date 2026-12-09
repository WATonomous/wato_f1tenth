# car-session: test the stack on the real car

One run is one sitting at the car: check it, bring the stack up, drive and record, analyse, wrap
up. The agent works from the developer's machine over SSH (`agents/workflows/remote-car.md`).
Nothing agent-related runs on the car.

| Stage | Job | Check |
| --- | --- | --- |
| `01_preflight.md` | see the car's state, agree the plan | the human |
| `02_bringup.md` | apply the plan, build what changed, start | `./watod contract` |
| `03_drive.md` | one row per drive: values, bag, what happened | the human, per drive |
| `04_analyze.md` | explain a drive from its bag, propose one change | the human approves |
| `05_wrapup.md` | bags copied and verified, values settled, stack state | checksums + the human |

03 and 04 repeat: drive, analyse, change one thing, drive again. Each repeat adds a row to
`03_drive.md` and a section to `04_analyze.md`. Nothing is renumbered.

Run folder: `runs/car-session/<date>-<slug>/`. `values/known-good/` holds the files as they
were before the first change, and `values/<drive #>/` holds them as they were before each later
change, so any drive can be reverted. Run rules: `../CONTEXT.md`.

At every stage:

- **Before anything can move,** the human decides wheels-up or on the floor, holds the dead man
  switch, and says go. Stop means stop.
- **Rules 1 and 16:** ask before `./watod up|build|down` on the car and before deleting a bag,
  unless `agents/local.md` grants it.
- **Rule 2:** hand `sudo`, mounting and anything under `/dev` to the human as exact commands.
- **Never commit or push from the car.** Changes are made on the developer's machine and pulled
  onto the car (`remote-car.md` section 4).

# vesc-tune: change the VESC's motor settings one at a time, with a backup

One run is one tuning sitting at the car: `runs/vesc-tune/<date>-<slug>/`. The settings live on the
VESC, not in the repo. The agent works from the developer's machine over SSH with the headless
scripts in `agents/scripts/vesc/`.

| Stage | Job | Check |
| --- | --- | --- |
| `01_backup.md` | stack down, settings read and backed up off the car | backup copied, the human |
| `02_change.md` | one change: why, dry run, write | read-back matches, the human's go |
| `03_test.md` | the matching test, analysed against the last good run | the human, per test |
| `04_wrapup.md` | settings table, final backup, stack state | the human |

02 and 03 repeat: one change, one test, keep or revert. A revert is a change too. Each repeat adds
a section to `02_change.md` and a row to `03_test.md`. Nothing is renumbered.

Reference for every stage: `agents/workflows/vesc-firmware.md` "Safety, every time" and "Headless
scripts". Building VESC Tool or upgrading firmware is not a run: follow the workflow directly.

At every stage:

- **Rule 2:** the scripts open `/dev/ttyACM0`. Run each one only after the human's explicit go for
  that run; otherwise write the command down for them.
- **Before anything moves,** say what will happen, for how long and how fast, and whether it is
  off the ground (car on a stand) or on the floor (clear floor, someone ready to catch it). Wait
  for "go". Stop means stop.
- **Rule 1:** ask before `./watod down|up` on the car. Never ask for the car's password.

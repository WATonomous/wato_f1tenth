# 03_test: the matching test, one row per test

One job: run the test that shows the change's effect, and compare it with the last good run.

## Inputs

- Working: the latest section of `02_change.md` (must be `check: pass`), earlier rows here
- Reference: `vesc-firmware.md` "Headless scripts" (which test moves what) and "Tuning loop"
  steps 3 and 4

Do NOT load: "Build VESC Tool on the car", `remote-car.md` beyond what `01_backup.md` used.

## Process

1. Pick the test for the change: launches need `ground_test` or `current_sweep`, braking needs
   `brake_test`, speed and heat need `highspeed_offground`.
2. Tell the human what it does, how long and how fast, and off-ground or floor. Wait for "go".
3. Run it with `run_vesc_script.sh <test>`. Copy the log back with `scp` and run the matching
   `analyze_*.py` here.
4. Compare with the last good row. Run it twice when one result could be luck.
5. Ask the human: keep it, revert it (a new change in `02_change.md`), or try another value.

## Output: `03_test.md`

```markdown
check: waiting: the human's verdict on test <n>
| # | Change | Test | Off-ground / floor | Result (from the analysis) | vs last good | Keep |
| --- | --- | --- | --- | --- | --- | --- |
```

## Check

Each row has the human's verdict and keep / revert. When the human says the goal is met, or to
stop, set the first line to `check: pass` and go to `04_wrapup.md`. Otherwise back to `02_change.md`.

# 03_drive: one row per drive

One job: for each drive the human runs, record it and log what ran and what happened.

## Inputs

- Working: `02_bringup.md` (must be `check: pass`), and the change approved last in `04_analyze.md`
- Reference: `agents/workflows/deploy-to-car.md` "Recording on the car"

Do NOT load: the controller's source (the YAML holds the values), other runs.

## Process

1. Before the session's first change, copy every file you may change (the controller's YAML,
   `vesc.yaml`, the car's `watod-config.local.sh`) from the car into the run's
   `values/known-good/` on this machine (`scp <host>:<checkout>/<path> ...`). Before each later
   change, copy the file into `values/<drive #>/`. To revert, copy it back to the car.
2. Make only the change the human approved, one per drive, by one of the two routes in
   `remote-car.md` section 4. Then rebuild or recreate only the module it touches
   (`02_bringup.md` steps 2 and 3).
3. When the human says start, run `./watod bag record -d`. When they say stop, run
   `./watod bag stop`. Bags land in `bags/` in the car's checkout.
4. Rename the bag to the drive's name (`mv bags/recording_<...> bags/<name>`). Delete a bag only
   when the human says so.
5. Add the row. If the human hasn't said what happened, ask.

## Output: `03_drive.md`

```markdown
check: waiting: the human's verdict on drive <n>
| # | Time | Bag | Branch @ sha | Changed (old -> new) | What happened | Keep |
| --- | --- | --- | --- | --- | --- | --- |
```

## Check

The human gives each drive a verdict (clean lap, crash, swung wide, ...) and says keep or delete.
Once every row has both, set the first line to `check: pass`.

# 02_change: one setting, dry-run, then written

One job: write exactly one change (or one revert) to the VESC, with the reason recorded.

## Inputs

- Working: `01_backup.md` (must be `check: pass`), the last row of `03_test.md` if any
- Reference: `vesc-firmware.md` "Headless scripts" (`set_mcconf`), "Tuning loop" step 2, and
  "What the 2026-11 tuning found" (what was tried, what helped)
- Reference: `agents/scripts/vesc/changes.example.json`

Do NOT load: the test scripts' QML, the analysis scripts.

## Process

1. Pick one setting and say why, from the goal and the last test. A revert swaps `expect` and
   `value` of the change being undone.
2. Write `~/vesc_configs/changes.json` on the car with `"dry_run": true` and an `expect` for every
   value. After the human's go, run `set_mcconf` and show the output.
3. After another go, set `"dry_run": false` and run it again. It snapshots
   `history/<time>_before_<label>.xml` and `_after_`, and reads the values back.
4. If the human ever wants the motor faster at the top, raise ROS `speed_max` in `vesc.yaml` and
   `l_max_erpm` together (the workflow says why).

## Output: `02_change.md` (one section per change)

```markdown
check: pass | fail: <expect mismatch | read-back differs> | waiting: the human's go
## Change <n>: <setting> <old> -> <new>
- Why: ..
- Dry run: ok; written: <time>; read back: matches
- Snapshots: history/<time>_before_<label>.xml, _after_
```

## Check

The dry run passed, the human said go, and the read-back matches the new value. Then
`check: pass`, and go to `03_test.md`.

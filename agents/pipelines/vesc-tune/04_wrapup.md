# 04_wrapup: settings table, final backup, stack state

One job: leave the VESC in a known state, backed up, with the next session knowing what changed.

## Inputs

- Working: `01_backup.md` (the starting values), `02_change.md`, `03_test.md` (the verdicts)
- Reference: `vesc-firmware.md` "Tuning loop" step 5, and its findings table

Do NOT load: the test logs again (the rows hold the results).

## Process

1. Check every change marked revert in `03_test.md` was reverted (its read-back is the old value).
2. After the human's go, run `save_configs` again and copy that backup here with checksums, as in
   `01_backup.md`.
3. Write the settings table: original vs now, for every setting changed in this run.
4. If a kept change is a new finding, offer to add it to `vesc-firmware.md`'s findings and table.
   A change to ROS-side values (`vesc.yaml`) is committed on the developer's machine, on a branch.
5. Ask whether to bring the stack back up (`./watod up` on the car), or leave it down.

## Output: `04_wrapup.md`

```markdown
check: pass | fail: <a revert didn't take | checksum mismatch>
| Setting | Original | Now | Test that showed it |
| --- | --- | --- | --- |
- Final backup: ~/wato/vesc_configs/<time>, sha256 match
- Workflow updated: <yes: what | no>
- Stack: up | down (the human's call)
- Next time: ..
```

## Check

Every revert took, the final backup is here with matching checksums, and the human confirms the
table and the stack state. The next run's `01_backup.md` reads this file.

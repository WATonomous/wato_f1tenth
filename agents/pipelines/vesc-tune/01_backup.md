# 01_backup: the VESC's settings, backed up off the car

One job: a copy of the current motor and app config on this machine before anything is written.

## Inputs

- From the human: the goal (launch stutter, braking, top speed, ...), the car's SSH host
- Reference: `agents/workflows/remote-car.md` section 1, `vesc-firmware.md` "The hardware"
- Reference: the last run's `04_wrapup.md` in `runs/vesc-tune/`, if there is one

Do NOT load: "Build VESC Tool on the car" (only if `vesc_tool_6.00` is missing on the car), "What the
2026-11 tuning found" until `02_change.md` needs it.

## Process

1. `ssh -o BatchMode=yes -o ConnectTimeout=5 <host> true`. If it fails, stop.
2. Check `~/vesc_tool/build/lin/vesc_tool_6.00` exists on the car. If not, stop: building it is
   the workflow's job.
3. The stack must be down (only one program holds the port): ask, then `./watod down` on the car.
4. After the human's go: `agents/scripts/vesc/run_vesc_script.sh save_configs` from the car's
   checkout.
5. Copy the backup here: `rsync -a <host>:~/vesc_configs/backups/<time>/ ~/wato/vesc_configs/<time>/`,
   and compare `sha256sum` on both ends.
6. Read the settings the goal touches from `mcconf.xml` into the table.

## Output: `01_backup.md`

```markdown
check: waiting: the human confirms the goal and the starting values
- Car: <host>; VESC Tool 6.00: present; stack: down
- Backup: <host>:~/vesc_configs/backups/<time> -> ~/wato/vesc_configs/<time>, sha256 match
- Goal: ..
| Setting | Now |
| --- | --- |
```

## Check

The backup is on this machine with matching checksums, and the human confirms the goal. Then
`check: pass`.

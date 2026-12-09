# 02_bringup: apply the plan, build what changed, start

One job: get the stack running as the plan says, with every contract topic at its rate.

## Inputs

- Working: `01_preflight.md` (must be `check: pass`)
- Reference: `agents/workflows/remote-car.md` sections 4 and 5
- Reference: `agents/workflows/deploy-to-car.md` "Known traps"
- Reference: `agents/workflows/power.md`, only if the car lost power since the last run

Do NOT load: `build.md` (that is for images on a PC), `vesc-firmware.md`.

## Process

1. Apply the plan: `git pull` in the car's checkout, then the edits to its `watod-config.local.sh`.
   Say what changed.
2. Rebuild only the modules whose source or Dockerfile changed, one at a time, detached with a log
   (`remote-car.md` section 5): `./watod -m <module> build`.
3. Start everything with `./watod up`, or recreate one module with
   `./watod up -d --no-deps <module>_bringup`. Without `-d` it runs attached and the container
   stops when the command ends.
4. Run `./watod contract` on the car.

## Output: `02_bringup.md`

```markdown
check: pass | fail: <topics missing or under rate>
- Built: <modules | none>. Started: <services>
- Contract: <PASS | each failing topic and its rate>
```

## Check

`./watod contract` passes, with `/hal/localization/odom` at 40 Hz or more. A fail stops the run:
fix it and repeat this stage. Don't drive on a failing contract.

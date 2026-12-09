# 04_drive_check: see it on the map, then commit

One job: the human confirms the raceline sits on the map before any car drives it. Then commit it.

## Inputs

- Working: `03_export.md` (`check: pass`), the default direction from `02_review.md`
- Reference: `agents/workflows/raceline.md` "The whole job" step 4
- Reference: `agents/workflows/git.md` "Branch, commit, push"

Do NOT load: car workflows. This check runs in the sim or with the car's stack up, and driving
it on the car is a `car-session`.

## Process

1. Set `TRACK=<track>` and `DIRECTION=<ccw|cw>` in `watod-config.local.sh`, and bring the stack up
   (sim, or the car with the human).
2. Ask the human to check in Foxglove: `/global_planner/path` lies on `/map`, and
   `/global_planner/edges` sit inside the walls, in both directions.
3. After they confirm, commit only the exported files here, on a branch. Generator changes are
   committed in its own repo, from inside its folder.

## Output: `04_drive_check.md`

```markdown
check: waiting: the human checks Foxglove
- Checked in: sim | car, directions: ccw, cw
- Committed: <sha on branch> here; generator: <sha | no changes>
```

## Check

The human confirms both directions in Foxglove. Then write the commits and set `check: pass`.

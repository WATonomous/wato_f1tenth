# 03_export: write the racelines into race_tracks

One job: export the approved run into the stack, and nothing else.

## Inputs

- Working: `02_review.md` (`check: pass`, decision export, and the default direction)
- Reference: `agents/workflows/raceline.md` "The whole job" step 3

Do NOT load: anything about building or reading a run.

## Process

1. In the generator's folder:
   `python make_raceline.py <track> --export --default-direction <ccw|cw>`.
2. In this repo: `git status --short src/world_modeling/race_tracks/tracks/<track>/`.

## Output: `03_export.md`

```markdown
check: pass | fail: <a file changed that the export does not write>
- Command: .. (exit <code>)
- Changed: <files from git status>
```

## Check

`git status` shows only files the export writes: `raceline_{ccw,cw}.csv`,
`raceline_mppi_{ccw,cw}.csv`, `raceline.csv`, `raceline_mppi.csv` and `track_info.yaml`.
`map.pgm` must not change.

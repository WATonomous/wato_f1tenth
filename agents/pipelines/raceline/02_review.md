# 02_review: the human looks at the reports and decides

One job: put the reports in front of the human and record their decision.

## Inputs

- Working: `01_build.md` (`check: pass`, or a fail the human wants to look at anyway)
- Working: the three report images it lists
- Reference: `agents/workflows/raceline.md` "More room from the walls at speed", only if the
  human asks about the margin

Do NOT load: the solver summaries (`summary_<dir>.json`) unless a direction failed.

## Process

1. Show the human the three reports and the table, and point out anything odd: a line that hugs
   a wall, very different lap times between directions, the start point.
2. Record the decision: export as it is, or change something and go back to `01_build.md`
   (widen spots in the editor, change `track.edge_margin_m` in `params/wato_car.yaml`, or move the
   start point).

## Output: `02_review.md`

```markdown
check: waiting: the human's decision
- Decision: export | rebuild after <change>
- Default direction: ccw | cw (written as raceline.csv)
- Notes: ..
```

## Check

The human decides. A rebuild starts again at `01_build.md`: overwrite it, and note the change here.

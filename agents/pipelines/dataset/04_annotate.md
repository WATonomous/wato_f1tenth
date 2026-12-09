# 04_annotate: auto-labelled on WATcloud, reviewed in CVAT

One job: detection boxes and drivable-area masks for the session, each with its provenance record,
checked by people.

## Inputs

- Working: `03_extract.md` (must be `check: pass`)
- Reference: `agents/workflows/ml-data.md` steps 5 and 6, the farm's `docs/reviewer-guide.md`
  (the CVAT round trip)
- Reference: the farm's `docs/data-standard.md` sections 8 to 10 (labels, masks, provenance)

Do NOT load: training code, `watcloud.md` in full (the job is its own `watcloud-job` run).

## Process

1. `farm job label <session_id>` shows the job and whether SLURM would take it. Submitting it
   (`--submit`) is a `watcloud-job` run, and asks first. Record that run's ID and the job's.
2. When the job ends, `farm job pull <run>` brings the run to `data/autolabel/<run>/`.
3. `farm cvat export <session_id> --run <run>` writes `data/cvat/<export>/`. The human sets up
   the CVAT task as the reviewer guide says. The reviewers are people: list who reviews what.
4. For each reviewer's export: `farm cvat import <export> <zip> --by <their GitHub username>
   --dry-run`, show the human the summary, then the same without `--dry-run`. Fix what it lists
   as `skipped` in CVAT and import again.
5. `farm validate data/datasets/<session_id>`.

## Output: `04_annotate.md`

```markdown
check: waiting: the reviewers finish | pass | fail: <farm validate: errors>
- Auto-label: watcloud-job run <id>, job <slurm id>, run <run>, pulled
- CVAT: data/cvat/<export>; reviewers: <GitHub user: samples>
- Imported: <n> reviewed, <n> corrected, <n> excluded; skipped: <n, why>
- farm validate: 0 errors
```

## Check

The reviewers say they are done, every import is in, and `farm validate` reports no errors. Then
`check: pass`. The session is ready for training.

# dataset: from a drive on the car to a labelled dataset session

One run is one recording session: `runs/dataset/<session_id>/`, with the session ID from the farm's
Data Standard (`<YYYYMMDD>_<location>_r<NN>`). The recording happens on the car; everything after
it happens in the model farm in `tools/` (its own repo, conda environment and rules).

| Stage | Job | Check |
| --- | --- | --- |
| `01_record.md` | record the bag in data mode, named as the session | colour + aligned depth in the bag |
| `02_copy.md` | copy the bag unchanged into the farm | checksums match |
| `03_extract.md` | `farm extract` into a dataset session | `farm validate` passes |
| `04_annotate.md` | auto-label on WATcloud, review in CVAT | `farm validate` + the reviewers |

Reference for every stage: `agents/workflows/ml-data.md` "Rules", and the farm's
`docs/data-standard.md` (it wins over anything here). Training is not part of this run.

At every stage:

- **Never commit data, models or checkpoints**, in either repo. Never move, rename or edit dataset
  files once written; sample IDs are permanent.
- **Commits to the farm** go in its repo, from inside its folder.
- **GPU work is a `watcloud-job` run:** ask before submitting anything.

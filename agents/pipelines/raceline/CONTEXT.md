# raceline: from a map to racelines the car has driven

One run is one track, both directions: `runs/raceline/<date>-<track>/`. The generator is its own
repo in `tools/wato_f1tenth_raceline_generator/`. This repo keeps only the exported files in
`src/world_modeling/race_tracks/tracks/<track>/`.

| Stage | Job | Check |
| --- | --- | --- |
| `01_build.md` | optimize both directions and write the reports | `make_raceline.py`'s exit code and table |
| `02_review.md` | the human looks at the reports and decides | the human |
| `03_export.md` | write the files into `race_tracks` | `git status` shows only generated files |
| `04_drive_check.md` | see it on the map in Foxglove, then commit | the human |

Reference for every stage: `agents/workflows/raceline.md` "Rules". The human draws the track's
edges, never an agent. Generated files are never edited by hand.

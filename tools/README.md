# tools

Standalone repos used alongside the stack. They are cloned here by `watod`, git-ignored in this
repo, and follow a branch, their default one unless noted (no pinned commit):

| Folder | Repo | What it is |
| --- | --- | --- |
| `wato_f1tenth_raceline_generator/` | [WATonomous/wato_f1tenth_raceline_generator](https://github.com/WATonomous/wato_f1tenth_raceline_generator) | Turns a track map into a raceline (`race_tracks/tracks/<name>/raceline.csv`) |
| `wato_f1tenth_model_farm/` | [WATonomous/wato_f1tenth_model_farm](https://github.com/WATonomous/wato_f1tenth_model_farm) | Model farm: the Data Standard, auto-labelling and model training (conda env, WATcloud jobs). Renamed from `wato_f1tenth_model_fram` |
| `wato_asd_tooling/` | [WATonomous/wato_asd_tooling](https://github.com/WATonomous/wato_asd_tooling), branch `v2` | Official WATcloud sessions (`./asd-dev`). Not set up by cloning: see `agents/workflows/setup.md` |

```bash
./watod tools          # clone the missing ones, pull the rest to the latest of their branch
./watod tools status   # branch, commit, and how far behind each one is
```

A repo on another branch or with uncommitted changes is only fetched, never pulled, so your work
in it is safe. Commit and push changes from inside its own folder; this repo does not track them.
To add a repo, add a line to `REPOS` in `watod_scripts/watod-tools.sh`.

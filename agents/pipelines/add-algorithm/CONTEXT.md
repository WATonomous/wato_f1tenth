# add-algorithm: a new controller or local planner, from template to sim lap

One run is one controller or one local planner: `runs/add-algorithm/<date>-<name>/`. The human
writes the algorithm; the templates and this pipeline do the wiring. Driving it on the car is a
`car-session` afterwards.

| Stage | Job | Check |
| --- | --- | --- |
| `01_plan.md` | kind, names, language, extra inputs, tunables | the human confirms |
| `02_scaffold.md` | copy the template, rename, register in `action_bringup` | registry test passes |
| `03_implement.md` | the algorithm and its tests | the package's tests pass |
| `04_sim_check.md` | select it in the sim and watch it | the human sees it lap |
| `05_handback.md` | files, name, parameters, what the car run must show | the human |

The kind decides the reference for every stage: `agents/workflows/add-controller.md` for a
controller; "How selection works" there, then `add-local-planner.md`, for a local planner.
A node that is neither uses `add-a-node.md` (not a pipeline).

At every stage:

- **Rule 14:** never edit `action.launch.yaml`. A controller publishes only `/hal/drive/autonomy`; a
  local planner publishes only under `/local_planner/`.
- **Rule 3:** neutral defaults in code, real values in `config/car/` and `config/sim/` YAML.
- **Rules 1 and 11:** build and test only inside the dev container; ask before every `./watod` or
  `docker` command, unless `agents/local.md` grants it.

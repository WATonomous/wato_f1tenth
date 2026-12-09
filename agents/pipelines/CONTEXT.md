# Pipelines: repeatable jobs, one checked stage at a time

A pipeline is a job we repeat, split into numbered stages. Each stage is one short contract: what
to read, what to do, what to write, and one check. The method is ICM (Interpretable Context
Methodology, <https://github.com/RinDig/icm-architect>), cut down to what this repo needs.

| Pipeline | One run is | Skill |
| --- | --- | --- |
| `car-session/` | one sitting at the car: check, bring up, drive, analyse, wrap up | `car-session` |
| `pr-review/` | one review round of one PR | `review-pr` |
| `raceline/` | one track, both directions, from map to a driven check | `raceline` |
| `legacy-branch/` | one old-layout branch, replayed with its authors onto `port/<branch>` | `update-legacy-branch` |
| `add-algorithm/` | one controller or local planner, from template to a sim lap | `add-controller`, `add-local-planner` |
| `vesc-tune/` | one tuning sitting: backup, one change and one test at a time, wrap-up | `vesc-firmware` |
| `dataset/` | one recording session, from the car to a labelled dataset in the farm | `ml-data` |
| `watcloud-job/` | one job or session on WATcloud, from a look at what is free to nothing left running | `watcloud` |

## How a run works

1. **Find or start the run.** `ls runs/<pipeline>/`. A run is a folder `runs/<pipeline>/<id>/`
   (git-ignored), where `<id>` is the date and a slug (`2026-12-03-cuvslam`) or, for a review,
   `pr<NN>-r<round>`.
2. **Read the status from disk.** `head -n1 runs/<pipeline>/<id>/*.md`. Each stage writes one file
   named like its contract (`01_preflight.md`). The first line is the check:
   `check: pass`, `check: fail: <why>` or `check: waiting: <who or what>`.
3. **Do the first stage that has not passed.** Read its contract and its Inputs, nothing else. Each
   contract also lists what not to load.
4. **Stop at the check.** `fail` or `waiting` ends the run there: tell the human, don't skip ahead.
   Only the person named in a check can pass it. Write `check: pass` when they say so.
5. **The files are the handoff.** If the human edits a stage's file, the next stage reads it as edited.

The hard rules hold at every stage (`AGENTS.md`), and no stage lifts one. Asking first (rules 1
and 16) is lifted only by the human's `agents/local.md`.

## Changing a pipeline

- Keep one job per stage. Split a contract that grows past about 40 lines, and fold a stage nobody
  ever edits or checks.
- Contracts point at the workflow docs for detail and never copy them: one home per fact.
- When a stage settles into a script, name the command in the contract. When a check never fails,
  make it a script.
- Two deliberate departures from ICM: a stage is one file, not a folder, because its output goes
  to the git-ignored `runs/` and not next to the contract; and the output's shape is shown in the
  contract instead of in a separate template, so each stage stays one file.

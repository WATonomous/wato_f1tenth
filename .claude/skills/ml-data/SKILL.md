---
name: ml-data
description: Work on perception data and models with the model farm in tools/ (recording bags on the car, extracting RGB/depth samples, annotation, detection or segmentation training, predictions) following its Data Standard. Use when asked about datasets, labeling, annotation, bag extraction, training a detection or segmentation model, or the model farm (model framework).
---

# Data annotation and model training

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/workflows/ml-data.md` (where things are, and the rules).
3. To turn a drive into a labelled dataset: read `agents/pipelines/CONTEXT.md`, then
   `agents/pipelines/dataset/CONTEXT.md`. `ls runs/dataset/`: resume the session's run, or start a
   new one. Do the first stage that has not passed, reading only its contract and its Inputs.
4. Run `./watod tools status`; if the farm is missing or behind, `./watod tools`. Read the farm's
   `docs/data-standard.md` before writing any extraction, labelling, validation or training code.
5. The farm has its own conda environment and `AGENTS.md`: follow them for anything else (training,
   predictions). GPU work is a `watcloud-job` run. Never commit data, models or checkpoints.

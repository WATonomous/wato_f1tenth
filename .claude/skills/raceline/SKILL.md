---
name: raceline
description: Make, regenerate or fix a track's racelines (both driving directions) with the raceline generator in tools/, export them to race_tracks, tune the car profile or the edge margin, or plan grip/friction measurements. Use when asked about racelines, the raceline generator, the track editor, driving direction, track margins, or adding a track.
---

# Make or fix a raceline

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/raceline/CONTEXT.md`.
3. `ls runs/raceline/`: resume the track's run, or start a new one. Do the first stage that has not
   passed, reading only its contract and its Inputs.
4. For a question that is not a run (the car profile, the margin, measuring grip), read
   `agents/workflows/raceline.md` instead.
5. Never draw or invent track edges, and show the human the reports before exporting.

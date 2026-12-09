---
name: add-local-planner
description: Add a swappable local planner to the F1TENTH action module (selected with LOCAL_PLANNER=<name>), so the human only writes the planning algorithm. Use when asked to add, write, port or plug in a local planner, an overtaking or obstacle-avoidance planner, or a frenet planner.
---

# Add a local planner

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/add-algorithm/CONTEXT.md`. The kind
   is a local planner: its reference is "How selection works" in `agents/workflows/add-controller.md`,
   then `agents/workflows/add-local-planner.md`.
3. `ls runs/add-algorithm/`: resume the planner's run, or start a new one. Do the first stage that
   has not passed, reading only its contract and its Inputs.
4. Start from `agents/templates/local_planner/`; don't write the wiring from scratch. A legacy
   planner that already publishes the old topics keeps its node: rename the topics in its YAML.
5. For a question about the interface (not a new planner), read the workflow instead.

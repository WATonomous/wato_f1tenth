---
name: add-controller
description: Add a swappable controller to the F1TENTH action module (selected with CONTROLLER=<name>), so the human only writes the control law. Use when asked to add, write, port or plug in a controller or control algorithm (Stanley, MPC, LQR, pure pursuit variants).
---

# Add a controller

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/add-algorithm/CONTEXT.md`. The kind
   is a controller: its reference is `agents/workflows/add-controller.md`.
3. `ls runs/add-algorithm/`: resume the controller's run, or start a new one. Do the first stage
   that has not passed, reading only its contract and its Inputs.
4. Start from `agents/templates/controller/`; don't write the wiring from scratch. If the human
   already has the algorithm, move it into `compute()` and leave the node alone.
5. For a question about the interface or selection (not a new controller), read the workflow instead.

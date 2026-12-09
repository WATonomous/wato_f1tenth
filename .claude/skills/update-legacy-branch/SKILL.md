---
name: update-legacy-branch
description: Bring the work on an old-layout F1TENTH branch (src/robot/..., Humble, pre-/hal topic names) onto the new layout, keeping every commit credited to its original author. Use when asked to update, port, rebase, revive or bring over an old or legacy branch, or a teammate's branch from before the migration.
---

# Update a legacy branch

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context. Rule 15 (authorship) has no
   exception except the owner/admin check in `agents/workflows/update-legacy-branch.md`.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/legacy-branch/CONTEXT.md`.
3. `ls runs/legacy-branch/`: resume the branch's run, or start a new one. Do the first stage that
   has not passed, reading only its contract and its Inputs.
4. Show the human the whole triage report, and don't branch or replay until every decision in it
   is answered. Never push, and never touch the old branch.

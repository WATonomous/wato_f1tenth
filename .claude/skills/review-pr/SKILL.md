---
name: review-pr
description: Review a pull request on this repo in rounds. Covers scoping it, running the tests that can run here, drafting the findings as the exact comments to post, and posting only what the human approved. Use when asked to review, re-review or check a PR (by number or title), to say whether a PR is ready to merge, or to post review comments.
---

# Review a PR

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/pr-review/CONTEXT.md`.
3. `ls runs/pr-review/`: if the PR has a round already and has new commits, start the next round.
   Do the first stage that has not passed, reading only its contract and its Inputs.
4. Never post, approve or merge before the human says so (`03_review.md`'s check).

# 02_test: run the planned checks

One job: run the approved test plan against the PR's code without touching the human's checkout.

## Inputs

- Working: `01_scope.md` (must be `check: pass`), the test plan in it
- Reference: `agents/workflows/build-and-test.md` "Tests" (it covers lint too)

Do NOT load: `build.md`, car workflows.

## Process

1. Check the PR out in its own worktree: `git worktree add ../<repo>-pr<NN> pr-<NN>` (the branch
   `01_scope.md` fetched). Copy `watod-config.local.sh` in if the tests need it.
2. Run each planned command from the worktree. Record the exit code and the lines that matter.
3. Remove the worktree: `git worktree remove ../<repo>-pr<NN>`. Keep the `pr-<NN>` branch until
   the PR is closed: the next round fetches into it, which git refuses while a worktree has it out.

## Output: `02_test.md`

```markdown
check: pass | fail: <a planned command could not run, and why>
| Command | Result | What it showed |
| --- | --- | --- |
```

## Check

Every planned command ran and its result is in the table. A failing test is a finding for
`03_review.md`, not a fail here. Only a command that could not run is a fail.

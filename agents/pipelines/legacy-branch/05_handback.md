# 05_handback: tell the human what happened, and hand over the branch

One job: give the human everything they need to push `port/<branch>` and open the PR.

## Inputs

- Working: every earlier stage file in the run (all `check: pass`)
- Reference: `agents/workflows/update-legacy-branch.md` step 6

Do NOT load: the old branch, the workflows behind `03_adapt.md`.

## Process

1. Collect from the stage files: ported commits and authors, what was dropped and why (junk, old
   infra, replaced packages, skipped commits), the decisions made, and what still needs a sim or
   car run.
2. Write the PR text the human can paste, with no agent credit (rule 12).
3. Give the push and PR commands. The human runs them; never push.

## Output: `05_handback.md`

```markdown
check: waiting: the human pushes port/<branch> and opens the PR
- Ported: <n> commits by <authors>; adapted: <n> commits
- Dropped: <what: why>
- Decisions: <from 01_triage.md>
- Still needs: <sim | car run: what to look for>
- PR text: ..
- Commands: git push -u origin port/<branch>; gh pr create --base main ..
```

## Check

The human pushes and opens the PR (or says they won't). Write the PR link, then `check: pass`.

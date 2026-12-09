# 02_replay: replay the commits onto port/<branch>

One job: put the branch's commits on the new layout, each still credited to the person who wrote it.

## Inputs

- Working: `01_triage.md` (must be `check: pass`): the replay command and the decisions
- Reference: `agents/workflows/update-legacy-branch.md` steps 2 and 3

Do NOT load: the Jazzy and registering workflows (that is `03_adapt.md`), `git.md`'s history
rewriting (never used on ported commits).

## Process

1. Ask, then `git switch -c port/<branch> main`. The replay refuses any branch not named `port/...`.
2. Run the replay with `--dry-run` and show the human the path list. Then ask, and run it for real.
3. On a conflict: keep the new layout's code and add the old commit's intent on top; never take the
   old file wholesale. `git add`, `git am --continue`, run the same command again.
4. If a commit can't apply sensibly, ask before `git am --skip`, and record it with the reason.
5. Compare authors: `git log --format='%an <%ae>' main..HEAD | sort | uniq -c` against the
   triage's Authors, and check every commit has `Ported-from:` and `Co-authored-by:` trailers.

## Output: `02_replay.md`

```markdown
check: pass | fail: <an author or trailer doesn't match> | waiting: the human on a skip
- Branch: port/<branch> @ <sha>, <n> commits replayed, <n> skipped
- Authors: <name: n> (matches the triage: yes | no: ..)
- Conflicts: <commit: file: how it was resolved>
- Skipped: <commit: why, the human's OK>
```

## Check

Every replayed commit's author is in the triage's Authors, every commit has both trailers, and every
skip has the human's OK. Then `check: pass`.

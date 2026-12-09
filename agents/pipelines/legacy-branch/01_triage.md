# 01_triage: what is on the branch, and the human's decisions

One job: know every commit, package and old name on the branch, and have the human decide what the
scripts can't, before anything is written.

## Inputs

- From the human: the old branch's name
- Reference: `agents/workflows/update-legacy-branch.md` step 1 and "What the scripts can't know"

Do NOT load: `port-to-jazzy.md`, `add-controller.md`, `add-local-planner.md` (they belong to
`03_adapt.md`), the old branch's files one by one.

## Process

1. `git fetch origin`, then from `main`: `python3 agents/scripts/legacy_triage.py origin/<branch>`.
2. Show the human the whole report, not a summary.
3. Ask every item under "Decisions", and every "probably" or "Confirm" match. Write each answer
   down next to its question.
4. Turn the answers into the replay's `--map OLD=NEW` list.

## Output: `01_triage.md`

```markdown
check: waiting: the human answers every decision
- Branch: origin/<branch> @ <sha>, <n> own commits; target: main @ <sha>
- Authors: <name <email>: n commits, packages>
- Packages: <old path -> new path | dropped: why>
- Old names: <old topic -> /hal/...> (from contract.yaml `legacy:`)
- Decisions: <question -> the human's answer>
- Replay: python3 agents/scripts/legacy_replay.py origin/<branch> --map .. --map ..
```

## Check

Every decision has the human's answer and every "Confirm" match is confirmed. Then set the first
line to `check: pass`.

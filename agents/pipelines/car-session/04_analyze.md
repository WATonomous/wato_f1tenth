# 04_analyze: explain a drive from its bag

One job: answer the human's question about one drive with numbers from its bag, and propose at
most one change.

## Inputs

- Working: the drive's row in `03_drive.md`, and its bag on the car (`bags/<name>/`)
- Reference: the YAML and README of whatever the question is about (the controller, the
  particle filter, `vesc.yaml`)
- Reference: `agents/workflows/power.md` and `./watod blackbox`, only for a power cut

Do NOT load: other bags, or earlier runs' analyses unless the human points at one.

## Process

1. Analyse on the car with its host Python, piping the script over SSH so nothing is left on the
   car: `ssh <host> 'cd <checkout> && python3 - bags/<name>' < script.py`. The car's host Python
   has no `mcap`: `agents/scripts/bags/` reads bags with plain Python + numpy. Leave the bag on the car unless the human asks for it.
2. Answer with numbers and times from the bag (speed, steering, cross-track error, topic rates,
   gaps), not with guesses.
3. Propose at most one change: the file, the key, old -> new, and why. Name the `values/` copy that
   reverts it.
4. If you would write the same script a second time, propose adding it under `agents/scripts/`.

## Output: `04_analyze.md`, one section per question

```markdown
check: waiting: the human approves the change for drive <n+1>

## Drive <n>: <the human's question>
- Found: <numbers, times>
- Proposed: <file> <key> <old> -> <new>, because .. (revert: values/<n>/<file>)
```

## Check

The human approves, edits or rejects the proposal. Only an approved change goes into the next
drive (`03_drive.md` step 2).

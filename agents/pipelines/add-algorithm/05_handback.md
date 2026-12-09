# 05_handback: what was added, and what the car run must show

One job: hand the human the files, the name and the parameters, and what the first car run is for.

## Inputs

- Working: every earlier stage file in the run (all `check: pass`)
- Reference: `agents/workflows/git.md` "Branch, commit, push"

Do NOT load: the package's source (the stage files list it), car workflows.

## Process

1. List the files created and changed, the selection name, and each tunable with its YAML file.
2. Write what the first car run must look for, from the sim check: where it went wide, the speed it
   was tested at. That run is a `car-session`.
3. Ask whether to commit. If yes, commit on a branch with the human's identity and no agent credit
   (rule 12). Never push without asking.

## Output: `05_handback.md`

```markdown
check: waiting: the human
- Files: <list>
- Select with: CONTROLLER=<name> | LOCAL_PLANNER=<name>
- Parameters: <param: config/car/<pkg>.yaml, config/sim/<pkg>.yaml>
- First car run: <what to watch, starting speed>
- Committed: <sha on branch | not yet>
```

## Check

The human has the hand-back and says done. Then `check: pass`.

# 03_implement: the algorithm and its tests

One job: the algorithm in `compute()` (controller) or `plan()` (planner), tested with real cases.

## Inputs

- Working: `01_plan.md` (tunables), `02_scaffold.md` (must be `check: pass`)
- From the human: the algorithm, or their OK for the agent to write or move it
- Reference: the kind's workflow, checklist steps 4 to 6, and its interface section

Do NOT load: the node's wiring beyond the parameter declarations (the template owns it), sim or
car workflows.

## Process

1. Put the algorithm in `compute()` / `plan()`. For a port, move the existing code in and keep its
   behaviour; don't rewrite it.
2. Each tunable goes in `Params`, in the node's declarations (C++ only) and in both YAML files.
3. Replace the template test's `TODO` with real cases. A controller: on the path, off to one side,
   no path, dead man released. A planner: an empty track, an obstacle on the raceline.
4. Ask, then build and run the package's tests and `./watod test action action_bringup`.

## Output: `03_implement.md`

```markdown
check: pass | fail: <test: what failed>
- Algorithm: <written by the human | moved from <where> | written by the agent with the human's OK>
- Tunables: <param: default in code, car, sim>
- Tests: <case: pass>
```

## Check

The package's tests pass with no `TODO` case left, and the registry test still passes. Then
`check: pass`.

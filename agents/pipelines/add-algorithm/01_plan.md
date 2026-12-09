# 01_plan: what is being added, and its names

One job: agree the kind, the names and the interface before any file is copied.

## Inputs

- From the human: what the algorithm does, and its code if it already exists
- Reference: the kind's workflow, its interface section and checklist step 1
  (`add-controller.md` "Controller interface", or `add-local-planner.md` "Local planner interface")

Do NOT load: the templates' source (that is `02_scaffold.md`), other algorithms' packages beyond a
check that the name is free.

## Process

1. Ask, if not given: controller or local planner, C++ or Python, new or ported, and any input
   beyond the interface (the scan, for example).
2. Pick the package `<pkg>` and the selection name `<name>`. Check `src/action/` and
   `action_bringup/launch/{controllers,local_planners}/` that both are free.
3. List the tunables with a value for the car and one for the sim (they may be the same).
4. For a port: say whether the algorithm moves into `compute()` / `plan()`, or its node stays and
   only gets the launch file and YAMLs.

## Output: `01_plan.md`

```markdown
check: waiting: the human confirms the plan
- Kind: controller | local planner; language: C++ | Python; new | port of <where>
- Package: <pkg>; selected with CONTROLLER=<name> | LOCAL_PLANNER=<name>
- Inputs beyond the interface: none | <topic: why>
- Tunables: <param: car value, sim value, unit, what it does>
```

## Check

The human confirms or edits the plan. Then set the first line to `check: pass`.

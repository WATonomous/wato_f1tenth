# 02_scaffold: the template, renamed and registered

One job: a package that builds, is selectable by name, and holds the car stopped (a controller) or
keeps `/local_planner/active` false (a planner) until the algorithm is written.

## Inputs

- Working: `01_plan.md` (must be `check: pass`)
- Reference: the kind's workflow, checklist steps 2 and 3
- Reference: `agents/templates/controller/` or `agents/templates/local_planner/`, the language's
  folder and `bringup/`

Do NOT load: other controllers' or planners' source, `action.launch.yaml` (rule 14: it is not
edited).

## Process

1. Copy the template to `src/action/<pkg>/`. Replace the template's package and class names in
   file contents and in file and directory names; fill in the `TODO` descriptions.
2. Register it: the launch file under `launch/controllers/` or `launch/local_planners/`, the YAML
   as `config/car/<pkg>.yaml` and `config/sim/<pkg>.yaml` with the plan's values, and the
   `<exec_depend>` in `action_bringup/package.xml`.
3. Check nothing of the template's names is left: `git grep -n -i 'my_controller\|my_local_planner'`.
4. Ask, then build the package in the dev container and run `./watod test action action_bringup`.

## Output: `02_scaffold.md`

```markdown
check: pass | fail: <build or registry test: what failed>
- Files: <created and registered>
- Template names left: none
- Build: ok; registry test: <n> passed
```

## Check

The package builds and `action_bringup`'s registry test passes. Then `check: pass`.

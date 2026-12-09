# 04_verify: build and test what was ported

One job: show the ported packages build, pass their tests, and drive in the sim if they drive.

## Inputs

- Working: `03_adapt.md` (must be `check: pass`), the packages and modules it touched
- Reference: `agents/workflows/update-legacy-branch.md` step 5, `build-and-test.md` "Tests"

Do NOT load: `build.md` unless an image must change, car workflows (a car run is a `car-session`).

## Process

1. Ask, then build only the ported packages in the dev container and run
   `./watod test <module> <pkg>...`.
2. If a controller or local planner was registered: `./watod test action action_bringup`.
3. Run `./watod lint --base`.
4. If anything drives the car: ask, then a sim run with it selected. `./watod contract` must pass
   and show no legacy names, and the human watches it lap.

## Output: `04_verify.md`

```markdown
check: pass | fail: <command: what failed> | waiting: the human watches the sim run
| Command | Result | What it showed |
| --- | --- | --- |
- Sim run: <not needed | laps: yes/no, contract: pass/fail>
```

## Check

Every command passed and, if it drives, the human saw it lap in the sim. A failure goes back to
`03_adapt.md` as a new commit, never a rewrite of a ported one. Then `check: pass`.

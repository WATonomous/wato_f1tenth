# 04_sim_check: select it in the sim and watch it

One job: see it run through the real selection path, with the AutoDRIVE simulator.

## Inputs

- Working: `01_plan.md` (the name), `03_implement.md` (must be `check: pass`)
- Reference: the kind's workflow, checklist step 7 (the topics to check and what to watch for)

Do NOT load: `deploy-to-car.md` and other car workflows (the car run is a `car-session`).

## Process

1. Ask the human to open the simulator on the host.
2. Set `CONTROLLER=<name>` (a local planner: `LOCAL_PLANNER=<name>` with `CONTROLLER=pure_pursuit`)
   in `watod-config.local.sh`. Ask, then `./watod build action` and `./watod up`.
3. Check the rate of its output topic with the dead man switch held, and run `./watod contract`.
4. Ask the human to watch it in Foxglove and say what it did. A planner must still lap with nothing
   in the way, and leave the raceline only when it should.
5. Put `watod-config.local.sh` back as it was, if the human wants.

## Output: `04_sim_check.md`

```markdown
check: pass | fail: <contract | rate | it didn't lap: what happened>
- Selected: CONTROLLER=<name> | LOCAL_PLANNER=<name>
- Output rate: <topic: Hz>; contract: pass
- The human saw: <laps, lap time, where it went wide, ..>
```

## Check

`./watod contract` passes, the output topic has its rate, and the human saw it lap. Then
`check: pass`. If it didn't, go back to `03_implement.md`.

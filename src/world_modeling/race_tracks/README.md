# race_tracks

One folder per track. `TRACK=<folder>` in `watod-config.local.sh` picks the track for the whole
stack: the particle filter's map, the global planner's raceline and MPPI's. Default:
`wato_office` on the car, `autodrive` in sim. `watod` stops on a name with no folder here.

`DIRECTION=ccw` or `DIRECTION=cw` picks which way round the car drives (counter-clockwise or
clockwise, as seen in Foxglove with x right and y up), on tracks generated for both directions.
Empty (the default) uses the track's `raceline.csv`, its default direction.

```text
tracks/<name>/
  map.yaml, map.pgm        map_server map for localization (image: map.pgm); the original map, not the drawn track
  raceline.csv             the raceline the global planner publishes (the default direction)
  raceline_ccw.csv         counter-clockwise (DIRECTION=ccw)      } written by the raceline generator
  raceline_cw.csv          clockwise (DIRECTION=cw)               } (make_raceline.py --export)
  raceline_mppi*.csv       optional: MPPI's own format, same naming; only tracks with one can run CONTROLLER=mppi
  recon_lanes.csv          optional: inner edge, centre and outer edge lanes for filming the track (agents/workflows/recon-lanes.md)
  track_info.yaml          generated tracks: default direction, lap time and top speed per direction, car profile
```

| Track | Where | Default direction | Raceline from |
| --- | --- | --- | --- |
| `wato_office` | WATO office loop (car default) | counter-clockwise | the office MPPI raceline |
| `e7_fifth_v3` | E7 fifth floor | counter-clockwise | raceline generator, both directions (drawn edges, `track_info.yaml`), floor friction `mue` 0.30 (the car profile's estimate) |
| `e7_fifth_v3-mu0475` | E7 fifth floor (same map) | counter-clockwise | `mue` 0.475 (4.66 m/s^2), the grip the car laps at: 20.95 s laps on 2026-12-15. The other friction experiments (`-mu035` to `-mu050`, `-fixed`, `-refined-mu044`) were removed before the merge to `main`; they are in the git history of `localization-fix` |
| `e7_fifth_v3-mu0475-hairpin` | E7 fifth floor (same map) | counter-clockwise only | `e7_fifth_v3-mu0475` with only the hairpin re-solved (`refine_raceline.py`, `follow` option): hairpin at 2.5 m/s instead of 1.1, the rest within 5 cm. 20.60 s lap on 2026-12-15. The car's track |
| `e7_fifth_big` | E7 fifth floor, open area (same map since October) | clockwise only | raceline generator: edges drawn from a 1.7 m wide centre line on 2026-12-15, whole lap re-solved with `refine_raceline.py` at `mue` 0.475 and 1.4 m minimum radius. 68 m, 17.7 s planned, 7.4 m/s top. Not driven yet |
| `pse_fifth_floor_variation_1` | PSE fifth floor, the T of hallways and the big room (slam_toolbox map, 2026-12-18) | counter-clockwise only | raceline generator: first layout drawn on 2026-12-18, whole lap re-solved with `refine_raceline.py` at `mue` 0.475 with the car's measured steering (`steer_model`: 0.324 m x curvature + 0.05 rad per m/s^2 of sideways accel, within 0.30 rad), edge margin 0.10 m when slow. 111 m, 29.1 s planned, 10 m/s top, 0.85 m/s in the tightest bends. The first line (fixed 1.0 m radius) ran wide and hit on 2026-12-18 |
| `autodrive` | AutoDRIVE sim track (sim default); same geometry as the F1TENTH gym's Porto | clockwise | the sim raceline; edges measured to the map's walls |

## raceline.csv

```text
x_m,y_m,v_mps,dr_m,dl_m
```

One row per waypoint, map frame, a closed loop in the direction of travel. `v_mps` is the target
speed (published in each pose's `position.z`). `dr_m` / `dl_m` are the distances to the right and
left edge of the track we laid out (the edges drawn in the generator's track editor), which need not
be the walls. The global planner publishes them on `/global_planner/reference_track`.

## Adding or regenerating a track

The raceline generator (`tools/wato_f1tenth_raceline_generator`, get it with `./watod tools`) does it
all; see `agents/workflows/raceline.md`.

1. Make the map (`MAPPING=true`, then save it) and copy it in here as `map.yaml` + `map.pgm`.
2. In the generator: draw the track's edges (`python track_editor.py maps/<name>`, only if the map is
   not already one clean ring), then `python make_raceline.py <name> --export`. It optimizes both
   directions with the car profile and writes the files above. `raceline.csv` keeps the track's
   current direction unless `--default-direction` says otherwise.
3. Look at the reports (`outputs/<name>/report_*.png` in the generator), then check in Foxglove
   before driving: `/map` and `/global_planner/path` must line up, inside the walls.

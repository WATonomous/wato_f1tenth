# Drive the reconstruction lanes

For 3D reconstruction (Gaussian splats) the car films the track from three lanes. This drives them for you in
one run: a lap of the inner edge, a 5 s stop, a lap of the centre, a 5 s stop, a lap of the outer edge, then it
stops. Package: `src/action/recon_lanes`.

## 1. Make the lanes (once per track, on any machine)

```bash
python3 src/action/recon_lanes/make_lanes.py <track> --preview /tmp/lanes.png   # about 40 s; numpy, pillow, pyyaml
```

It writes `race_tracks/tracks/<track>/recon_lanes.csv`. The edge lanes sit right on the edges drawn for the
raceline. They move in only where the car can't be: within 0.35 m of a wall on the map, or in a bend tighter
than 1.25 m. So an open track gets its real edges and a walled one gets lanes just off the walls. Look at the
preview (inner blue, centre green, outer red, drawn edges orange). For barriers that are not on the map, use
`--inset 0.35`.

## 2. Drive them

In `watod-config.local.sh`: `TRACK=<track>`, `LOCAL_PLANNER=frenet` (starts the costmap), `REALSENSE_MODE=depth`,
and `action:dev` in `ACTIVE_MODULES`. After a new lane file or a pull, in the action dev container:

```bash
colcon build --packages-up-to action_bringup && source install/setup.bash
ros2 launch action_bringup recon.launch.yaml          # instead of action.launch.yaml, never both
```

1. Put the car on the track facing the way it should drive, and set its pose.
2. Start the recording (`./watod bag record -d`), then hold the dead man. It starts from where it stands.
3. Keep holding it, also through the stops. Letting go stops the car; holding it again carries on.
4. `/recon/status` ends with "all lanes done". Turn the car round and launch again for the other direction.

One direction on PSE takes about 6.5 minutes at 1 m/s. Settings are in `action_bringup/config/<platform>/recon_lanes.yaml`:
speed, pause, and `lanes` (list only one to redo it). The frenet planner steers around things that are not on
the map; `local_planner:=none` turns that off.

## 3. Split the recording

`/recon/status` is in the `car` bag preset. `inner lane start` to `inner lane end` is one full lap on that lane,
and the same for `center` and `outer`; what lies between is moving over and standing still.

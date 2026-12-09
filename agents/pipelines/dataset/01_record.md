# 01_record: a bag in data mode, named as the session

One job: a recording that `farm extract` can turn into aligned pairs, under the session's name.

## Inputs

- From the human: the location and environment (hallway or tube track), the date's run number
- Reference: `agents/workflows/ml-data.md` "From the car to a dataset" steps 1 and 2
- Reference: the farm's `docs/data-standard.md` section 2 (session IDs)

Do NOT load: the farm's extraction or labelling code, `vesc-firmware.md`.

## Process

1. Pick the session ID with the human: `<YYYYMMDD>_<location>_r<NN>`, the next unused run number
   for that date and location (check the farm's `data/recordings/`).
2. The drive itself is a `car-session` run. Its plan sets `REALSENSE=true` and `REALSENSE_MODE=data`
   in the car's `watod-config.local.sh` (that picks the `car_data` preset), and it records with
   `./watod bag record -d -o <session_id>` and `./watod bag stop`.
3. On the car: `./watod bag info <session_id>`. `farm extract` needs colour
   (`/camera/camera/color/image_raw/compressed`) and its `camera_info`, plus either aligned depth
   (`/camera/camera/aligned_depth_to_color/image_raw/zstd` and its `camera_info`) or raw depth
   (`/camera/camera/depth/image_rect_raw/zstd`, its `camera_info` and `/tf_static`, which it then
   aligns itself). Data mode records the aligned set.

## Output: `01_record.md`

```markdown
check: pass | fail: <a topic farm extract needs is missing | counts far apart>
- Session: <session_id>; environment: hallway | tube_track
- Bag: <host>:<checkout>/bags/<session_id>, <size>, <duration>
- Colour: <n> msgs; depth: aligned | raw, <n> msgs; camera_info: both; /tf_static: yes | no
- Recorded in: car-session run <id>
```

## Check

Every topic `farm extract` needs is in the bag, and colour and depth have close message counts.
Then `check: pass`.

# 01_build: optimize both directions and write the reports

One job: run the generator for one track and record what it reported.

## Inputs

- From the human: the track (a folder in `src/world_modeling/race_tracks/tracks/`)
- Reference: `tools/wato_f1tenth_raceline_generator/AGENTS.md` "Environment (set it up
  yourself)" and "The one command"
- Reference: `agents/workflows/raceline.md` "Reading a run"

Do NOT load: the generator's source, `raceline-gen.md` (the older repo), "Direction and start
point" unless a direction looks wrong.

## Process

1. Run `./watod tools status`; run `./watod tools` if the generator is missing or behind.
2. Create the conda env if it is missing, in the background:
   `conda env list | grep -q '^wato_raceline ' || tools/wato_f1tenth_raceline_generator/setup_env.sh`.
3. In the generator's folder, run `python make_raceline.py <track>` in the background; it takes minutes.
4. Exit code 2 means the map is not one clean ring. Ask the human to draw the edges
   (`python track_editor.py maps/<track>`, `raceline.md` "The whole job" step 1), then run step 3 again.
5. Copy the final table into the output file, and any `ERROR` or "under the margin" lines.

## Output: `01_build.md`

```markdown
check: pass | fail: <exit code, ERROR line, or n spots under the margin> | waiting: the human draws the edges
- Command: python make_raceline.py <track> (exit <code>), generator @ <sha>
- Reports: tools/wato_f1tenth_raceline_generator/outputs/<name>/report_{ccw,cw,compare}.png
| Direction | Lap (s) | Top speed (m/s) | Min clearance (m) | Under margin |
```

## Check

Pass when the exit code is 0 with no `ERROR`, and no spot is under the margin in either direction.
A fail names the fix from `raceline.md` "Reading a run" (widen a spot, or the edge margin).

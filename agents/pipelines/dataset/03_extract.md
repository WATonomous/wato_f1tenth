# 03_extract: a dataset session that passes validation

One job: paired RGB and depth samples, with `session.json` and `meta/`, written by the farm's own
extractor.

## Inputs

- Working: `01_record.md` (session, environment), `02_copy.md` (must be `check: pass`)
- Reference: `agents/workflows/ml-data.md` step 4, the farm's `src/extractor/README.md`
- Reference: the farm's `docs/data-standard.md` sections 4 to 7 (pairing, images, metadata)

Do NOT load: labelling code, training code, other sessions' data.

## Process

1. In the farm, with its env (`./setup_env.sh --extras extract`, `conda activate model_farm`):
   `farm extract data/recordings/<session_id> --session <session_id> --environment
   <hallway|tube_track> --stride <n> --dry-run`. It pairs and counts, and writes nothing. Show the
   human the counts and agree the stride (`ml-data.md`'s example uses 15).
2. The same command without `--dry-run`.
3. `farm validate data/datasets/<session_id>` (a path under `DATA_DIR`; a bare ID is read as a
   folder in the current directory).
4. Never fix a sample by hand. `farm extract` refuses an existing session, and a folder left by an
   interrupted run: show the human, and delete only on their yes.

## Output: `03_extract.md`

```markdown
check: pass | fail: <farm extract or farm validate: errors>
- Dataset: <DATA_DIR>/datasets/<session_id>, <n> samples, stride <n>
- Pairing (session.json): <rgb_frames> RGB, <paired> paired, <rejected> rejected
- Depth: aligned by realsense_driver | extraction
- farm validate: 0 errors
```

## Check

`farm validate data/datasets/<session_id>` reports no errors. Then `check: pass`.

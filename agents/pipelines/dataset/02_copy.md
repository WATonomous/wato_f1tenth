# 02_copy: the bag in the farm, unchanged

One job: the farm has a byte-for-byte copy of the bag under `data/recordings/<session_id>/`.

## Inputs

- Working: `01_record.md` (must be `check: pass`)
- Reference: `agents/workflows/ml-data.md` "Where things are" and step 3

Do NOT load: the farm's code, the Data Standard beyond section 3 (layout).

## Process

1. `./watod tools status`. If the farm is missing or behind, `./watod tools` (the farm's `main`).
   Never work from a stale checkout: the commands below need its Data Standard 1.3 code.
2. Copy: `rsync -a <host>:<checkout>/bags/<session_id>/ <farm>/data/recordings/<session_id>/`. The
   farm's `DATA_DIR` decides where `data/` is.
3. Compare `cd <bag> && sha256sum * | sort` on both ends.
4. Ask the human whether the bag stays on the car or is deleted there. Delete only on their word.

## Output: `02_copy.md`

```markdown
check: pass | fail: <checksum mismatch>
- Farm: <path> @ <branch> <sha>
- Copied: <farm>/data/recordings/<session_id>, sha256 match
- On the car: kept | deleted (the human's call)
```

## Check

Every file's checksum matches on both ends. Then `check: pass`.

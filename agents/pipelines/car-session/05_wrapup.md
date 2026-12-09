# 05_wrapup: bags safe, values settled, stack state known

One job: end the session so nothing is lost and the next session knows where things stand.

## Inputs

- Working: `03_drive.md` (which bags to keep), `04_analyze.md` (the changes made), `values/`
- Reference: `agents/workflows/git.md` "Branch, commit, push" (commits happen on the developer's
  machine)

Do NOT load: the analyses' scripts, `deploy-to-car.md`.

## Process

1. Copy the kept bags where the human wants them:
   - **USB stick on the car:** the human mounts it (rule 2). Then
     `rsync -a --info=progress2 bags/<name> <mount>/`.
   - **This machine:** `rsync -a <host>:<checkout>/bags/<name> <dest>/`.
2. Verify each copy: run `cd <bag> && sha256sum * | sort` on both ends and compare.
3. Settle the values with the human: keep a change (commit it on the developer's machine, then
   pull on the car) or revert it (copy back from `values/`).
4. When the human is done, run `./watod down` on the car. If they say leave it up, leave it up.
5. Write what is left for next time.

## Output: `05_wrapup.md`

```markdown
check: pass | fail: <checksum mismatch | values not settled>
- Bags: <name> -> <where>, sha256 match
- Values on the car: <known-good | changed: file key value>. Committed: <sha | none>
- Stack: down | left up (the human's call)
- Next time: ..
```

## Check

The checksums match on both ends for every kept bag, and the human confirms the values and the
stack state. The next run's `01_preflight.md` reads this file.

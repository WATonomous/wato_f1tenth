# 03_adapt: make the ported packages fit the new layout

One job: Jazzy, `/hal` names and registration, one concern per commit, each authored by the
package's original author.

## Inputs

- Working: `01_triage.md` (old names, Authors), `02_replay.md` (must be `check: pass`)
- Reference: `agents/workflows/update-legacy-branch.md` step 4 (the commit command)
- Reference, only for what the triage found: `port-to-jazzy.md` (Humble leftovers),
  `add-controller.md` "Porting an existing controller", `add-local-planner.md` "Porting a legacy
  planner", `add-a-node.md` (anything else)

Do NOT load: `sim-to-car.md` in full (the triage's table has the names), workflows for kinds of
package the branch doesn't have.

## Process

1. One concern per commit (a package's Jazzy port, one package's topic renames, one registration),
   committed with `--author` set to that package's main author and the porter's `Co-authored-by`.
2. Rename old topics through YAML parameters, not remaps. Move old `bringup_robot` values into
   `<module>_bringup/config/{car,sim}/` by hand.
3. Redo any fix the branch made to old infra (`docker/`, `modules/`, `watod*`) on the new files.
4. Search the ported packages for every old name in the triage's table: `git grep -n '<old name>'`.
5. Check authorship again as in `02_replay.md` step 5, over `main..HEAD`.

## Output: `03_adapt.md`

```markdown
check: pass | fail: <legacy names left | an author is wrong>
| Commit | Author | Concern |
| --- | --- | --- |
- Old names left: none | <name: file:line, why it stays>
- Infra fixes redone: <none | what, where>
```

## Check

No old name from the triage is left (or each one left has a reason the human accepted), and every
commit since `main` has an original author and the porter as co-author. Then `check: pass`.

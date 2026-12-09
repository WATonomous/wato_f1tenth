# Git: branches, pushing and history without an editor

How an agent branches, commits, pushes and rewrites history here. Most agent shells cannot open an
editor, so `git rebase -i`, `git add -i` and a bare `git commit` hang or fail. Every recipe below
runs without one.

## Branch, commit, push

```bash
git fetch origin
git switch -c <branch> origin/main --no-track    # never commit on main
git add <files>                                   # name the files; not `git add -A`
git commit -m "<package or area>: <what changed>"
git push -u origin <branch>                       # rule 1: ask, unless agents/local.md grants it
gh pr create --base main --title "..." --body "..."
```

- Commit with the human's own identity and no agent credit (`AGENTS.md` rule 12).
- Ported work keeps its original author (rule 15): use `legacy_replay.py`, not the recipes below.
- Never push to `main`. Changes reach `main` through a PR that a human merges.
- Ask before `git push`, unless the human's `agents/local.md` gives standing permission for it
  (`rules.md`, "Standing permissions"). The same goes for committing when the human did not ask.

## Rewrite history without an editor

Only on your own feature branch, and only commits made in this task. Check with
`git log --format='%h %an %s' origin/main..HEAD` first: if another author appears, stop and ask.

```bash
# squash the whole branch into one commit
git reset --soft "$(git merge-base origin/main HEAD)"
git commit -m "<message>"

# fold a fix into an earlier commit
git commit --fixup <sha>
GIT_SEQUENCE_EDITOR=true git rebase -i --autosquash origin/main

# move the branch onto the latest main
git fetch origin && git rebase origin/main

# drop or reorder commits: rebuild the branch by cherry-picking
git switch -c <branch>-tidy origin/main --no-track
git cherry-pick <sha1> <sha2> ...

# continue after fixing a conflict, without the message editor
GIT_EDITOR=true git rebase --continue      # or: git merge --no-edit, git cherry-pick --continue
```

`GIT_SEQUENCE_EDITOR=true` accepts the todo list as git wrote it, so `-i` never opens an editor.
`git reset --soft` keeps the files and the index and only moves the branch, so nothing is lost;
`git reflog` shows the old tip if you need to go back.

## Rewriting a branch that is already pushed

- Prefer not to: add a commit, or merge `origin/main` in, and let the PR squash on merge.
- When the human asks for a rebase or squash of a pushed branch, push it back with
  `git push --force-with-lease origin <branch>`. It refuses if someone else pushed in the
  meantime. Run `git fetch origin` first and read what came in.
- Plain `--force` and `-f` are never used. Never rewrite `main`, a `legacy/*` tag or branch, or a
  branch someone else works on.
- Never delete a remote branch without asking: old branches hold teammates' unmerged work.

## Throwaway files and deleting

- Put scratch files, clones and downloads in a temporary directory outside the repo
  (`mktemp -d`, or your tool's scratch directory), not in the checkout. Then nothing needs
  cleaning up and nothing can be committed by accident.
- Before deleting, look at the target (`ls`, `git status --short --ignored <path>`). Use
  `git clean -n` to preview and say what would go.
- A recursive delete (`rm -r`) needs a yes from the human each time, unless `agents/local.md`
  names the directory. Never delete `watod-config.local.sh`, `agents/local.md`, `bags/`, `maps/`,
  `weights/`, `models/` or `logs/`: they are git-ignored, so git cannot bring them back.
- If a command is refused or a permission prompt is declined, do not rephrase it to get past the
  check (`rm -fr`, `find -delete`, a script that does the same). Say what was refused and hand
  the command to the human.

## What Claude Code enforces

`.claude/settings.json` backs these rules up; it is a backstop, not the rule itself.

| List | Commands | Effect |
| --- | --- | --- |
| `deny` | `sudo`, hardware commands, plain `git push --force` / `-f` | Always blocked |
| `ask` | recursive `rm`, `git clean`, `git reset --hard`, `--force-with-lease`, pushes that name `main`, remote branch deletes, `docker run`, `docker push`, `colcon` / `ros2 launch` / `ros2 run`, `pip install`, `apt` | The human is prompted every time |
| not listed | `git commit`, `git push` of a feature branch, `./watod ...`, `docker compose`, `docker exec` | Prompted by default; a personal allow rule can lift it |

A shared `ask` or `deny` always beats a personal `allow`, so only the "not listed" row can be
lifted. To lift it, copy the rules you want from `.claude/settings.local.example.json` into your
own git-ignored `.claude/settings.local.json`, and write the matching line in `agents/local.md`
so the agent knows it does not have to ask.

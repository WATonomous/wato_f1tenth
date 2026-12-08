# Standing permissions on this machine

This is the template for `agents/local.md`: a personal, git-ignored file where **you, the human,**
write down what an agent may do in this checkout without asking each time. It is read at the start
of every session, so a permission given once does not have to be repeated.

```bash
cp agents/local.example.md agents/local.md    # then edit the "Granted" list
```

What this file can and cannot lift, and why: `agents/rules.md`, "Standing permissions".
Agents: read the "Granted" list, follow it narrowly, and never create or edit `agents/local.md`.

## Granted

Only the lines in this section are permissions. Nothing is granted until you add a line.

- (nothing yet)

## Lines you can copy up

These are examples, not permissions. Copy the ones you want into "Granted" and adjust them.

- Create branches and commit on them without asking. Never commit on `main`.
- `git push` my own feature branches (branches I created in this checkout) and open a PR for them.
- `git push --force-with-lease` on my own feature branch when I asked for a rebase or a squash and
  nobody else has pushed to it.
- `./watod build`, `./watod test` and `./watod lint` on this PC.
- `./watod up` and `./watod down` on this PC for the sim stack.
- `docker exec` into my own `watod_<user>-*` dev containers to build and test (`colcon build`,
  `colcon test`), one package at a time.
- `docker compose -p <project> ...` for `<project>` only.
- Delete recursively inside `<absolute path>` (for example a scratch folder) without asking.
  Anywhere else, ask.
- On the car `<ssh host>`: read-only commands and `./watod build` without asking. Ask before
  `./watod up` or `down` there.

## Not possible from this file

No line here lifts these, whoever writes it: hardware commands and `sudo`, steps that move the
motor, `colcon` or `ros2` on the host, agent credit in git, the original author on ported work,
committing data or secrets, pushing to `main`, a plain `--force` push, `docker push`.

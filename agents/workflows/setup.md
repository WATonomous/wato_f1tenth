# Set up this repo for a person and their agents

Find out what access the person has, connect it, and write it down once, so later agents don't ask
again. Run this when `agents/local-access.md` doesn't exist, or when someone asks to set up the repo.

## Rules

1. **Never ask for, read or store a secret:** passwords, private keys, tokens, Duo codes, webhook URLs.
   Public keys and usernames are fine. Interactive logins are typed by the human.
2. Ask for single facts, not whole files. A **WATcloud profile contains a password hash**, so ask for
   the fields below. If someone pastes one anyway, use only those fields and tell them about the hash.
3. Show an SSH change before writing it. Never edit or delete an existing `Host` entry.
4. The person can skip any part. Don't block the task they came for.

## 1. Ask

Ask all of this in one go; "no" and "not sure" are fine answers.

| Access | Ask | Needed for |
| --- | --- | --- |
| Machine | Linux, Windows or WSL? | `setup-linux.md` or `setup-windows.md` |
| GitHub | In the WATonomous org? SSH key on the account? `gh` logged in? | Cloning, pushing, PRs |
| WATcloud | An account with the compute cluster enabled? Cluster (Linux) username, a registered affiliation (not `[Legacy]`), last active term, disk quota and its expiry | GPU jobs |
| Waterloo network | On campus, or can they use the VPN? | Reaching WATcloud |
| Car | Do they work on it? Which host, user and checkout? | `remote-car.md` |
| Their limits | What may agents do without asking? | Permissions |

## 2. Check

```bash
python3 agents/scripts/access.py keys      # public keys here, to match with their accounts
python3 agents/scripts/access.py check     # github, watcloud, car (read-only, no prompts)
```

## 3. Connect what is missing

- **SSH key:** the human runs `ssh-keygen -t ed25519`. WATcloud keys go in through the
  [profile editor](https://cloud.watonomous.ca/docs/utilities/profile-editor), GitHub keys in their
  account settings, the car's with `ssh-copy-id`.
- **WATcloud:** use the official [`wato_asd_tooling`](https://github.com/WATonomous/wato_asd_tooling). `./watod tools`
  clones it into `tools/` on branch `v2` (its `main` has only the older scripts). Skip setup if `ssh -G asd-dev-login`
  shows a `wato-login` hostname: any clone then works. Otherwise read its `setup.sh` and run it there with the
  person's answers. It tests the login, installs a helper in `~/.asd-dev` on
  the cluster, and adds `asd-dev-login` and `asd-dev-session` to the SSH config (with a backup). By default it
  forwards the SSH agent into sessions, where root on the node could use it; for agents, turn that off:

  ```bash
  cd tools/wato_asd_tooling && ./setup.sh --user <cluster username> --key ~/.ssh/<key> --no-agent-forwarding
  ```

- **Other SSH hosts** (the car, or a plain `watcloud` alias): preview, show the person, then repeat with `--write` (it backs up the config and
  refuses to touch an existing host). Connections are shared for 10 minutes, so agent commands are fast.

  ```bash
  python3 agents/scripts/access.py add-host micro-orin --user <car user> --key ~/.ssh/<key>
  ```

- **First connection:** the human runs `ssh <alias>` once and compares the fingerprint with
  <https://cloud.watonomous.ca/machines>. Never turn host key checking off. A key with a passphrase
  must be in `ssh-agent`, because agents connect with `BatchMode`.
- **No WATcloud account:** the [onboarding form](https://cloud.watonomous.ca/docs/compute-cluster/getting-access),
  approved by their WATcloud contact.
- **VPN:** the human connects; agents never do.

Run the check again, and say plainly what still fails.

## 4. Write it down

`agents/local-access.md` (git-ignored, about 20 lines). Facts and dates only:

```markdown
# This machine (local, never committed)
Set up: <date>. Machine: <os, GPU>.
GitHub: <push | read only | none>
WATcloud: <ok | no account | skipped>, alias <asd-dev-login | watcloud>, account <slurm account>
  ASD tooling: <set up, with or without agent forwarding; path only if not tools/wato_asd_tooling>
  Active until <date>; home quota <size>, expires <date>
Car: <alias and checkout | none>
Agents may: <what they agreed to>. Ask before: <the rest>
Not set up: <what was skipped, so nobody asks again>
```

Warn the person when a date in it is under 45 days away. Outdated facts: run section 2 again.

# Run things on WATcloud

WATcloud is the shared SLURM cluster we use for GPU work (auto-labelling, training). An agent works
from your laptop over SSH, one command at a time. Official docs (read them before trying anything
not covered here): <https://cloud.watonomous.ca/docs/compute-cluster/slurm>, `/user-manual`,
`/quotas`, `/ssh` next to it, and <https://cloud.watonomous.ca/machines>.

Lines marked *(checked)* were run on 2026-12-01. The rest comes from the docs and is untested here.

## Rules

1. **Ask before submitting any job**, with the exact resources and time limit. Looking is fine.
2. **Login nodes are for submitting only** (1 core, 2 GB per user): no installs, training, big copies.
3. **Ask for little and stop early.** `shard`, not a whole `gpu`, unless the job really uses the card.
   Always set `--time`, `--mem` and `--cpus-per-task`. Never leave an interactive job idle.
4. **Cancel only your own jobs**, by ID, after looking at them. Never `scancel -u` or `pkill`.
5. **`/mnt/wato-drive*` is shared.** Never touch another person's folder. Ask before creating ours.
6. No passwords, tokens or webhook URLs in scripts, logs or this repo.

## Use the ASD tooling first

[`wato_asd_tooling`](https://github.com/WATonomous/wato_asd_tooling) is WATonomous' official tool; use it
instead of writing your own session scripts. A session is a SLURM job you can `ssh` into, with Docker.
Read its README. Its setup is in `setup.md`; the machine's `agents/local.md` says where the clone is.

```bash
# all (checked)
./asd-dev status                                    # no session is started by looking
./asd-dev start --name <what> --no-code --time 1:00:00 --cpus-per-task 4 --mem 8G \
  --gres tmpdisk:20480 --docker-state no            # ask first: this submits a job
./asd-dev ssh --name <what> '<command>'
./asd-dev stop --name <what>                        # always, as soon as the work is done
```

For agents:

- **Always pass `--time`.** The default is 6 hours with 4 CPUs and 16 GB, held until `stop` or the limit,
  idle or not. It has no idle watchdog. Report the session as stopped only after `status` is empty.
- Use your own `--name`, so you never stop or reuse the human's default session, and never `stop --all`.
- `--no-code` (don't open VS Code); `--docker-state no` unless images should be saved to the shared drive.
- No GPU by default: add `shard:<MiB>` to `--gres`.
- Don't change the human's `config` defaults.
- Sessions are for setting up, debugging and short runs. **Unattended labelling or training is a batch
  job (section 4)**, which ends by itself.

## 1. Connect *(checked)*

Needs the Waterloo network or VPN, and an SSH alias for `wato-login1.ext.watonomous.ca`: `asd-dev-login`
from the ASD tooling, or your own `watcloud` (used below). Neither yet: `setup.md`.

```bash
ssh -o BatchMode=yes -o ConnectTimeout=10 watcloud true && echo OK
```

| Error | Meaning |
| --- | --- |
| Connection timed out | Not on the VPN: ask the human to connect |
| Permission denied (publickey) | Key or account problem: ask the human, don't work around it |
| `Invalid account` from SLURM | The WATcloud profile has no registered affiliation (docs, SLURM page) |
| `sinfo: command not found` | SLURM is only on the PATH of a login shell: use `bash -lc` as below |

## 2. Look before asking for anything *(checked)*

```bash
ssh watcloud 'bash -lc "watcloud status"'            # nodes up, maintenance
ssh watcloud 'bash -lc "squeue --me; sinfo -N -h -p compute -O NodeList:15,StateLong:10,GresUsed:90"'
ssh watcloud 'bash -lc "getfattr -n ceph.quota \$HOME; getfattr -n ceph.dir.rbytes \$HOME"'
```

In `GresUsed`, `gpu:...:1` is a whole card taken and `shard:...:N(used/total,...)` is MiB per card.
A card held through `gpu` shows `0` shard used but is not free.

| Node | GPU (GRES type) | VRAM each | Driver |
| --- | --- | --- | --- |
| `trpro-slurm2` | 1x `rtx_4090` | 24564 MiB | 580.178.04, CUDA 13.0 *(checked)* |
| `trpro-slurm1` | 4x `rtx_3090` | 24576 MiB | not checked |
| `thor-slurm1` | 2x `rtx_3090` | 24576 MiB | not checked |
| `delta-slurm1` | 2x `rtx_2080_ti` | 11264 MiB | not checked |
| `tr-slurm2` | 1x `gtx_1080` | 8192 MiB | not checked |
| `wato2-slurm1` | 1x `rtx_2080_ti` | 11264 MiB | drained since 2026-06-29 |

## 3. Defaults that bite

| Resource | Default if not asked for | Limit |
| --- | --- | --- |
| Time | 30 min | 1 day on `compute`, 7 days on `compute_dense` |
| Memory | 512 MB per CPU | the node |
| `/tmp` | 100 MB *(checked)* | ask with `tmpdisk:<MiB>`; deleted when the job ends |
| GPU | none | `shard:[type:]<MiB>` or `gpu:[type:]<n>` |

`shard` is **not enforced**: a job that uses more than it asked for can crash someone else's job.
Measure the peak on the laptop first and ask for a bit more than that.

## 4. Run a job

A short check, after the human agrees *(checked; `--immediate` gives up instead of queueing)*:

```bash
ssh watcloud 'bash -lc "srun --immediate=60 --job-name=f1t-check --cpus-per-task=1 --mem=1G \
  --gres=shard:rtx_4090:1024 --time=00:02:00 nvidia-smi"'
```

Real work is a batch job *(checked)*, so a dropped VPN doesn't kill it. `logs/` must exist before
submitting. Long commands in a session: start them with `setsid nohup`, a log in home and an exit marker.

```bash
#!/bin/bash
#SBATCH --job-name=f1t-<what>
#SBATCH --cpus-per-task=4
#SBATCH --mem=16G
#SBATCH --gres=shard:8192,tmpdisk:20480
#SBATCH --time=01:00:00
#SBATCH --output=logs/%j-%x.out
set -euo pipefail
```

```bash
sbatch --test-only job.sh        # checks the request, submits nothing
sbatch job.sh                    # prints the job ID; record it
squeue --me
sacct -X -j <id> --format=JobID,JobName%20,State,ExitCode,Elapsed,NodeList%15
scancel <id>
```

When it ends, report the state and exit code from `sacct`, and check `squeue --me` is empty.

## 5. Storage and software

| Where | For |
| --- | --- |
| `/home` (SSD, shared; docs say 20 GiB, check yours in section 2) | Code, small files. Not datasets or weights |
| `/mnt/wato-drive`, `/mnt/wato-drive2` (HDD) | Datasets, weights, checkpoints |
| `/tmp` in a job (local, fast) | Copy data here at the start of a job, copy results out at the end |

The login shell's umask is `0002`, so new files are readable by everyone: `chmod 700` a folder that
should be private. Compute nodes are Ubuntu 22.04 with internet access *(checked)*, rootless Docker
(`slurm-start-dockerd.sh` first) and Podman. No conda or CUDA: use Miniconda, and PyTorch wheels bring
their own CUDA, which must work with the node's driver (section 2).

The `model_farm` env *(checked)*: Miniconda (conda-forge only) and the farm in home, built by its
`setup_env.sh` in a CPU session, about 7 GB; put `PIP_CACHE_DIR` and `CONDA_PKGS_DIRS` in `/tmp`. Don't run
the farm's tests under `umask 077` (one expects normal file modes). PyTorch 2.15 (CUDA 13.2) works on the
580.178.04 driver. Weights: `/mnt/wato-drive2/<user>/weights` (`chmod 700`), copied with a throttled
`rsync --partial --bwlimit=20m`; a job reads them at about 260 MB/s. Since slices aren't enforced, a job
should cap itself: `torch.cuda.set_per_process_memory_fraction(...)`.
Labelling runs go through the farm's job tool, `farm job label <session>` (shows the job; `--submit` sends
it, after the human agrees), which sets the slice, limits and watchdog.

## Help

Discord `#🌩-watcloud-use`, <https://status.watonomous.ca>.

---
name: watcloud
description: Use the WATcloud SLURM cluster over SSH from this machine (check access, VPN problems, free GPUs, drivers and quotas; submit, watch or cancel jobs; storage and software rules). Use when asked about WATcloud, SLURM, the cluster, sbatch/srun, shard or gpu requests, /mnt/wato-drive, or running labelling or training on a bigger GPU.
---

# Use WATcloud

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. To run something on the cluster (a batch job, a `farm job`, an `asd-dev` session): read
   `agents/pipelines/CONTEXT.md`, then `agents/pipelines/watcloud-job/CONTEXT.md`.
   `ls runs/watcloud-job/`: resume the run, or start a new one. Do the first stage that has not
   passed, reading only its contract and its Inputs.
3. For anything else (access, VPN problems, free GPUs, quotas, storage): read
   `agents/workflows/watcloud.md` and follow it. For what it doesn't cover, read the official docs
   it links before acting. Check access with `python3 agents/scripts/access.py check watcloud`; if
   it fails, ask the human about the VPN or their key.
4. Use the official `./asd-dev` in `tools/wato_asd_tooling` (`./watod tools`); don't reinvent it.
5. Looking is fine. Ask before submitting a job, creating folders on the shared drives, or
   installing anything. For the farm's own jobs, also follow its `AGENTS.md`.
6. When something new is proven to work, mark it *(checked)* in the workflow file; fix what was wrong.

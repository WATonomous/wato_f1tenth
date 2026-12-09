---
name: watcloud
description: Use the WATcloud SLURM cluster over SSH from this machine (check access, VPN problems, free GPUs, drivers and quotas; submit, watch or cancel jobs; storage and software rules). Use when asked about WATcloud, SLURM, the cluster, sbatch/srun, shard or gpu requests, /mnt/wato-drive, or running labelling or training on a bigger GPU.
---

# Use WATcloud

This skill wraps the shared, tool-agnostic workflow. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/workflows/watcloud.md` and follow it. For anything it doesn't cover, read the
   official docs it links before acting.
3. Check access with `python3 agents/scripts/access.py check watcloud` (it finds either SSH alias). If it
   fails, ask the human about the VPN or their key.
4. Use the official `./asd-dev` in `tools/wato_asd_tooling` (`./watod tools`) for sessions; don't reinvent it. Stop what you start.
5. Read-only commands are fine. Ask before submitting a job, creating folders on the shared drives,
   or installing anything.
6. For the farm's own jobs, also follow `tools/wato_f1tenth_model_farm/AGENTS.md`.
7. When something new is proven to work, mark it *(checked)* in the workflow file; fix what was wrong.

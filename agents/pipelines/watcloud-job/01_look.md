# 01_look: access, free resources, what is already running

One job: know the cluster can be reached and what it has free, without asking for anything.

## Inputs

- From the human: what the work is (labelling a session, training, a check)
- Reference: `agents/workflows/watcloud.md` sections 1 and 2

Do NOT load: section 4 (submitting is `02_plan.md`), section 5 unless the work moves data.

## Process

1. `python3 agents/scripts/access.py check watcloud`. If it fails, read the error table in
   section 1 and stop: the VPN or the key is the human's.
2. Run section 2's commands: `watcloud status`, `squeue --me` and the `sinfo` GPU line, and the
   home quota.
3. If a `tools/wato_asd_tooling` checkout exists, `./asd-dev status` there too. A job or session of
   ours already running is reused or stopped, never doubled.

## Output: `01_look.md`

```markdown
check: pass | fail: <timeout: VPN | publickey: key or account>
- Access: <alias> ok
- Nodes: <node: GPU, free shard MiB | taken>; maintenance: none | ..
- Ours running: none | <job id, name, state> | <asd-dev session>
- Home quota: <used> of <limit>
```

## Check

SSH works and the file lists what is free and what of ours is running. Then `check: pass`.

# 02_plan: the tool, the exact request, a dry run

One job: a request the human can approve line by line, checked by SLURM before anything is queued.

## Inputs

- Working: `01_look.md` (must be `check: pass`)
- Reference: `agents/workflows/watcloud.md` "Use the ASD tooling first", sections 3 and 4
- Reference, for the farm's jobs: the farm's `AGENTS.md`

Do NOT load: section 5 unless the job reads or writes datasets or weights.

## Process

1. Pick the tool: `farm job label <session>` for labelling, `./asd-dev` for setting up or
   debugging, your own `sbatch` script for other unattended work.
2. Size it: measure the peak memory on the laptop first. Ask for `shard`, not a whole `gpu`, unless
   the job uses the card. Always `--time`, `--mem`, `--cpus-per-task`; `tmpdisk` if it copies data
   to `/tmp`. A farm job takes them as `--vram`, `--time`, `--cpus`, `--mem` and `--gpu`.
3. Dry run: `sbatch --test-only <script>`, or `farm job` without `--submit` (it prints the job). An
   `asd-dev` session has no dry run: write the exact `start` line with its own `--name`.
4. Show the human the request and why each number.

## Output: `02_plan.md`

```markdown
check: waiting: the human approves the request
- Work: ..; tool: farm job | asd-dev | sbatch <script path>
- Request: --time .. --mem .. --cpus-per-task .. --gres shard:<type>:<MiB>,tmpdisk:<MiB>
- Why: peak <n> MiB measured on <where>; time from <estimate>
- Dry run: <sbatch --test-only output | farm job printout>
- Data: <reads from, writes to>
```

## Check

The human approves the request as written (rule 1, `watcloud.md` rule 1). Then `check: pass`.

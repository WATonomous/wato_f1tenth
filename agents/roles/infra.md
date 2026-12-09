# Infra

For changes to `watod`, `watod_scripts/`, `docker/`, `modules/`, CI, or the agent docs.
Infra files are coupled: changing one usually means changing several. **Ask before running any
build or `up`** (`AGENTS.md` rule 1).

## Files that change together

Adding a module means copying an existing one end to end (the `sim` module is the latest example):

- `docker/<module>.Dockerfile`
- the `_source`, `_deps` and `_bringup` services in `modules/docker-compose.yaml`
- matching entries in `modules/docker-compose.{dep,dev,test,watcloud}.yaml`
- `watod_scripts/watod-setup-env.sh` (`<MODULE>_IMAGE`, `<MODULE>_DEPS_TAG`, `<MODULE>_DEV_TAG`)
- `watod_scripts/watod-prune.sh` (module list for active-tag protection)
- `get_all_modules()` in `watod`
- the module list in `watod_scripts/watod-setup-dev-env.sh`
- the module lists in `.github/templates/` (`check_src_changes`, `docker_context`)
- the module list comment in `watod-config.sh`

Other rules:

- Message packages are copied into `docker/infrastructure.Dockerfile` and added to
  `infrastructure_bringup/package.xml`, so Foxglove and `ros2 bag` can decode them.
- Defaults go in `watod_scripts/watod-setup-env.sh`. `watod-config.sh` only documents them.
- New environment variables for launch files (like `PLATFORM`) are written to `.env` in
  `watod-setup-env.sh` and passed in the bringup's `environment:` in `docker-compose.yaml`.
- f1tenth departs from the template in: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`,
  `ROS_DOMAIN_ID=0`, no Zenoh router, log viewer or topic healthchecker, root-anchored
  `/maps/` etc. in `.gitignore`, and pre-commit excludes for vendored packages.
- Build speed and tag sharing depart from the template too (`workflows/build.md`): `watod` turns off
  provenance attestations (they broke the cache between builds), `template.Dockerfile` copies source
  in `build` (keeping `develop` decoupled from code edits), runs the rosdep scan without `apt-get
  update`, and builds with ccache in a cache mount; `watod-image-tags.sh` shares base images across
  branches (auto-suffixing only on `docker/base/` diffs), content-hashes module `deps`/`dev` tags,
  and uses a floating `:local` deploy tag (or `:local-<COMPOSE_PROJECT_NAME>` when customized);
  compose has no GHCR `cache_from` until step 5, and `.dockerignore` keeps bags and build output out
  of the context. Keep these when merging template updates.

## Template updates

The template is merged in as a git remote, so its updates come in with a plain merge:

```bash
git fetch template
git merge template/main
```

Expect conflicts in the files listed above. Keep the f1tenth departures, and keep
`!.claude/settings.json`, `!.claude/settings.local.example.json` and `!.claude/skills/` in
`.gitignore` (the template ignores `.claude/*`).

## Platform detection (step 3)

`watod` sets `PLATFORM` (car or sim) and `GPU` (nvidia or none):

| Machine | Detected by | Compose overlay |
| --- | --- | --- |
| Jetson | `/etc/nv_tegra_release` exists | `docker-compose.car.yaml` (`runtime: nvidia`, devices; already applied when `PLATFORM=car`) |
| PC with NVIDIA GPU | `nvidia-smi` works and Docker has the `nvidia` runtime | `docker-compose.gpu.yaml` |
| PC without GPU | neither | none |

Keep detection in one function in `watod`, and allow `PLATFORM` / `GPU` overrides in
`watod-config.local.sh`.

## Images

- Base images are built locally with `./watod build-base` (`watod_scripts/watod-build-base.sh`,
  layers in `docker/base/`): Jazzy CPU (amd64 and arm64), x86 CUDA 12.9 + cuDNN + TensorRT 10.16,
  Jetson CUDA 12.8 + cuDNN 9.8 + TensorRT 10.7. GPU modules pick their base per architecture
  with `FROM base_${TARGETARCH}` stages.
- Don't use vendor images as-is (`dustynv/*`, `l4t-jetpack`), and don't pin to JetPack's bundled
  CUDA/TensorRT versions. Rebuild TensorRT engines on the target when versions change.
- Don't build `colcon` workspaces under QEMU. arm64 builds run on the self-hosted Jetson runner (step 5).

## Agent docs

- `AGENTS.md` stays under 200 lines and only indexes; details go in `agents/`.
- `CLAUDE.md` only imports `AGENTS.md` and the human's git-ignored `agents/local.md` (a missing
  import is skipped). `.claude/skills/*` point to `agents/workflows/*` or `agents/pipelines/*` and
  add no rules of their own.
- `agents/pipelines/<name>/` holds a repeatable job as numbered stage contracts (how, and how to
  change one: `agents/pipelines/CONTEXT.md`). Runs write to the git-ignored `runs/`, which
  `.dockerignore` also keeps out of build contexts.
- `.claude/settings.json` is shared, and in Claude Code a `deny` or `ask` rule beats any personal
  `allow`. So `deny` holds only what nobody may do (hardware, `sudo`, plain force push), `ask`
  holds what must prompt every person every time (table in `workflows/git.md`), and commands a
  human may allow for themselves (rule 1) are left out of both. Personal allow rules go in
  `.claude/settings.local.json`; keep `.claude/settings.local.example.json` in step with
  `agents/local.example.md`. Never add `agents/local.md` or `settings.local.json` to git.
- When infra changes what a doc says (commands, paths, module names), update the doc in the same change.

# 01_scope: what the PR claims, what changed, what to test

One job: know what the PR does, and plan the tests that can run on this machine.

## Inputs

- Working: `gh pr view <NN> --json title,body,author,baseRefName,headRefName,headRefOid,files,commits`
  and `gh pr diff <NN>`
- Working, from round 2 on: the last round's `01_scope.md` (the SHA it reviewed) and `03_review.md`
  (its findings)
- Reference: `agents/roles/reviewer.md`
- Reference: `agents/roles/infra.md` if the PR touches `watod*`, `docker/`, `modules/` or CI, and
  the `agents/architecture.md` sections for the packages it touches

Do NOT load: the whole `architecture.md`, workflows for packages the PR doesn't touch, other PRs.

## Process

1. Fetch the PR's head into a local branch: `git fetch origin +pull/<NN>/head:pr-<NN>`.
   From round 2 on, look only at what changed since the last reviewed SHA
   (`git diff <old sha>..pr-<NN>`), and note which earlier findings are fixed.
2. Compare what the PR says it does with what the diff does.
3. Plan the tests that can run here: `./watod lint --base`, `./watod test <module> <pkgs>`, a build of
   the changed modules. List what only the sim or the car can show.

## Output: `01_scope.md`

```markdown
check: waiting: the human approves the test plan
- PR #<NN> <title> by <author>: <head> @ <sha> into <base>
- Claims: ..
- Changes: <files, grouped by package>
- Since round <n-1> (<old sha>): .. Earlier findings: <fixed | still open>
- Test plan: <commands>. Needs the sim or the car: ..
```

## Check

The human approves or edits the test plan, because it runs `./watod` (rule 1). If the plan runs
nothing, write `check: pass` straight away.

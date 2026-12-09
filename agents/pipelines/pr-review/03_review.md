# 03_review: the verdict and findings, drafted as the comments to post

One job: write the review exactly as it would be posted, so the human can edit and approve it.

## Inputs

- Working: `01_scope.md`, `02_test.md`, the diff (`gh pr diff <NN>`, or since the last round)
- Working: the changed files in full around each hunk, at the PR's head (`git show pr-<NN>:<path>`)
- Reference: `agents/roles/reviewer.md` (what to check, severity, output)

Do NOT load: unchanged files beyond what a finding needs, other PRs' reviews.

## Process

1. Check the change against each item in `reviewer.md`.
2. Keep only findings you can point at: file and line, what goes wrong, and when (a concrete
   input or situation). Most serious first. Say what only the car can confirm.
3. Draft them as they would be posted: one summary comment, and inline comments on the PR's new
   lines. Write short, in the human's voice, with no agent credit (rule 12).

## Output: `03_review.md`

```markdown
check: waiting: the human approves the comments
Verdict: ready | ready after fixes | not ready

## Summary comment
..

## Inline comments
### <path>:<line>
..
```

## Check

The human reads the file, edits it in place if they want, and says which comments to post (all,
some or none). Nothing is posted before that.

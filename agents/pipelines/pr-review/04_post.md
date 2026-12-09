# 04_post: post exactly the approved text

One job: put the approved comments on the PR, word for word as they read in `03_review.md` now.

## Inputs

- Working: `03_review.md` (must be `check: pass`), and the human's answer about which comments to post
- Working: the head SHA the review was written against (`01_scope.md`)

Do NOT load: anything else. This stage only posts.

## Process

1. If the PR's head moved since `01_scope.md`, stop and tell the human: the line numbers may be stale.
2. Summary only: `gh pr comment <NN> --body-file <file>`.
3. With inline comments, post one review with event `COMMENT`. Write `review.json` in the run folder
   and run `gh api 'repos/{owner}/{repo}/pulls/<NN>/reviews' --input review.json`:

   ```json
   {"commit_id": "<head sha>", "event": "COMMENT", "body": "<summary>",
    "comments": [{"path": "<path>", "line": 42, "side": "RIGHT", "body": "<comment>"}]}
   ```

4. Use `APPROVE` or `REQUEST_CHANGES`, or merge, only when the human asks for exactly that.

## Output: `04_post.md`

```markdown
check: pass | fail: <what did not post>
- Posted: <links to the review and comments>
```

## Check

`gh pr view <NN> --comments` shows the summary, and `gh api 'repos/{owner}/{repo}/pulls/<NN>/comments'`
shows every approved inline comment. Nothing else was posted.

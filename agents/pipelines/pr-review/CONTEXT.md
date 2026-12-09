# pr-review: review a PR, post only what the human approved

One run is one review round of one PR: `runs/pr-review/pr<NN>-r<round>/`. When the PR gets new
commits, start the next round. It reviews only what changed since the SHA the last round
reviewed, and checks whether the earlier findings were addressed.

| Stage | Job | Check |
| --- | --- | --- |
| `01_scope.md` | what the PR claims, what changed, what can be tested here | the human approves the test plan |
| `02_test.md` | run the planned checks in a separate worktree | every planned command ran |
| `03_review.md` | verdict and findings, drafted as the comments to post | the human edits and approves |
| `04_post.md` | post exactly the approved text | the comments show on the PR |

Reference for every round: `agents/roles/reviewer.md` (what to check, severity, output).

The human merges. An agent never merges, approves or requests changes unless the human asks
for exactly that.

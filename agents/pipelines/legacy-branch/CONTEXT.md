# legacy-branch: bring an old-layout branch onto the new layout

One run is one old branch: `runs/legacy-branch/<date>-<branch>/`. The work lands on a new
`port/<branch>` branch off `main`; the old branch is never merged, rebased, pushed to or rewritten.

| Stage | Job | Check |
| --- | --- | --- |
| `01_triage.md` | run the triage, get every decision answered | the human answers every decision |
| `02_replay.md` | branch, replay the commits with their authors | authors match the triage |
| `03_adapt.md` | Jazzy, `/hal` names, registering: one concern per commit | no legacy names left |
| `04_verify.md` | build and test the ported packages, sim run if it drives | every command passed |
| `05_handback.md` | what was ported, dropped and decided; the human pushes | the human |

Reference for every stage: `agents/workflows/update-legacy-branch.md`, "Authorship" and "What the
scripts can't know".

At every stage:

- **Rule 15:** every ported and adaptation commit keeps its original author, with the porter as
  `Co-authored-by`. Different authorship only after the owner/admin check in the workflow.
- **Rule 12:** an agent is never author or co-author.
- **Rules 1 and 16:** ask before `git switch -c`, the replay, any `git am --skip`, and every
  `./watod` or `docker` command, unless `agents/local.md` grants it. Never push.

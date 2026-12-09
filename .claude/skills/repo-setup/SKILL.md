---
name: repo-setup
description: First-time setup of this repo for a person. Asks what access they have (GitHub, WATcloud, VPN, the car), checks it, adds the SSH config so agents can reach WATcloud and the car, and records it in agents/local-access.md. Use when agents/local-access.md is missing, or when someone starts with, sets up or onboards to this repo, or asks about credentials, SSH keys or access.
---

# Set up the repo

This skill wraps the shared, tool-agnostic workflow. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/workflows/setup.md` and follow it: ask, check, connect, write it down.
3. Ask the questions together with AskUserQuestion, and only the ones `access.py check` can't answer.
4. Never ask for or read a secret. Hand interactive logins to the human (`! <command>`).
5. Then go on with whatever they came for. For cluster work use the `watcloud` skill.

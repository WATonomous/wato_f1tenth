---
name: car-session
description: Run a test session on the real F1TENTH car from this machine. Covers checking the car, bringing the stack up (any controller, track or RealSense mode), recording and renaming bags, analysing a drive from its bag, changing and reverting gains, copying bags off, and shutting down. Use when someone is at the car or about to test on it, asks to start or stop the stack or a recording on the car, or asks why the car did something in a drive.
---

# Car session

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. Read `agents/pipelines/CONTEXT.md`, then `agents/pipelines/car-session/CONTEXT.md`.
3. `ls runs/car-session/`: resume today's run, or start a new one. Do the first stage that has not
   passed, reading only its contract and its Inputs.
4. Stop at every check that waits on the human. Hand `sudo`, mounts and hardware commands to them.

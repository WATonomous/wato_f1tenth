---
name: vesc-firmware
description: Read, back up, change or test the VESC motor controller's settings on the car (motor PID, launch stutter, Max ERPM, braking, regen, battery cutoff), build VESC Tool on the Jetson, or run the headless VESC scripts. Use when asked about VESC firmware, VESC Tool, motor tuning, mcconf/appconf, or why the motor stutters, won't brake or is speed-capped.
---

# VESC firmware settings

This skill wraps the shared, tool-agnostic pipeline. It adds no rules of its own.

1. Read `AGENTS.md` (hard rules) if it is not already in context.
2. To change or test motor settings: read `agents/pipelines/CONTEXT.md`, then
   `agents/pipelines/vesc-tune/CONTEXT.md`. `ls runs/vesc-tune/`: resume today's run, or start a
   new one. Do the first stage that has not passed, reading only its contract and its Inputs.
3. To build VESC Tool, read settings without changing them, or answer a question: read
   `agents/workflows/remote-car.md`, then `agents/workflows/vesc-firmware.md`, and follow them.
4. Check access with `ssh -o BatchMode=yes -o ConnectTimeout=5 <host> true`. If it fails, ask the
   human about their SSH key or connection. Never ask for the car's password.
5. Every script opens the VESC's port (rule 2): run one only after the human's go for that run,
   and say first whether it moves the motor, off the ground or on the floor.

#!/usr/bin/env python3
"""Check what this machine can reach, and add SSH hosts to ~/.ssh/config. Stdlib only.

Never reads private keys, never asks for passwords, changes nothing on a remote.

    python3 agents/scripts/access.py keys                     # public keys on this machine
    python3 agents/scripts/access.py check [github watcloud car]
    python3 agents/scripts/access.py add-host watcloud --user <name> --key ~/.ssh/<key>           # preview
    python3 agents/scripts/access.py add-host watcloud --user <name> --key ~/.ssh/<key> --write
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from fnmatch import fnmatch
from pathlib import Path

HOSTS = {"watcloud": "wato-login1.ext.watonomous.ca", "micro-orin": "micro-orin"}
SAFE = re.compile(r"[A-Za-z0-9._-]+")


def run(cmd: list[str], timeout: int = 25) -> tuple[int, str]:
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)
    except FileNotFoundError:
        return 127, f"{cmd[0]} is not installed"
    except subprocess.TimeoutExpired:
        return 124, "Connection timed out"
    return p.returncode, (p.stdout + p.stderr).strip()


def ssh_dir() -> Path:
    return Path.home() / ".ssh"


def has_alias(alias: str, config: Path) -> bool:
    if not config.exists():
        return False
    return any(re.match(r"\s*Host\s", line, re.I) and any(fnmatch(alias, p) for p in line.split()[1:] if p != "*")
               for line in config.read_text().splitlines())


def block(alias: str, hostname: str, user: str, key: str) -> str:
    for value in (alias, hostname, user):
        if not SAFE.fullmatch(value):
            sys.exit(f"not a plain name: {value!r}")
    path = Path(os.path.expanduser(key))
    if key.endswith(".pub") or not path.is_file() or any(c.isspace() for c in str(path)):
        sys.exit(f"--key must be an existing private key's path (no .pub, no spaces): {key}")
    return (f"\nHost {alias}\n    HostName {hostname}\n    User {user}\n    IdentityFile {key}\n"
            "    IdentitiesOnly yes\n    ServerAliveInterval 30\n"
            "    ControlMaster auto\n    ControlPath ~/.ssh/cm-%C\n    ControlPersist 10m\n")


def add_host(alias: str, hostname: str, user: str, key: str, write: bool, config: Path) -> None:
    text = block(alias, hostname, user, key)
    if has_alias(alias, config):
        sys.exit(f"{config} already has Host {alias}; change it by hand")
    print(text.strip("\n"))
    if not write:
        print(f"\npreview only; add --write to append this to {config}")
        return
    config.parent.mkdir(mode=0o700, exist_ok=True)
    if config.exists():
        backup = config.with_name(f"{config.name}.bak-{time.strftime('%Y%m%d-%H%M%S')}")
        shutil.copy2(config, backup)
        print(f"\nbacked up to {backup}")
        old = config.read_text()
        with config.open("a") as f:
            f.write(("" if old.endswith("\n") or not old else "\n") + text)
    else:
        config.write_text(text.lstrip("\n"))
        config.chmod(0o600)
    print(f"added Host {alias} to {config}")


def ssh_hint(out: str) -> str:
    for needle, hint in (("timed out", "unreachable: VPN, network or host is off"),
                         ("Could not resolve", "unknown host name: VPN, Tailscale or a wrong HostName"),
                         ("Permission denied", "the key is not accepted: wrong key, or not added to the account"),
                         ("Host key verification", "first connection: the human runs ssh once and checks the fingerprint"),
                         ("REMOTE HOST IDENTIFICATION", "the host key changed: stop and ask the human")):
        if needle in out:
            return hint
    return out.splitlines()[-1][:120] if out else "failed"


def ssh(alias: str, command: str) -> tuple[int, str]:
    return run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", alias, command])


def check_github() -> list[tuple[str, str, str]]:
    _, out = run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-T", "git@github.com"])
    ok = "successfully authenticated" in out
    rows = [("github ssh", "ok" if ok else "FAIL", "" if ok else ssh_hint(out))]
    code, out = run(["gh", "api", "repos/WATonomous/wato_f1tenth", "--jq", ".permissions.push"])
    if code:
        rows.append(("github gh", "FAIL", "gh is missing or logged out: the human runs `gh auth login`"))
    else:
        rows.append(("github push", "ok" if out == "true" else "no", "" if out == "true" else "read only: ask a lead"))
    return rows


def check_host(label: str, alias: str, command: str) -> list[tuple[str, str, str]]:
    if not has_alias(alias, ssh_dir() / "config"):
        return [(label, "-", f"no Host {alias} in ~/.ssh/config")]
    code, out = ssh(alias, command)
    return [(label, "ok", out.splitlines()[-1][:100] if out else "")] if code == 0 else [(label, "FAIL", ssh_hint(out))]


def check_watcloud() -> list[tuple[str, str, str]]:
    # The official ASD tooling's login host, unless the person has their own alias.
    own = has_alias("watcloud", ssh_dir() / "config")
    return check_host("watcloud", "watcloud" if own else "asd-dev-login",
                      """bash -lc 'echo "slurm account: $(sacctmgr -n -P show user $USER format=defaultaccount)"'""")


CHECKS = {"github": check_github, "watcloud": check_watcloud,
          "car": lambda: check_host("car", "micro-orin", "true")}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("keys")
    sub.add_parser("check").add_argument("what", nargs="*", metavar="|".join(CHECKS))
    add = sub.add_parser("add-host")
    add.add_argument("alias")
    add.add_argument("--hostname", help="default: the known one for watcloud or micro-orin")
    add.add_argument("--user", required=True)
    add.add_argument("--key", required=True)
    add.add_argument("--write", action="store_true")
    add.add_argument("--config", type=Path, default=ssh_dir() / "config")
    args = parser.parse_args()

    if args.cmd == "keys":
        for pub in sorted(ssh_dir().glob("*.pub")):
            print(f"{pub.with_suffix('')}: {run(['ssh-keygen', '-lf', str(pub)])[1]}")
    elif args.cmd == "check":
        unknown = set(args.what) - set(CHECKS)
        if unknown:
            parser.error(f"unknown: {', '.join(sorted(unknown))}")
        rows = [row for name in args.what or CHECKS for row in CHECKS[name]()]
        for name, state, note in rows:
            print(f"{name:<12} {state:<5} {note}")
        sys.exit(any(state == "FAIL" for _, state, _ in rows))
    else:
        hostname = args.hostname or HOSTS.get(args.alias)
        if not hostname:
            parser.error("--hostname is needed for this alias")
        add_host(args.alias, hostname, args.user, args.key, args.write, args.config)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Read-only verification of the Stage 13 upstream checkout. No installs or runs."""
import json
from pathlib import Path
import subprocess
import sys


def git(repo, *args):
    result = subprocess.run(
        ["git", "-C", str(repo), *args], text=True,
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "git command failed")
    return result.stdout.strip()


def main():
    stage = Path(__file__).resolve().parent
    lock = json.loads((stage / "source.json").read_text(encoding="utf-8"))
    source = stage / lock["source_path"]
    if not (source / ".git").exists():
        raise RuntimeError(
            "Upstream not initialized. From HS-FYP- run: git submodule update "
            "--init --checkout -- Stage13_M20_Navigation_Reproduction/upstream"
        )
    if Path(git(source, "rev-parse", "--show-toplevel")).resolve() != source.resolve():
        raise RuntimeError("Source path resolves to a different Git checkout")
    actual = git(source, "rev-parse", "HEAD")
    if actual != lock["commit"]:
        raise RuntimeError("Wrong upstream commit: " + actual)
    workspace = stage / lock["workspace_path"]
    if not (workspace / "deploy.sh").is_file():
        raise RuntimeError("Expected ROS workspace is missing")
    changes = git(source, "status", "--porcelain", "--untracked-files=normal")
    if changes:
        raise RuntimeError("Source checkout has changes; inspect git status before continuing")
    print("PASS: upstream commit " + actual + "; checkout clean")
    print("Build, ROS tests, simulation and hardware are NOT verified by this check.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        print("FAIL: " + str(error), file=sys.stderr)
        sys.exit(1)

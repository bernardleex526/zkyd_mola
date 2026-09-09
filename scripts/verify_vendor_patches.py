#!/usr/bin/env python3
"""Verify an exact pinned patch prefix, then apply the remaining patches.

A temporary Git index models each allowed tree without changing the checkout's
index. Unrelated tracked changes and unexpected untracked files are rejected.
"""
import argparse
import os
from pathlib import Path
import subprocess
import stat
import tempfile


def git(checkout, *args, env=None):
    return subprocess.check_output(["git", "-C", str(checkout), *args], env=env)


def verify_and_apply(checkout, revision, patches):
    checkout = Path(checkout).resolve()
    patches = [str(Path(p).resolve(strict=True)) for p in patches]
    head = git(checkout, "rev-parse", "HEAD").decode().strip()
    if head != revision:
        raise ValueError(f"vendor revision mismatch: {head} != {revision}")
    if git(checkout, "diff", "--cached", "--name-only").strip():
        raise ValueError("vendor index contains staged changes")
    actual_paths = set(git(checkout, "ls-files", "-z").split(b"\0"))
    actual_paths.update(git(checkout, "ls-files", "--others", "--exclude-standard", "-z").split(b"\0"))
    actual_paths.discard(b"")
    matched = None
    with tempfile.TemporaryDirectory(prefix="zkyd-vendor-index-") as scratch:
        env = dict(os.environ, GIT_INDEX_FILE=str(Path(scratch) / "index"))
        git(checkout, "read-tree", revision, env=env)
        for prefix in range(len(patches) + 1):
            entries = git(checkout, "ls-files", "-s", "-z", env=env).split(b"\0")
            expected = {}
            for entry in entries:
                if not entry:
                    continue
                metadata, path = entry.split(b"\t", 1)
                mode, blob, _ = metadata.split()
                expected[path] = (mode, blob)
            same = actual_paths == set(expected)
            if same:
                for path, (mode, blob) in expected.items():
                    file = checkout / os.fsdecode(path)
                    if mode == b"160000":
                        if (file / ".git").exists():
                            if git(file, "rev-parse", "HEAD").strip() != blob or git(file, "status", "--porcelain").strip():
                                same = False
                                break
                        elif file.exists() and any(file.iterdir()):
                            same = False
                            break
                        continue
                    if mode == b"120000":
                        content = os.fsencode(os.readlink(file)) if file.is_symlink() else None
                    elif file.is_file() and not file.is_symlink():
                        executable = bool(file.stat().st_mode & (stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH))
                        if executable != (mode == b"100755"):
                            same = False
                            break
                        content = file.read_bytes()
                    else:
                        content = None
                    if content is None or content != git(checkout, "cat-file", "blob", blob.decode()):
                        same = False
                        break
            if same:
                matched = prefix
            if prefix < len(patches):
                git(checkout, "apply", "--cached", patches[prefix], env=env)
    if matched is None:
        raise ValueError("vendor worktree does not match any exact allowed patch prefix")
    for patch in patches[matched:]:
        git(checkout, "apply", "--check", patch)
        git(checkout, "apply", patch)
    return len(patches)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("revision")
    parser.add_argument("patches", nargs="+", type=Path)
    args = parser.parse_args()
    print(f"verified {verify_and_apply(args.checkout, args.revision, args.patches)} patches")


if __name__ == "__main__":
    main()

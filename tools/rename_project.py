#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Renames the project Kestrel → Turkey in a git checkout: paths, then file contents.

    tools/rename_project.py            # in the repository root, on a clean branch
    tools/rename_project.py --dry-run  # list what would change

Used once on main, and again on any branch that predates the rename (run it on the branch,
commit, then rebase onto main: both sides then agree on every name).

Lines containing the marker LEGACY-NAME are left alone (e.g. the map loader still accepting
files written as 'kestrel-keyframe-map'). This script itself is skipped.
"""

import argparse
import pathlib
import subprocess
import sys

# Order matters: the logging macros first (K = Kestrel), then case variants.
MAPPING = [
    ('KLOG_', 'TLOG_'),
    ('KESTREL', 'TURKEY'),
    ('Kestrel', 'Turkey'),
    ('kestrel-slam', 'turkey-slam'),
    ('kestrel', 'turkey'),
]
MARKER = 'LEGACY-NAME'
SELF = 'tools/rename_project.py'


def rename(text: str) -> str:
    for old, new in MAPPING:
        text = text.replace(old, new)
    return text


def git(*args: str) -> str:
    return subprocess.run(['git', *args], check=True, capture_output=True, text=True).stdout


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    root = pathlib.Path(git('rev-parse', '--show-toplevel').strip())

    # 1. Paths: every tracked file whose path mentions the old name moves.
    moves = []
    for path in git('-C', str(root), 'ls-files').splitlines():
        if path == SELF:
            continue
        new = rename(path)
        if new != path:
            moves.append((path, new))
    for old, new in moves:
        print(f'move  {old} → {new}')
        if not args.dry_run:
            (root / new).parent.mkdir(parents=True, exist_ok=True)
            git('-C', str(root), 'mv', old, new)

    # 2. Contents of every tracked text file (binary files are skipped).
    changed = 0
    for path in git('-C', str(root), 'ls-files').splitlines():
        if path == SELF:
            continue
        f = root / path
        if f.is_symlink() or not f.is_file():
            continue
        try:
            text = f.read_text(encoding='utf-8')
        except UnicodeDecodeError:
            continue
        lines = text.splitlines(keepends=True)
        out = ''.join(line if MARKER in line else rename(line) for line in lines)
        if out != text:
            changed += 1
            print(f'edit  {path}')
            if not args.dry_run:
                f.write_text(out, encoding='utf-8')

    # Directories the moves left empty (only those: never walk untracked data).
    if not args.dry_run:
        left = {(root / old).parent for old, _ in moves}
        for d in sorted(left, key=lambda p: len(p.parts), reverse=True):
            while d != root and d.is_dir() and not any(d.iterdir()):
                d.rmdir()
                d = d.parent
    print(f'{len(moves)} paths moved, {changed} files edited')
    return 0


if __name__ == '__main__':
    sys.exit(main())

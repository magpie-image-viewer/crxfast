#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
# Copyright (c) 2026 the magpie-image-viewer authors
"""Turn on the repository's git hooks: sets core.hooksPath to tools/hooks in this clone.

usage: python tools/install_hooks.py          (once per clone, from anywhere inside it)
       python tools/install_hooks.py --off    (turn the hooks off again)

The pre-commit hook blocks a commit of files that are not formatted; see CONTRIBUTING.md, "Style".
"""

import os
import subprocess
import sys

HOOKS = 'tools/hooks'


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = subprocess.run(
        ['git', 'rev-parse', '--show-toplevel'], cwd=here, stdout=subprocess.PIPE, stderr=subprocess.PIPE
    )
    if root.returncode:
        print('not inside a git checkout', file=sys.stderr)
        return 1
    root = root.stdout.decode().strip()
    if '--off' in sys.argv[1:]:
        subprocess.run(['git', 'config', '--unset', 'core.hooksPath'], cwd=root)
        print('git hooks off (core.hooksPath unset)')
        return 0
    if not os.path.isfile(os.path.join(root, HOOKS, 'pre-commit')):
        print(f'{HOOKS}/pre-commit is missing', file=sys.stderr)
        return 1
    if os.name != 'nt':  # git runs a hook only when it is executable
        hook = os.path.join(root, HOOKS, 'pre-commit')
        os.chmod(hook, os.stat(hook).st_mode | 0o111)
    subprocess.run(['git', 'config', 'core.hooksPath', HOOKS], cwd=root, check=True)
    print(f'git hooks on: core.hooksPath = {HOOKS}')
    print('The formatters are listed in requirements-dev.txt; install them with:')
    print('    python -m pip install -r requirements-dev.txt')
    return 0


if __name__ == '__main__':
    sys.exit(main())

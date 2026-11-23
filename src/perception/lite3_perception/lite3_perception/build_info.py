"""The git commit perception was launched from (spec 6.8)."""

import os
import subprocess


def build_commit(path: str) -> str:
    """
    Return `git rev-parse --short HEAD` for the repository holding path.

    path may be an installed file: with --symlink-install it resolves into
    the source tree. 'unknown' if there is no repository or git.
    """
    real = os.path.realpath(path)
    folder = real if os.path.isdir(real) else os.path.dirname(real)
    try:
        out = subprocess.run(['git', '-C', folder, 'rev-parse', '--short',
                              'HEAD'], capture_output=True, text=True,
                             timeout=5.0)
    except (OSError, subprocess.SubprocessError):
        return 'unknown'
    return out.stdout.strip() if out.returncode == 0 and out.stdout.strip() \
        else 'unknown'

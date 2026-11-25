"""Command lines that run a script on the robot over OpenSSH."""

from dataclasses import dataclass
import os
import shlex
from typing import List


@dataclass(frozen=True)
class SshTarget:
    """An ssh destination and the connection options of plan 3.5."""

    user: str
    address: str
    control_path: str = '~/.ssh/cm-%r@%h:%p'
    control_persist_s: int = 120
    connect_timeout_s: int = 5
    server_alive_interval_s: int = 5
    server_alive_count_max: int = 3

    @property
    def destination(self) -> str:
        """Return user@address."""
        return f'{self.user}@{self.address}'

    def argv(self, script: str, fresh: bool = False) -> List[str]:
        """
        Return the ssh argv that runs the script in bash on the target.

        fresh: open a new connection instead of sharing the master one, so a
        hung master cannot delay the command (used for Stop).
        """
        opts = [
            '-o', 'BatchMode=yes',
            '-o', f'ConnectTimeout={int(self.connect_timeout_s)}',
            '-o', f'ServerAliveInterval={int(self.server_alive_interval_s)}',
            '-o', f'ServerAliveCountMax={int(self.server_alive_count_max)}',
        ]
        if fresh:
            opts += ['-o', 'ControlMaster=no', '-o', 'ControlPath=none']
        else:
            opts += [
                '-o', 'ControlMaster=auto',
                '-o', f'ControlPath={os.path.expanduser(self.control_path)}',
                '-o', f'ControlPersist={int(self.control_persist_s)}',
            ]
        # ssh joins its arguments into one string for the remote login shell:
        # quote the script once so it reaches bash -c intact.
        return ['ssh', *opts, self.destination, 'bash -c ' + shlex.quote(script)]


@dataclass(frozen=True)
class LocalTarget:
    """Runs scripts in a local bash: for tests and for trying the UI offline."""

    def argv(self, script: str, fresh: bool = False) -> List[str]:
        """Return the argv that runs the script in a local bash."""
        return ['bash', '-c', script]

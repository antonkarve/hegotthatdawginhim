"""Operator command table: tiers, parameters and the remote scripts they run."""

from dataclasses import dataclass
import re
import shlex
from typing import Dict, List, Mapping, Optional, Sequence

TIERS = ('stop', 'read', 'stack', 'mode', 'motion', 'live', 'practice')

# Confirmation per tier (plan 3.1): '' none, 'dialog', or the word to type.
CONFIRM = {
    'stop': '',
    'read': '',
    'stack': 'dialog',
    'mode': 'dialog',
    'motion': 'GO',
    'live': 'LIVE',
    'practice': 'dialog',
}

RR = 'bash src/mission_nav/tools/run_robot.sh'
BRINGUP = 'bash src/perception/lite3_perception/tools/bringup.sh'

_WORD = re.compile(r'^[A-Za-z0-9_-]{1,64}$')
_INT = re.compile(r'^-?[0-9]{1,3}$')
_ALIAS = re.compile(r'^[A-Za-z0-9_]{1,64}$')
_PLACEHOLDER = re.compile(r'\{([a-z_]+)\}')
# Placeholders filled from the configuration, not typed by the operator.
CONTEXT_NAMES = ('robot', 'date', 'rviz')


class CommandError(ValueError):
    """A command definition or an operator input is not acceptable."""


@dataclass(frozen=True)
class Param:
    """One operator input of a command."""

    name: str
    kind: str
    default: str = ''

    def validate(self, value: str) -> str:
        """Return the value if it matches its kind, else raise CommandError."""
        value = value.strip()
        pattern = {'word': _WORD, 'int': _INT}[self.kind]
        if not pattern.match(value):
            raise CommandError(f'{self.name}: {value!r} is not a valid {self.kind}')
        return value


@dataclass(frozen=True)
class Command:
    """One button: a list of steps run in order, stopping at the first failure."""

    id: str
    label: str
    tier: str
    steps: tuple
    timeout_s: float
    params: tuple = ()
    requires: tuple = ()
    warns: tuple = ()
    allowed_in_run: bool = False
    after: str = ''
    note: str = ''

    @property
    def confirm(self) -> str:
        """Return the confirmation this command needs ('', 'dialog' or a word)."""
        return CONFIRM[self.tier]


@dataclass(frozen=True)
class HostEnv:
    """Where and how remote commands run."""

    workspace: str
    ros_domain_id: int

    def prefix(self) -> str:
        """Return the environment of the robot guide, Part 4, as a shell prefix."""
        ws = self.workspace
        if ws.startswith('~/'):
            ws_expr = '"$HOME"/' + shlex.quote(ws[2:])
        else:
            ws_expr = shlex.quote(ws)
        return (f'cd {ws_expr} && export ROS_DOMAIN_ID={int(self.ros_domain_id)}'
                ' && source /opt/ros/humble/setup.bash'
                ' && source install/setup.bash && ')


@dataclass
class Step:
    """One resolved step: a label for the console and the script to run."""

    label: str
    script: str
    local: bool = False     # run on the laptop, not on the robot


def load_commands(entries: Sequence[Mapping]) -> List[Command]:
    """Build the command table from the YAML list, checking every entry."""
    out = []
    seen = set()
    for e in entries:
        cid = str(e['id'])
        if cid in seen:
            raise CommandError(f'duplicate command id {cid}')
        seen.add(cid)
        tier = str(e['tier'])
        if tier not in TIERS:
            raise CommandError(f'{cid}: unknown tier {tier}')
        params = tuple(Param(str(p['name']), str(p['kind']), str(p.get('default', '')))
                       for p in e.get('params', []))
        for p in params:
            if p.kind not in ('word', 'int'):
                raise CommandError(f'{cid}: param {p.name} has unknown kind {p.kind}')
        steps = tuple(_check_step(cid, s, {p.name for p in params}) for s in e['steps'])
        if not steps:
            raise CommandError(f'{cid}: no steps')
        out.append(Command(
            id=cid, label=str(e['label']), tier=tier, steps=steps,
            timeout_s=float(e['timeout_s']), params=params,
            requires=tuple(e.get('requires', [])), warns=tuple(e.get('warns', [])),
            allowed_in_run=bool(e.get('allowed_in_run', False)),
            after=str(e.get('after', '')).strip(), note=str(e.get('note', '')).strip()))
    if not any(c.tier == 'stop' for c in out):
        raise CommandError('the table has no stop command')
    return out


def _check_step(cid: str, step: Mapping, param_names: set) -> tuple:
    if len(step) != 1:
        raise CommandError(f'{cid}: a step has exactly one kind, got {sorted(step)}')
    kind, text = next(iter(step.items()))
    if kind not in ('rr', 'bringup', 'alias', 'shell', 'local'):
        raise CommandError(f'{cid}: unknown step kind {kind}')
    text = str(text).strip()
    if kind == 'alias' and not _ALIAS.match(text):
        raise CommandError(f'{cid}: bad alias name {text!r}')
    for name in _PLACEHOLDER.findall(text):
        if name not in param_names and name not in CONTEXT_NAMES:
            raise CommandError(f'{cid}: placeholder {{{name}}} has no param')
    return (kind, text)


def resolve(cmd: Command, env: HostEnv,
            values: Optional[Mapping[str, str]] = None,
            local_env: Optional[HostEnv] = None,
            context: Optional[Mapping[str, str]] = None) -> List[Step]:
    """
    Return the steps of a command as shell scripts.

    Robot steps run in env (the robot workspace); 'local' steps in local_env
    (the laptop workspace). context fills {robot}, {date} and {rviz}.
    """
    values = values or {}
    checked = {k: shlex.quote(str(v)) for k, v in (context or {}).items()
               if k in CONTEXT_NAMES}
    for p in cmd.params:
        raw = values.get(p.name, p.default)
        checked[p.name] = shlex.quote(p.validate(str(raw)))
    steps = []
    for kind, text in cmd.steps:
        missing = [n for n in _PLACEHOLDER.findall(text) if n not in checked]
        if missing:
            raise CommandError(f'{cmd.id}: no value for {", ".join(missing)}')
        body = _PLACEHOLDER.sub(lambda m: checked[m.group(1)], text)
        if kind == 'local':
            if local_env is None:
                raise CommandError(f'{cmd.id}: no laptop workspace configured')
            steps.append(Step(label=f'(laptop) {body}', script=local_env.prefix() + body,
                              local=True))
            continue
        if kind == 'rr':
            line = f'{RR} {body}'
        elif kind == 'bringup':
            line = f'{BRINGUP} {body}'
        elif kind == 'alias':
            # Aliases are not expanded in a non-interactive shell, and a stock
            # ~/.bashrc returns early in one: run them in an interactive bash.
            line = f'bash -ic {shlex.quote(body)}'
        else:
            line = body
        steps.append(Step(label=line, script=env.prefix() + line))
    return steps


def by_id(commands: Sequence[Command]) -> Dict[str, Command]:
    """Index the table by command id."""
    return {c.id: c for c in commands}

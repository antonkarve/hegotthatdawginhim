"""Asynchronous command execution with QProcess: never blocks the UI."""

import itertools
import time
from typing import Callable, List, Optional, Sequence

from python_qt_binding.QtCore import QObject, QProcess, QTimer, Signal

from ..core.commands import Step

ArgvFn = Callable[[str, bool], List[str]]


class StepRun(QObject):
    """Runs the steps of one command in order, stopping at the first failure."""

    output = Signal(int, str)            # run id, text
    finished = Signal(int, bool, str)    # run id, success, summary

    _ids = itertools.count(1)

    def __init__(self, steps: Sequence[Step], argv_fn: ArgvFn, timeout_s: float,
                 fresh: bool = False, parent: Optional[QObject] = None,
                 local_argv_fn: Optional[ArgvFn] = None) -> None:
        """Prepare a run; start() begins the first step."""
        super().__init__(parent)
        self.run_id = next(self._ids)
        self.command_id = ''          # set by the window: which button started it
        self._steps = list(steps)
        self._argv_fn = argv_fn
        self._local_argv_fn = local_argv_fn or (lambda script, _f: ['bash', '-c', script])
        self._timeout_ms = int(timeout_s * 1000)
        self._fresh = fresh
        self._index = -1
        self._proc: Optional[QProcess] = None
        self._timed_out = False
        self._t0 = 0.0
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._on_timeout)
        self.done = False

    def start(self) -> None:
        """Start the run."""
        self._t0 = time.monotonic()
        self._next()

    def _next(self) -> None:
        self._index += 1
        if self._index >= len(self._steps):
            self._finish(True, f'ok in {time.monotonic() - self._t0:.1f} s')
            return
        step = self._steps[self._index]
        self.output.emit(self.run_id, f'$ {step.label}\n')
        fn = self._local_argv_fn if step.local else self._argv_fn
        argv = fn(step.script, self._fresh)
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(self._on_read)
        proc.finished.connect(self._on_finished)
        proc.errorOccurred.connect(self._on_error)
        self._proc = proc
        self._timed_out = False
        self._timer.start(self._timeout_ms)
        proc.start(argv[0], argv[1:])

    def _on_read(self) -> None:
        if self._proc is None:
            return
        data = bytes(self._proc.readAllStandardOutput()).decode('utf-8', 'replace')
        if data:
            self.output.emit(self.run_id, data)

    def _on_error(self, err) -> None:
        if err == QProcess.FailedToStart:
            self._timer.stop()
            self._finish(False, 'failed to start (is ssh installed?)')

    def _on_finished(self, code: int, status) -> None:
        self._timer.stop()
        self._on_read()
        if self.done:
            return
        if self._timed_out:
            self._finish(False, f'timed out after {self._timeout_ms / 1000:.0f} s '
                                '(local ssh killed; anything started detached on '
                                'the robot keeps running)')
        elif status != QProcess.NormalExit or code != 0:
            self._finish(False, f'step {self._index + 1}/{len(self._steps)} '
                                f'exited with code {code}')
        else:
            self._next()

    def _on_timeout(self) -> None:
        self._timed_out = True
        if self._proc is not None:
            self._proc.kill()

    def _finish(self, ok: bool, summary: str) -> None:
        if self.done:
            return
        self.done = True
        self.finished.emit(self.run_id, ok, summary)

    def kill(self) -> None:
        """Abort the run (the local process only) and wait for it to end."""
        self._on_timeout()
        if self._proc is not None:
            self._proc.waitForFinished(1000)


class Probe(QObject):
    """Runs one script quietly and hands its full output to a callback."""

    def __init__(self, argv_fn: ArgvFn, script: str, timeout_s: float,
                 on_result: Callable[[bool, str], None],
                 parent: Optional[QObject] = None) -> None:
        """Prepare a repeating probe; call run() for each poll."""
        super().__init__(parent)
        self._argv_fn = argv_fn
        self._script = script
        self._timeout_ms = int(timeout_s * 1000)
        self._on_result = on_result
        self._proc: Optional[QProcess] = None
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._kill)

    @property
    def busy(self) -> bool:
        """Return True while a poll is running."""
        return self._proc is not None

    def run(self) -> None:
        """Start one poll unless the previous one is still running."""
        if self.busy:
            return
        argv = self._argv_fn(self._script, False)
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.finished.connect(self._done)
        proc.errorOccurred.connect(self._error)
        self._proc = proc
        self._timer.start(self._timeout_ms)
        proc.start(argv[0], argv[1:])

    def _kill(self) -> None:
        if self._proc is not None:
            self._proc.kill()

    def abort(self) -> None:
        """Kill a running poll and wait for it, without calling back."""
        proc, self._proc = self._proc, None
        self._timer.stop()
        if proc is not None:
            proc.kill()
            proc.waitForFinished(1000)

    def _error(self, err) -> None:
        if err == QProcess.FailedToStart and self._proc is not None:
            self._timer.stop()
            self._proc = None
            self._on_result(False, '')

    def _done(self, code: int, status) -> None:
        self._timer.stop()
        proc, self._proc = self._proc, None
        if proc is None:
            return
        text = bytes(proc.readAllStandardOutput()).decode('utf-8', 'replace')
        self._on_result(status == QProcess.NormalExit and code == 0, text)

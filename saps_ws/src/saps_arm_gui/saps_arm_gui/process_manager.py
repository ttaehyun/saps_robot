"""Plug-and-Play ROS 2 Node Process Manager with clean process-group teardown."""

import os
import signal
import subprocess
import threading
from dataclasses import dataclass
from typing import Dict, Optional

from PyQt5.QtCore import QObject, pyqtSignal


@dataclass
class NodeSpec:
    key: str
    name: str
    pkg: str
    group: str  # 'core' or 'ext'
    command: str


class ManagedProcess:
    def __init__(self, spec: NodeSpec) -> None:
        self.spec = spec
        self.proc: Optional[subprocess.Popen] = None
        self.status: str = 'stopped'  # 'stopped' | 'running' | 'error'
        self.pid: Optional[int] = None


class NodeProcessManager(QObject):
    """Starts/stops ROS 2 nodes as isolated process groups and streams stdout/stderr."""

    log_received = pyqtSignal(str, str, str)       # (node_key, level, message)
    status_changed = pyqtSignal(str, str, object)  # (node_key, status, pid_or_none)

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._nodes: Dict[str, ManagedProcess] = {}
        self._lock = threading.Lock()

    def register_node(self, spec: NodeSpec) -> None:
        with self._lock:
            self._nodes[spec.key] = ManagedProcess(spec)

    def get_all_nodes(self) -> Dict[str, ManagedProcess]:
        with self._lock:
            return dict(self._nodes)

    def is_running(self, key: str) -> bool:
        with self._lock:
            mp = self._nodes.get(key)
            return bool(mp and mp.proc is not None and mp.proc.poll() is None)

    def start_node(self, key: str, placeholders: Dict[str, str]) -> bool:
        with self._lock:
            mp = self._nodes.get(key)
            if mp is None:
                return False
            if mp.proc is not None and mp.proc.poll() is None:
                return True

            try:
                cmd = mp.spec.command.format(**placeholders)
            except KeyError as exc:
                self.log_received.emit(key, 'ERROR', f'Command placeholder error: {exc}')
                return False

            env = os.environ.copy()
            env['PYTHONUNBUFFERED'] = '1'
            env['RCUTILS_COLORIZED_OUTPUT'] = '0'

            try:
                proc = subprocess.Popen(
                    ['bash', '-c', cmd],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    env=env,
                    start_new_session=True,
                )
            except Exception as exc:
                mp.status = 'error'
                mp.pid = None
                self.status_changed.emit(key, 'error', None)
                self.log_received.emit(key, 'ERROR', f'Failed to launch: {exc}')
                return False

            mp.proc = proc
            mp.pid = proc.pid
            mp.status = 'running'
            self.status_changed.emit(key, 'running', proc.pid)
            self.log_received.emit(key, 'INFO', f'Started (PID {proc.pid}): {cmd}')

            t = threading.Thread(
                target=self._stream_output,
                args=(key, proc),
                daemon=True,
            )
            t.start()
            return True

    def _stream_output(self, key: str, proc: subprocess.Popen) -> None:
        if proc.stdout is not None:
            for raw_line in iter(proc.stdout.readline, ''):
                line = raw_line.rstrip('\r\n')
                if not line:
                    continue
                upper = line.upper()
                if '[ERROR]' in upper or 'ERROR:' in upper or 'TRACEBACK' in upper or 'EXCEPTION' in upper:
                    level = 'ERROR'
                elif '[WARN]' in upper or 'WARNING' in upper:
                    level = 'WARN'
                else:
                    level = 'INFO'
                self.log_received.emit(key, level, line)

        rc = proc.wait()
        with self._lock:
            mp = self._nodes.get(key)
            if mp is not None and mp.proc is proc:
                mp.proc = None
                mp.pid = None
                # Exit codes 0, -2 (SIGINT), -15 (SIGTERM), 130 (bash SIGINT), 143 (bash SIGTERM) are clean stops
                if rc in (0, -2, -15, 130, 143):
                    mp.status = 'stopped'
                    self.status_changed.emit(key, 'stopped', None)
                    self.log_received.emit(key, 'WARN', f'Process stopped (exit code {rc}).')
                else:
                    mp.status = 'error'
                    self.status_changed.emit(key, 'error', None)
                    self.log_received.emit(key, 'ERROR', f'Process exited unexpectedly (code {rc}).')

    def stop_node(self, key: str) -> None:
        with self._lock:
            mp = self._nodes.get(key)
            if mp is None or mp.proc is None or mp.proc.poll() is not None:
                return
            proc = mp.proc

        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            return
        except Exception as exc:
            self.log_received.emit(key, 'ERROR', f'Failed to send SIGINT: {exc}')
            return

        # Escalate to SIGTERM/SIGKILL in background if node hangs
        def _ensure_stopped() -> None:
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    proc.wait(timeout=2.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except Exception:
                        pass

        threading.Thread(target=_ensure_stopped, daemon=True).start()

    def stop_all(self) -> None:
        keys = list(self._nodes.keys())
        for key in keys:
            self.stop_node(key)

"""Verify a clean Windows download, with spaces in its path and no installed Python.

Run with any Python 3.10+ interpreter. Test processes get only the Windows PATH,
so the project launcher must extract its bundled runtime and serve local assets.
No network downloads or browser automation are used by this check.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from urllib.request import ProxyHandler, build_opener

ROOT = Path(__file__).resolve().parents[1]
DIRECTORIES = ('anti_drone', 'docs', 'results', 'scripts', 'runtime-packages', 'tests')
FILES = ('Start-Anti-Drone.cmd', 'Start-Paired-Lab.cmd', 'run_gui.py', 'run_experiments.py',
         'README.md', 'Project_Anti-Drone_CCY4301.md')


class LauncherJob:
    """Contain test subprocesses so closing the test also closes its server."""

    def __init__(self, process):
        import ctypes
        from ctypes import wintypes

        class BasicLimits(ctypes.Structure):
            _fields_ = [('process_time', ctypes.c_longlong), ('job_time', ctypes.c_longlong),
                        ('flags', wintypes.DWORD), ('min_working_set', ctypes.c_size_t),
                        ('max_working_set', ctypes.c_size_t), ('processes', wintypes.DWORD),
                        ('affinity', ctypes.c_size_t), ('priority', wintypes.DWORD),
                        ('scheduling', wintypes.DWORD)]

        class IoCounters(ctypes.Structure):
            _fields_ = [(name, ctypes.c_ulonglong) for name in
                        ('read_ops', 'write_ops', 'other_ops', 'read_bytes', 'write_bytes', 'other_bytes')]

        class ExtendedLimits(ctypes.Structure):
            _fields_ = [('basic', BasicLimits), ('io', IoCounters),
                        ('process_memory', ctypes.c_size_t), ('job_memory', ctypes.c_size_t),
                        ('peak_process_memory', ctypes.c_size_t), ('peak_job_memory', ctypes.c_size_t)]

        class Accounting(ctypes.Structure):
            _fields_ = [('user_time', ctypes.c_longlong), ('kernel_time', ctypes.c_longlong),
                        ('period_user_time', ctypes.c_longlong), ('period_kernel_time', ctypes.c_longlong),
                        ('page_faults', wintypes.DWORD), ('total_processes', wintypes.DWORD),
                        ('active_processes', wintypes.DWORD), ('terminated_processes', wintypes.DWORD)]

        self.kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        self.kernel.CreateJobObjectW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR]
        self.kernel.CreateJobObjectW.restype = wintypes.HANDLE
        self.kernel.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
        self.kernel.SetInformationJobObject.restype = wintypes.BOOL
        self.kernel.AssignProcessToJobObject.argtypes = [wintypes.HANDLE, wintypes.HANDLE]
        self.kernel.AssignProcessToJobObject.restype = wintypes.BOOL
        self.kernel.CloseHandle.argtypes = [wintypes.HANDLE]
        self.kernel.CloseHandle.restype = wintypes.BOOL
        self.kernel.TerminateJobObject.argtypes = [wintypes.HANDLE, wintypes.UINT]
        self.kernel.TerminateJobObject.restype = wintypes.BOOL
        self.kernel.QueryInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p,
                                                         wintypes.DWORD, ctypes.c_void_p]
        self.kernel.QueryInformationJobObject.restype = wintypes.BOOL
        self.accounting_type = Accounting
        self.handle = self.kernel.CreateJobObjectW(None, None)
        if not self.handle:
            raise ctypes.WinError(ctypes.get_last_error())
        limits = ExtendedLimits()
        limits.basic.flags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        if not self.kernel.SetInformationJobObject(self.handle, 9, ctypes.byref(limits), ctypes.sizeof(limits)):
            self.close()
            raise ctypes.WinError(ctypes.get_last_error())
        if not self.kernel.AssignProcessToJobObject(self.handle, int(process._handle)):
            self.close()
            raise ctypes.WinError(ctypes.get_last_error())

    def close(self):
        if self.handle:
            import ctypes
            self.kernel.TerminateJobObject(self.handle, 1)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                accounting = self.accounting_type()
                queried = self.kernel.QueryInformationJobObject(
                    self.handle, 1, ctypes.byref(accounting), ctypes.sizeof(accounting), None)
                if queried and accounting.active_processes == 0:
                    break
                time.sleep(0.05)
            self.kernel.CloseHandle(self.handle)
            self.handle = None


def copy_project(destination: Path) -> None:
    destination.mkdir(parents=True)
    for name in DIRECTORIES:
        shutil.copytree(ROOT / name, destination / name,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc', '*.pyo'))
    for name in FILES:
        shutil.copy2(ROOT / name, destination / name)


def launch_and_check(project: Path, *, paired: bool = False, installed: bool = False) -> str:
    env = os.environ.copy()
    windows = Path(env.get('SystemRoot', r'C:\Windows'))
    paths = [str(windows / 'System32'), str(windows / 'System32/WindowsPowerShell/v1.0')]
    if installed:
        paths.insert(0, str(Path(sys.executable).parent))
    env['PATH'] = os.pathsep.join(paths)
    env.pop('PYTHONHOME', None)
    env.pop('PYTHONPATH', None)
    env.pop('PSModulePath', None)
    launcher = 'Start-Paired-Lab.cmd' if paired else 'Start-Anti-Drone.cmd'
    log = project / 'launcher-smoke.log'
    process = None
    job = None
    try:
        with log.open('wb') as output:
            # Wait before spawning CMD so no descendant can escape the job
            # between Popen and AssignProcessToJobObject on a fast CI runner.
            gate = ('import subprocess,sys; sys.stdin.buffer.read(1); '
                    'sys.exit(subprocess.call(sys.argv[1:]))')
            process = subprocess.Popen([sys.executable, '-I', '-c', gate,
                                        str(windows / 'System32/cmd.exe'), '/d', '/c', launcher, '--no-browser'],
                                       cwd=project, env=env, stdin=subprocess.PIPE,
                                       stdout=output, stderr=subprocess.STDOUT)
            job = LauncherJob(process)
            process.stdin.write(b'1')
            process.stdin.close()
            deadline = time.monotonic() + 45
            url = None
            while time.monotonic() < deadline:
                content = log.read_text(encoding='utf-8', errors='replace')
                match = re.search(r'Simulator ready: (http://127\.0\.0\.1:\d+)', content)
                if match:
                    url = match.group(1)
                    break
                if process.poll() is not None:
                    raise AssertionError(f'Launcher exited {process.returncode}:\n{content}')
                time.sleep(0.1)
            if url is None:
                raise AssertionError(f'Launcher did not become ready:\n{content}')
            client = build_opener(ProxyHandler({}))
            with client.open(url + '/api/state', timeout=5) as response:
                state = json.load(response)
            assert state['running'] is False, 'A clean download must start paused'
            assert state['session_started'] is False
            assert state['start_location_selected'] is False
            assert state['latest']['flight_mode'] == 'PILOT'
            assert state['config']['site']['world_id'] == 'ny_i95'
            assert state['config']['site']['outer_half_size'] == 1200
            for asset in ('/', '/app.js', '/flight-safety.js', '/lab.js', '/studio.css', '/map3d.js', '/viewport3d.js',
                          '/vendor/maplibre-gl.mjs', '/vendor/maplibre-gl-worker.mjs',
                          '/assets/ny-i95-world.json', '/assets/ny_i95_scene.bin',
                          '/assets/drone_pbr.bin', '/help.html', '/lab.html'):
                with client.open(url + asset, timeout=5) as response:
                    assert response.status == 200, asset
                    assert len(response.read()) > 0, asset
            with client.open(url + '/api/lab/status', timeout=5) as response:
                assert json.load(response)['lan_enabled'] is paired
            assert 'Downloading' not in content, 'Bundled startup must not download anything'
            if not installed:
                runtime = re.search(r'^Python: (.+)$', content, re.MULTILINE)
                assert runtime, f'Expected a Python runtime path:\n{content}'
                # GitHub Windows TEMP uses an 8.3 alias; PowerShell expands it.
                assert Path(runtime.group(1).strip()).parents[1].samefile(project / '.runtime'), content
            return content
    finally:
        if job is not None:
            job.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=10)


def main() -> None:
    if sys.platform != 'win32':
        print('SKIP: the CMD launcher check requires Windows.')
        return
    temporary = tempfile.TemporaryDirectory(prefix='AERIS clean download ')
    try:
        directory = temporary.name
        project = Path(directory) / 'Folder with spaces' / 'Anti-Drone-System-main'
        copy_project(project)
        cold = launch_and_check(project)
        assert 'No download is needed' in cold
        print('PASS: fresh download, no installed Python, bundled runtime, manual standby, local assets')
        warm = launch_and_check(project)
        assert 'Preparing portable Python' not in warm
        print('PASS: repeat launch reuses the cached runtime')
        launch_and_check(project, paired=True)
        print('PASS: paired-lab launcher starts the opt-in LAN companion')
        installed_project = Path(directory) / 'Existing Python' / 'Anti-Drone-System-main'
        copy_project(installed_project)
        installed_output = launch_and_check(installed_project, installed=True)
        assert 'Preparing portable Python' not in installed_output
        assert not (installed_project / '.runtime').exists()
        print('PASS: an existing Python installation is reused without extracting a runtime')
    finally:
        # Windows may briefly retain a DLL image section after a process exits.
        for attempt in range(20):
            try:
                temporary.cleanup()
                break
            except PermissionError:
                if attempt == 19:
                    raise
                time.sleep(0.25)


if __name__ == '__main__':
    main()

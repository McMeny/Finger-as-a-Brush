"""
Bridge that lets a MATLAB or Simulink controller drive the MuJoCo car.

Only used when you ask for it:
    ros2 run fab_brush drive_drawn_path --demo --controller matlab
    ros2 run fab_brush drive_drawn_path --demo --controller matlab

How it works (lockstep, so runs are repeatable):

    MuJoCo sim (WSL, this file)                  MATLAB / Simulink (Windows)
    ---------------------------                  ---------------------------
    writes the path to matlab/session/path.csv
    listens on UDP port 5010    <---- hello ----  FabSim.connect / FabSimBlock
                                ---- start ---->  (path file, rates, limits)
                                <---- ready ----
    every control tick (50 Hz):
        physics paused          ---- state ---->  x, y, theta, v, t
                                <---- cmd ------  steer (rad) + speed (m/s)
                                                  or drive (-1..1 motor command)
    when finished               ---- stop ----->  reason + results (cost, errors, laps)
    if MATLAB stops early       <---- quit -----  (Stop button, Ctrl+C, controller error)

MATLAB starts the conversation (sends "hello"), so Windows' firewall lets the
replies back in without any setup. Messages are small JSON datagrams.

Command options from MATLAB:
    {"steer": d, "speed": v}   steering angle + target speed; the sim's own PID
                               (same gains as before) tracks the speed
    {"steer": d, "drive": u}   steering angle + raw motor command (-1..1), if you
                               want to do speed control in MATLAB too
"""

import json
import os
import socket
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# The MATLAB files live in src/fab_brush/matlab; when running an installed copy,
# __file__ is under install/, so find the source folder via the workspace.
SESSION_DIR_CANDIDATES = [
    os.path.join(HERE, '..', 'matlab', 'session'),
    os.path.join(HERE, '..', '..', '..', '..', '..', '..', 'src', 'fab_brush', 'matlab', 'session'),
]


def _session_dir():
    for d in SESSION_DIR_CANDIDATES:
        if os.path.isdir(os.path.dirname(os.path.normpath(d))):
            os.makedirs(d, exist_ok=True)
            return os.path.normpath(d)
    d = os.path.join(os.getcwd(), 'matlab_session')
    os.makedirs(d, exist_ok=True)
    return d


def _windows_path(p):
    try:
        return subprocess.run(['wslpath', '-w', p], capture_output=True, text=True,
                              timeout=2).stdout.strip() or p
    except Exception:
        return p


def _wsl_ip():
    try:   # mirrored networking: Windows reaches WSL on localhost
        mode = subprocess.run(['wslinfo', '--networking-mode'], capture_output=True,
                              text=True, timeout=2).stdout
        if 'mirrored' in mode:
            return '127.0.0.1'
    except Exception:
        pass
    try:
        return subprocess.run(['hostname', '-I'], capture_output=True, text=True,
                              timeout=2).stdout.split()[0]
    except Exception:
        return '<WSL IP>'


class BridgeQuit(Exception):
    """MATLAB/Simulink stopped the run (Stop button, Ctrl+C or an error in the controller)."""


class MatlabBridge:
    """UDP link to a MATLAB/Simulink controller (see the module docstring)."""

    def __init__(self, port=5010, ctrl_rate=50.0, reply_timeout=1.0, step_wait=30.0,
                 first_step_wait=300.0, retries=5):
        self.port = port
        self.ctrl_dt = 1.0 / ctrl_rate
        self.reply_timeout = reply_timeout      # resend the state after this long
        self.step_wait = step_wait              # give up on a step after this long
        self.first_step_wait = first_step_wait  # Simulink compiles the model before step 0
        self.retries = retries
        self.peer = None
        self.k = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', port))

    # ------------------------------------------------------------ helpers
    def _send(self, msg):
        self.sock.sendto(json.dumps(msg).encode(), self.peer)

    def _recv(self, timeout):
        self.sock.settimeout(timeout)
        data, addr = self.sock.recvfrom(65535)
        return json.loads(data), addr

    # ------------------------------------------------------------ session
    def connect(self, path, closed, speed, wheelbase=0.16, max_steer=0.5):
        """Write the path, wait for MATLAB to say hello, then hand over the session details."""
        folder = _session_dir()
        path_file = os.path.join(folder, 'path.csv')
        np.savetxt(path_file, path, delimiter=',', header='x,y', comments='', fmt='%.6f')

        print('\n' + '=' * 70)
        print(f'Waiting for MATLAB / Simulink on UDP port {self.port} ...')
        print('In MATLAB (in src/fab_brush/matlab):')
        print('    fab_play            % press Run: MATLAB controller (set s.launch = false)')
        print('    fab_open_simulink   % then press Run in the model: Simulink controller')
        print(f'  (they find this WSL machine automatically; if not, its IP is {_wsl_ip()})')
        print('=' * 70 + '\n')

        while True:   # wait as long as it takes for the hello
            try:
                msg, addr = self._recv(timeout=1.0)
            except socket.timeout:
                continue
            if msg.get('type') == 'hello':
                self.peer = addr
                break

        start = {'type': 'start', 'path_file': _windows_path(path_file),
                 'n_points': int(len(path)), 'closed': bool(closed),
                 'ctrl_dt': self.ctrl_dt, 'speed': float(speed),
                 'wheelbase': wheelbase, 'max_steer': max_steer}
        self._send(start)
        for _ in range(int(30 / self.reply_timeout)):   # up to 30 s for MATLAB to load the path
            try:
                msg, addr = self._recv(self.reply_timeout)
            except socket.timeout:
                continue
            if msg.get('type') == 'hello':   # MATLAB didn't get "start" (lost or late): resend
                self.peer = addr
                self._send(start)
            elif msg.get('type') == 'ready':
                print(f"Connected to {msg.get('name', 'MATLAB')} at {self.peer[0]}.")
                return
        raise TimeoutError('MATLAB said hello but never confirmed "ready".')

    def exchange(self, t, x, y, theta, v):
        """Send the car state, wait for MATLAB's command. Returns a dict with 'steer' and 'speed' or 'drive'."""
        msg = {'type': 'state', 'k': self.k, 't': float(t), 'x': float(x), 'y': float(y),
               'theta': float(theta), 'v': float(v)}
        wait = self.first_step_wait if self.k == 0 else self.step_wait
        for _ in range(max(int(wait / self.reply_timeout), 1)):
            self._send(msg)
            try:
                while True:
                    reply, _ = self._recv(self.reply_timeout)
                    if reply.get('type') == 'quit':
                        raise BridgeQuit(reply.get('reason', 'stopped in MATLAB'))
                    if reply.get('type') == 'cmd' and reply.get('k') == self.k:
                        self.k += 1
                        return reply
                    # anything else (a late duplicate) is ignored
            except socket.timeout:
                continue   # resend the same state; MATLAB answers duplicates again
        raise TimeoutError(f'No reply from MATLAB for control step {self.k} in {wait:.0f} s.')

    def stop(self, reason='done', summary=None):
        """Tell MATLAB the run is over, with the run's results (cost, errors, laps)."""
        if self.peer is not None:
            try:
                self._send({'type': 'stop', 'reason': reason, 'summary': summary or {}})
            except OSError:
                pass
        self.sock.close()


class BridgeController:
    """
    Wraps a MatlabBridge for use inside a physics loop.

    Call it every physics step; it only talks to MATLAB every ctrl_dt seconds
    and holds the last command in between (like a real controller running at
    a fixed rate). Returns (steer, target_speed, drive) where drive is None
    unless MATLAB sent a raw motor command.
    """

    def __init__(self, bridge, physics_dt):
        self.bridge = bridge
        self.every = max(int(round(bridge.ctrl_dt / physics_dt)), 1)
        self.i = 0
        self.steer, self.speed, self.drive = 0.0, 0.0, None

    def __call__(self, t, x, y, theta, v):
        if self.i % self.every == 0:
            cmd = self.bridge.exchange(t, x, y, theta, v)
            self.steer = float(cmd.get('steer', 0.0))
            self.drive = float(cmd['drive']) if cmd.get('drive') is not None else None
            self.speed = float(cmd.get('speed', 0.0))
        self.i += 1
        return self.steer, self.speed, self.drive

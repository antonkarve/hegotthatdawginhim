#!/usr/bin/env python3
"""
Robot data for realistic mission_nav simulation, guided and recorded.

Run by the owner on the Group 9 computer (ROBOT_SESSION_SIM_DATA.md). Three
parts, each optional (--parts):

- A  static: robot standing on the mock arena's start pose, 30 s, full
     lidar. No commands from us.
- B  manual walk: the owner drives the robot with the vendor remote through
     every cell of the mock arena, full lidar. Our software sends nothing
     (launch not started). For offline replay of SLAM, the height slice and
     exploration on real arena scans.
- C  command response, open floor: short moves at 0.1 m/s and 0.4 rad/s
     through our stack (mission_nav launch with robot output, twist_mux,
     locomotion manager), in the normal gait and then, if unlocked, the lab AI
     gait. For the simulated robot's delay, speed and turn rate. Needs P2 G3
     passed. The owner confirms clear space before every move; Ctrl-C stops
     everything (teleop off, lock on, launch stopped).

- W  AI-mode arena walk (owner, 2026-11-21): a still period on the start
     pose, then our launch with the lab AI gait enters the AI state through the
     locomotion manager and the owner drives every cell, stairs included, with
     the vendor remote (manual mode). Records the remote's stick input
     (/handle_state) with the lidar, odometry and command topics, for the
     simulated arena, the AI gait's motion response, terrain effects and SLAM
     heading. The owner logs each cell as it is entered. Exit AI is always sent
     once AI was entered, also on Ctrl-C or error.

Every action is logged with wall time in events.csv; the owner's typed
answers too. Bags use zstd file compression.

    source install/setup.bash
    python3 src/mission_nav/tools/sim_data_session.py --out ~/sim_data --parts ABC
    python3 src/mission_nav/tools/sim_data_session.py --out ~/ai_walk --parts W
"""

import argparse
import datetime
import math
import shutil
import time
import os
import subprocess
import sys

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p2_g3_session as base  # noqa: E402

LIDAR_TOPICS = ['/livox/points', '/livox/imu', '/imu/data', '/leg_odom',
                '/leg_odom2', '/joint_states', '/tf', '/tf_static',
                '/us_publisher/ultrasound_distance']
CMD_TOPICS = ['/cmd_vel', '/simple_cmd', '/cmd_vel/teleop', '/cmd_vel/mux',
              '/mission_nav/pause', '/mission_nav/odom', '/mission/state',
              '/rosout']
STATIC_S = 30.0
MOVE_S = 4.0                     # 0.4 m at 0.1 m/s, 1.6 rad at 0.4 rad/s
SETTLE_S = 3.0                   # still before and after each move
# (name, forward m/s, lateral m/s, turn rad/s); all within the P2 limits
MOVES = [('forward 0.1', 0.1, 0.0, 0.0),
         ('turn left 0.4', 0.0, 0.0, 0.4),
         ('turn right 0.4', 0.0, 0.0, -0.4),
         ('forward 0.05', 0.05, 0.0, 0.0),
         ('arc 0.1 / 0.2', 0.1, 0.0, 0.2)]
AI_OVERRIDES = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'lite3_locomotion',
    'config', 'lab_ai_gait.yaml')
AI_EXIT_CODE = 0x2101052B
WALK_TOPICS = ['/handle_state', '/diagnostics']   # remote sticks, robot status
WALK_SPLIT_BYTES = 500_000_000   # bag split: each piece is compressed when closed
WALK_MIN_FREE_BYTES = 3_000_000_000
WALK_END_STILL_S = 10.0
PROBE_MPS = 0.1                  # mode-check pulse: 0.2 m if obeyed
PROBE_S = 2.0
PROBE_MOVED_FRAC = 0.25          # motion: over 1/4 of the pulse distance (0.05 m)


class Driver(base.Driver):
    """Streams an arbitrary teleop twist instead of a fixed forward speed."""

    def __init__(self) -> None:
        super().__init__()
        self.twist = Twist()
        self.pose = None             # (x, y) from leg odometry, for the mode check
        self.create_subscription(Odometry, '/leg_odom2', self._on_odom, 10)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def _tick(self) -> None:
        if self.teleop_on:
            self._teleop.publish(self.twist)
        if self.lock_release_on:
            self._lock.publish(base.Bool(data=False))


class Session(base.Session):
    """The three parts of the data session."""

    def __init__(self, out: str, auto: bool, time_scale: float) -> None:
        # Same set-up as base.Session, with the twist driver.
        self.out = out
        self.auto = auto
        self.scale = time_scale
        self.floor = True
        self.move_s = MOVE_S
        self.observe_s = base.OBSERVE_FLOOR_S
        self.launch = None
        self.bag = None
        self.launch_count = 0
        self._csv_file = open(os.path.join(out, 'events.csv'), 'w',
                              newline='')
        self._csv = base.csv.writer(self._csv_file)
        self._csv.writerow(['wall_time', 'step', 'kind', 'detail'])
        # No rclpy signal handler: Ctrl-C raises KeyboardInterrupt and leaves
        # the context valid, so cleanup can still publish the lock and exit AI
        # (with rclpy's handler the context was already gone: RCLError,
        # 2026-11-21 part C re-run).
        base.rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.driver = Driver()
        self._executor = base.SingleThreadedExecutor()
        self._executor.add_node(self.driver)
        self._spin = base.threading.Thread(target=self._executor.spin,
                                           daemon=True)
        self._spin.start()

    def start_launch(self, overrides=None) -> None:
        """Start mission_nav with robot output, without SLAM or Nav2."""
        self.launch_count += 1
        log_path = os.path.join(self.out, f'launch_{self.launch_count}.log')
        cmd = ['ros2', 'launch', 'lite3_mission', 'mission_nav.launch.py',
               'robot_output:=true', 'slam:=false', 'nav2:=false']
        # The robot obeys velocity only while the 2 Hz heartbeat runs (P2 G3,
        # 2026-11-20), so every launch here turns it on.
        cmd.append('locomotion_overrides:='
                   f'{overrides or self.heartbeat_overrides()}')
        self.launch = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=open(log_path, 'w'),
            stderr=subprocess.STDOUT, start_new_session=True)
        end = base.time.monotonic() + base.LAUNCH_READY_TIMEOUT_S
        while base.time.monotonic() < end:
            with open(log_path) as f:
                if base.ENABLED_LINE in f.read():
                    self.event('setup', 'launch_ready',
                               f'launch_{self.launch_count} {overrides or ""}')
                    return
            if self.launch.poll() is not None:
                break
            base.time.sleep(0.5)
        raise RuntimeError(f'launch not ready; see {log_path}')

    def heartbeat_overrides(self) -> str:
        """Write a locomotion_manager override that turns the heartbeat on."""
        path = os.path.join(self.out, 'overrides_heartbeat.yaml')
        with open(path, 'w') as f:
            f.write('locomotion_manager:\n  ros__parameters:\n'
                    '    heartbeat_enabled: true\n')
        return path

    def close(self) -> None:
        """Stop spinning, wait for the spin thread, then shut ROS down."""
        self._executor.shutdown()
        self._spin.join(timeout=2.0)
        self.driver.destroy_node()
        base.rclpy.shutdown()
        self._csv_file.close()

    def record(self, name: str, topics, split_bytes: int = 0
               ) -> subprocess.Popen:
        """Start a compressed bag of the given topics (optionally split)."""
        path = os.path.join(self.out, name)
        if os.path.exists(path):
            raise RuntimeError(f'bag folder {path} already exists: use a new '
                               '--out folder')
        log_path = os.path.join(self.out, f'{name}_record.log')
        log = open(log_path, 'w')
        split = ['--max-bag-size', str(split_bytes)] if split_bytes else []
        proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', os.path.join(self.out, name),
             '--compression-mode', 'file', '--compression-format', 'zstd',
             *split, *topics],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        # Tracked in self.bag so safe_stop() also stops it on Ctrl-C or error
        # (an interrupted part A once left its recorder running).
        self.bag = proc
        self.event(name, 'bag_start', ' '.join(topics))
        self.wait(3.0)
        # A recorder that refused to start must stop the part at once (on
        # 2026-11-21 a whole AI walk ran with no recorder: folder existed).
        if proc.poll() is not None:
            with open(log_path) as f:
                reason = f.read().strip()[-300:]
            raise RuntimeError(f'recorder not running: {reason}')
        self.event(name, 'bag_running')
        return proc

    def part_a(self) -> None:
        """Standing still on the start pose."""
        self.event('A', 'step', 'static scan on the start pose')
        self.pause_for('A', 'Robot standing on the mock arena start pose, '
                            'facing the marked forward direction, nobody '
                            'inside the arena.')
        bag = self.record('A_static', LIDAR_TOPICS)
        self.wait(STATIC_S)
        self._stop(bag)
        self.event('A', 'bag_stop')

    def part_b(self) -> None:
        """Owner drives through every cell with the remote."""
        self.event('B', 'step', 'manual walk through the mock arena')
        self.pause_for('B', 'Robot on the start pose again, in manual mode '
                            '(lite3_manual), remote in hand.')
        bag = self.record('B_walk', LIDAR_TOPICS)
        print('  Walk slowly (about the 0.1-0.3 m/s the robot will use) '
              'through every cell, passing near each centre; stop 2 s in '
              'each cell; step up onto and down off every raised tile, '
              'stopping 2 s on top; go into the final cell and face the '
              'opening, without leaving; come back to the start. About 4 '
              'min.', flush=True)
        self.pause_for('B', 'Walk finished, robot standing still.')
        self.wait(2.0)
        self._stop(bag)
        self.event('B', 'bag_stop')
        self.ask('B', 'Order of cells visited (e.g. 0,0 1,0 1,1 ...)?', '')

    def move(self, step: str, name: str, vx: float, vy: float,
             wz: float) -> None:
        """One clear-space-checked move of MOVE_S, then a stop."""
        self.pause_for(step, f'{name}: at least {base.CLEAR_AHEAD_M} m clear '
                             'around the robot? Reposition with the remote if '
                             'needed.')
        self.wait(SETTLE_S)
        self.driver.twist = Twist()
        self.driver.twist.linear.x = vx
        self.driver.twist.linear.y = vy
        self.driver.twist.angular.z = wz
        self.driver.lock_release_on = True
        self.driver.teleop_on = True
        self.event(step, 'cmd_start', f'{name}: vx {vx} vy {vy} wz {wz}')
        self.wait(MOVE_S)
        self.driver.teleop_on = False
        self.event(step, 'cmd_stop', name)
        self.wait(SETTLE_S)
        self.driver.set_lock()

    def responses(self, label: str) -> None:
        """All moves in the current gait."""
        for name, vx, vy, wz in MOVES:
            self.move(f'C-{label}', name, vx, vy, wz)
        self.ask(f'C-{label}', 'Anything unexpected (drift, delay, stumble)?',
                 '')

    def probe(self, step: str) -> str:
        """Send one short forward pulse; return moved / still / no odometry."""
        self.pause_for(step, f'{base.CLEAR_AHEAD_M} m clear in front of the '
                             f'robot? A {PROBE_MPS} m/s pulse follows.')
        self.wait(SETTLE_S)
        before = self.driver.pose
        self.driver.twist = Twist()
        self.driver.twist.linear.x = PROBE_MPS
        self.driver.lock_release_on = True
        self.driver.teleop_on = True
        self.event(step, 'cmd_start', f'probe {PROBE_MPS} m/s for {PROBE_S} s')
        self.wait(PROBE_S)
        self.driver.teleop_on = False
        self.event(step, 'cmd_stop', 'probe')
        self.wait(SETTLE_S)
        self.driver.set_lock()
        after = self.driver.pose
        if before is None or after is None:
            result = 'no odometry'
        else:
            d = math.hypot(after[0] - before[0], after[1] - before[1])
            # Waits shrink with time_scale in --auto-test; so does the pulse.
            moved_m = PROBE_MOVED_FRAC * PROBE_MPS * PROBE_S * self.scale
            result = (f"{'moved' if d > moved_m else 'still'} "
                      f'({d:.2f} m)')
        self.event(step, 'probe_result', result)
        return result

    def mode_step(self, step: str, alias: str, expect: str) -> tuple:
        """One mode: the owner switches it, reports the App and sticks; probe."""
        self.pause_for(step, f'Run {alias} in another window.')
        self.wait(base.STILL_S)
        app = self.ask(step, 'App: mode (auto/manual) and gait?', '')
        sticks = self.ask(step, 'Push the remote sticks briefly: does the '
                                'robot walk? (y/n)', 'n')
        moved = self.probe(step)
        self.event(step, 'expected', expect)
        return app, sticks, moved

    def mode_check(self, mode_only: bool = False) -> None:
        """
        Check manual and auto mode before any gait code (owner, 2026-11-21).

        Documented meaning (Motion Host codes as cited by third parties;
        perception manual 5.2): manual responds to the operator, auto to the
        onboard computer. P2 G3 step 11 disagreed (our velocity obeyed after
        lite3_manual), so each mode is checked with the sticks and a probe.
        """
        self.event('C-mode', 'step', 'mode check before any gait code')
        rows = [('manual', 'lite3_manual', 'sticks drive; probe still'),
                ('auto', 'lite3_auto', 'sticks do not drive; probe moves'),
                ('manual after auto', 'lite3_manual',
                 'sticks drive; probe still (P2 G3 step 11 case)')]
        results = []
        for label, alias, expect in rows:
            results.append((label, expect)
                           + self.mode_step(f'C-mode-{label}', alias, expect))
        print('\nMode check (with our launch and heartbeat running):')
        for label, expect, app, sticks, moved in results:
            print(f'  {label:18s} App {app or "?":14s} sticks {sticks:3s} '
                  f'probe {moved:16s} expected: {expect}')
        self.stop_launch()
        self.event('C-mode', 'launch', 'stopped (heartbeat off)')
        self.wait(base.STILL_S)
        sticks = self.ask('C-mode-no-launch', 'Our launch is stopped. Push the '
                                              'sticks: does the robot walk? '
                                              '(y/n)', 'n')
        self.ask('C-mode-no-launch', 'App: mode (auto/manual)?', '')
        print(f'  launch stopped     sticks {sticks}')
        auto_ok = results[1][4].startswith('moved')
        if mode_only:
            print('\nAUTO MODE ' + ('WORKED: the probe moved the robot.'
                                    if auto_ok else
                                    'DID NOT WORK: the probe did not move '
                                    'the robot.'))
            return
        if not auto_ok and not self.ask(
                'C-mode', 'The probe did not move the robot in auto mode. '
                          'Continue with the gait moves anyway? (y/n)',
                'n').lower().startswith('y'):
            raise RuntimeError('mode check: no motion in auto mode')
        self.start_launch()
        self.check_robot_link()

    def _exit_ai(self, tag: str) -> None:
        """Send exit AI once; on failure tell the owner, never raise."""
        try:
            self.driver._code.publish(base.MotionSimpleCMD(
                cmd_code=AI_EXIT_CODE, size=0, type=0))
            self.event(tag, 'code', 'exit AI 0x2101052B')
            time.sleep(base.STILL_S)
        except Exception as exc:      # never skip the stops that follow
            print(f'  EXIT AI NOT SENT ({exc!r}): exit AI from the App or '
                  'remote.', flush=True)

    def part_d(self) -> None:
        """Mode check only: no gait code and no moves beyond the 2 s probe."""
        self.event('D', 'step', 'mode check only (auto-mode test)')
        for q in [f'Open flat floor, {base.CLEAR_AHEAD_M} m clear ahead, '
                  'nobody within 1 m? (y/n)',
                  'Remote in hand, ready to E-stop? (y/n)']:
            if not self.ask('D', q, 'y').lower().startswith('y'):
                print('Skipping part D: precondition not met.')
                return
        bag = self.record('D_mode', CMD_TOPICS)
        try:
            self.start_launch()
            self.check_robot_link()
            self.mode_check(mode_only=True)
        finally:
            self.driver.teleop_on = False
            self.driver.set_lock()
            self.stop_launch()
            self._stop(bag)
            self.event('D', 'bag_stop')

    def part_c(self) -> None:
        """Command response through our stack, normal gait then AI."""
        self.event('C', 'step', 'command response on open floor')
        for q in ['P2 G3 passed (stop path checked)? (y/n)',
                  f'Open flat floor, {base.CLEAR_AHEAD_M} m clear all round, '
                  'nobody within 1 m? (y/n)',
                  'Remote in hand, ready to E-stop? (y/n)']:
            if not self.ask('C', q, 'y').lower().startswith('y'):
                print('Skipping part C: precondition not met.')
                return
        bag = self.record('C_response', LIDAR_TOPICS + CMD_TOPICS)
        in_ai = False
        try:
            self.start_launch()
            self.check_robot_link()
            self.mode_check()
            # A gait code drops the robot back to manual mode (2026-11-21
            # part C: velocity ignored, remote sticks live), so the gait goes
            # first and lite3_auto after it.
            self.driver.lock_release_on = True
            self.wait(base.STILL_S)
            result = self.driver.set_gait(0)
            self.event('C-normal', 'set_gait', f'0 (REG low) -> {result}')
            self.wait(base.STILL_S)
            self.pause_for('C', 'Now run lite3_auto in another window (after '
                                'the gait change).')
            self.ask('C-normal', 'App: gait and mode (auto/manual)?', '')
            self.responses('normal')
            self.stop_launch()

            if self.ask('C', 'AI mode unlocked on this robot (App)? Run the AI '
                             'part? (y/n)', 'n').lower().startswith('y'):
                self.start_launch(os.path.abspath(AI_OVERRIDES))
                self.check_robot_link()
                # Auto mode cannot be set inside the AI state (spec 2.7), so
                # the robot must be in auto before it enters AI.
                self.pause_for('C', 'Run lite3_auto in another window '
                                    '(before entering AI).')
                self.driver.lock_release_on = True
                self.wait(base.STILL_S)
                # The locomotion manager sends enter AI before it replies,
                # so exit AI is owed from the moment the request goes out.
                in_ai = True
                result = self.driver.set_gait(0)
                self.event('C-ai', 'set_gait', f'0 (lab AI) -> {result}')
                self.wait(base.STILL_S)
                self.ask('C-ai', 'Does the App show the AI state? (y/n)', 'n')
                self.ask('C-ai', 'App: mode (auto/manual)? Do the remote '
                                 'sticks drive it (y/n)?', '')
                self.responses('ai')
                in_ai = False
                self._exit_ai('C-ai')
                self.stop_launch()
        finally:
            if in_ai:
                self._exit_ai('C-ai')
            self.driver.teleop_on = False
            self.driver.set_lock()
            self.stop_launch()
            self._stop(bag)
            self.event('C', 'bag_stop')
        self.pause_for('C', 'Run lite3_manual.')

    def part_w(self) -> None:
        """AI-mode arena walk driven with the remote, stairs included."""
        self.event('W', 'step', 'AI-mode arena walk (remote, manual mode)')
        for q in ['Robot already STANDING (stood up before this step) on '
                  'the start pose (0, 0), facing the slotted cell (1, 0), '
                  'squared to the walls within about 2 deg? It must not move '
                  'during the 30 s still period. (y/n)',
                  'Spotter beside the stairs, nobody on or below them, '
                  'nobody else in the arena? (y/n)',
                  'Remote in hand: stand/sit button ready as E-stop, App '
                  'connected? (y/n)']:
            if not self.ask('W', q, 'y').lower().startswith('y'):
                print('Skipping part W: precondition not met.')
                return
        free = shutil.disk_usage(self.out).free
        self.event('W', 'disk_free', f'{free / 1e9:.1f} GB')
        if free < WALK_MIN_FREE_BYTES and not self.ask(
                'W', f'Only {free / 1e9:.1f} GB free (want '
                     f'{WALK_MIN_FREE_BYTES / 1e9:.0f} GB). Record anyway? '
                     '(y/n)', 'n').lower().startswith('y'):
            return
        bag = self.record('W_ai_walk',
                          LIDAR_TOPICS + CMD_TOPICS + WALK_TOPICS,
                          WALK_SPLIT_BYTES)
        in_ai = False
        try:
            self.event('W', 'still_start', 'start pose, no commands')
            self.wait(STATIC_S)
            self.event('W', 'still_end')

            self.start_launch(os.path.abspath(AI_OVERRIDES))
            self.check_robot_link()
            self.ask('W', 'App: mode (auto/manual) and gait? (manual '
                          'expected)', '')
            self.wait(base.STILL_S)
            # The locomotion manager sends enter AI before it replies, so
            # exit AI is owed from the moment the request goes out.
            in_ai = True
            result = self.driver.set_gait(0)
            self.event('W', 'set_gait', f'0 (lab AI) -> {result}')
            self.wait(base.STILL_S)
            if not self.ask('W', 'Does the App show the AI state? (y/n)',
                            'n').lower().startswith('y'):
                print('No AI state: ending part W (no walk in the normal '
                      'gait).')
                return
            if not self.ask('W', 'Push the sticks gently: does the robot '
                                 'step and move in AI? (y/n)',
                            'n').lower().startswith('y'):
                print('Sticks do not drive in AI: ending part W.')
                return
            print('  In the start cell: turn in place 90 deg left, stop 2 s, '
                  '90 deg right, stop 2 s (clean turn-response data).\n'
                  '  Then walk slowly (about 0.1-0.2 m/s), stopping 2 s near '
                  'each cell centre:\n'
                  '  (0,0) -> (1,0) slots -> (1,1) blocks -> (0,1) props -> '
                  '(1,1) -> (1,2) OSB -> stairs (0,2) up and down -> back '
                  '(1,2) -> (1,1) -> (1,0) -> start (0,0).\n'
                  '  Spotter at the stairs; on the stairs go straight and '
                  'slow. Sit the robot with the stand/sit button if it '
                  'slips.', flush=True)
            while True:
                entry = self.ask('W-walk', "Type the cell just entered "
                                           "(e.g. 1,0), a note (e.g. 'stairs "
                                           "top'), or 'done' when back on the "
                                           "start pose", 'done').strip()
                if entry.lower() == 'done':
                    break
                kind = 'cell' if entry.replace(' ', '').replace(
                    ',', '').replace('-', '').isdigit() else 'note'
                self.event('W-walk', kind, entry)
            self.event('W', 'still_start', 'back on the start pose')
            self.wait(WALK_END_STILL_S)
            self.event('W', 'still_end')
        finally:
            if in_ai:
                self._exit_ai('W')
            self.stop_launch()
            self._stop(bag)
            self.event('W', 'bag_stop')
        self.ask('W', 'Does the App show AI off? (y/n)', '')
        for q in ['How did the AI gait handle the slotted and block terrain '
                  '(slips, stumbles, speed)?',
                  'Stairs: number of steps, step height (m), which side is '
                  'the bottom, and how did the climb and descent go?',
                  'Walls: which cell sides have walls or gaps (or photo '
                  'file name)?',
                  'Height of the OSB floors in (0,0) and (1,2) above the lab '
                  'floor (m)?',
                  'Opening: which side of which cell (past the stairs)?',
                  'Anything unexpected?']:
            self.ask('W', q, '')
        self.pause_for('W', 'Run lite3_manual.')

    def measurements(self) -> None:
        """Hand measurements the simulation needs."""
        self.event('M', 'step', 'hand measurements')
        for q in ['Robot length, nose to tail incl. legs, standing (m)?',
                  'Robot width incl. legs, standing (m)?',
                  'Mock arena wall height (m) and thickness (m)?',
                  'Gaps between wall sections: where and how wide (m)?',
                  'Raised terrain tiles: which cells, height of each (m)? '
                  'Is the start cell raised?',
                  'Mock arena layout: cells present (i,j list), final cell, '
                  'interior walls, props (or photo file name)?',
                  'Opening width at the final cell (m)?']:
            self.ask('M', q, '')


def main() -> int:
    """Run the chosen parts."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--out', default=None)
    ap.add_argument('--parts', default='MABC',
                    help='any of M (measurements), A, B, C, D (mode check '
                         'only), W (AI-mode arena walk); default MABC')
    ap.add_argument('--auto-test', action='store_true',
                    help='agent self-test only; refused unless '
                         'ROS_LOCALHOST_ONLY=1')
    args = ap.parse_args()
    if args.auto_test and os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        print('--auto-test needs ROS_LOCALHOST_ONLY=1 (never on the robot)')
        return 2
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = os.path.expanduser(args.out or f'~/sim_data_{stamp}')
    if os.path.isdir(out) and os.listdir(out):
        print(f'{out} already has files: choose a new --out folder (nothing '
              'is overwritten).')
        return 2
    os.makedirs(out, exist_ok=True)
    session = Session(out, args.auto_test, 0.1 if args.auto_test else 1.0)
    session.event('setup', 'parts', args.parts)
    try:
        for part in args.parts.upper():
            {'M': session.measurements, 'A': session.part_a,
             'B': session.part_b, 'C': session.part_c,
             'D': session.part_d, 'W': session.part_w}[part]()
    except KeyboardInterrupt:
        session.event('end', 'interrupted')
    except Exception as exc:          # stop safely on any failure, then report
        session.event('end', 'error', repr(exc))
        raise
    finally:
        session.safe_stop()
        session.close()
    print(f'\nSession folder: {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

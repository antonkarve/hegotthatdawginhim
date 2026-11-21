#!/usr/bin/env python3
"""
P2 gate G3 (robot lifted), guided and recorded.

Run by the owner on the Group 9 computer, robot on its stand, owner holding
the vendor remote. Follows PLAN_P2_MISSION_NAV.md "G3 procedure": starts the
mission_nav launch with robot output, records a bag of every light topic,
sends each step's command itself (teleop 0.1 m/s only, the pause lock,
set_gait, the two soft emergency stop codes) and logs every action with a
timestamp in events.csv, together with the owner's typed observations.
p2_g3_analyse.py then computes the delays from /joint_states.

Child processes (bag recorder, launch) get stdin from /dev/null: Humble's
`ros2 bag record` takes over an inherited terminal for its keyboard controls,
after which input() here fails with EOFError (seen on the robot, 2026-11-20).

Never sends AI, jump, stunt or action codes. Ctrl-C at any point stops
teleop, sets the lock and shuts everything down. The robot is always stopped
before a question is asked.

--floor (owner-approved 2026-11-19, no stand available): robot on open
floor; every motion lasts MOVE_FLOOR_S, the owner confirms clear space
before each motion, and observation windows with the command still
streaming are shortened.

    source install/setup.bash
    python3 src/mission_nav/tools/p2_g3_session.py --floor --out ~/robot_session/p2_g3
"""

import argparse
import csv
import datetime
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Optional

from geometry_msgs.msg import Twist
from lite3_mission_nav_interfaces.srv import SetGait
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from transfer_interfaces.msg import MotionSimpleCMD

TELEOP_MPS = 0.1
PUBLISH_HZ = 10.0
MOVE_S = 4.0                     # teleop time before a stop test (lifted)
OBSERVE_S = 4.0                  # time to watch after a stop event (lifted)
MOVE_FLOOR_S = 2.0               # floor: 0.2 m per motion at TELEOP_MPS
OBSERVE_FLOOR_S = 3.0            # floor: watch time while teleop may still stream
CLEAR_AHEAD_M = 1.5              # floor: free space asked for before each motion
LOCK_SILENCE_S = 6.0             # covers mission control's 1 Hz lock and the 3 s timeout
STILL_S = 2.0                    # legs still before set_gait (stopped_hold_s 0.5 + margin)
BUTTONS_S = 10.0
STOP_CODES = [('0x21020C0E', 0x21020C0E), ('0x21010C0E', 0x21010C0E)]
BAG_EXCLUDE = r'livox/points|livox/lidar|image|camera|points|/scan|/map'
ENABLED_LINE = 'robot output ENABLED'
LAUNCH_READY_TIMEOUT_S = 60.0
SHUTDOWN_WAIT_S = 15.0
SERVICE_TIMEOUT_S = 5.0
# The robot side (System Computer, domain 65) is reached through a domain
# bridge that subscribes on domain 9 only once a publisher exists here, so
# this is checked after the launch, not in session_checks.py.
ROBOT_CMD_TOPICS = ['/cmd_vel', '/simple_cmd']
OWN_NODES = {'rosbag2_recorder', 'p2_g3_session', 'locomotion_manager',
             'twist_mux', 'mission_control'}
BRIDGE_WAIT_S = 15.0


class Driver(Node):
    """Publishes the test commands; teleop and lock release are streamed."""

    def __init__(self) -> None:
        super().__init__('p2_g3_session')
        self.teleop_on = False
        self.lock_release_on = False
        self._teleop = self.create_publisher(Twist, '/cmd_vel/teleop', 10)
        self._lock = self.create_publisher(Bool, '/mission_nav/pause', 10)
        self._code = self.create_publisher(MotionSimpleCMD, '/simple_cmd', 10)
        self._gait = self.create_client(SetGait, '/mission_nav/set_gait')
        self.create_timer(1.0 / PUBLISH_HZ, self._tick)

    def _tick(self) -> None:
        if self.teleop_on:
            msg = Twist()
            msg.linear.x = TELEOP_MPS
            self._teleop.publish(msg)
        if self.lock_release_on:
            self._lock.publish(Bool(data=False))

    def set_lock(self) -> None:
        """Stop releasing and publish the lock a few times."""
        self.lock_release_on = False
        for _ in range(3):
            self._lock.publish(Bool(data=True))

    def send_stop_code(self, code: int) -> None:
        """Publish one soft emergency stop code (only the two in STOP_CODES)."""
        assert code in [c for _, c in STOP_CODES]
        self._code.publish(MotionSimpleCMD(cmd_code=code, size=0, type=0))

    def robot_subscribers(self, topic: str) -> list:
        """Names of subscribers on topic that are not ours or the bag."""
        return sorted({i.node_name for i in
                       self.get_subscriptions_info_by_topic(topic)
                       if i.node_name not in OWN_NODES})

    def set_gait(self, gait: int) -> str:
        """Call set_gait and return 'success' or the error string."""
        if not self._gait.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
            return 'service_unavailable'
        future = self._gait.call_async(SetGait.Request(gait=gait))
        end = time.monotonic() + SERVICE_TIMEOUT_S
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not future.done():
            return 'timeout'
        res = future.result()
        return 'success' if res.success else res.error


class Session:
    """One guided G3 run."""

    def __init__(self, out: str, auto: bool, time_scale: float,
                 floor: bool = False, heartbeat: bool = False) -> None:
        self.heartbeat = heartbeat
        self.out = out
        self.auto = auto
        self.scale = time_scale
        self.floor = floor
        self.move_s = MOVE_FLOOR_S if floor else MOVE_S
        self.observe_s = OBSERVE_FLOOR_S if floor else OBSERVE_S
        self.launch: Optional[subprocess.Popen] = None
        self.bag: Optional[subprocess.Popen] = None
        self.launch_count = 0
        self._csv_file = open(os.path.join(out, 'events.csv'), 'w', newline='')
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(['wall_time', 'step', 'kind', 'detail'])
        rclpy.init()
        self.driver = Driver()
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.driver)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

    # --- logging and interaction ---------------------------------------
    def event(self, step: str, kind: str, detail: str = '') -> None:
        """Log an event with the current wall time (same clock as the bag)."""
        self._csv.writerow([f'{time.time():.6f}', step, kind, detail])
        self._csv_file.flush()
        print(f'  [{step}] {kind} {detail}'.rstrip(), flush=True)

    def ask(self, step: str, question: str, default: str = '') -> str:
        """Ask the owner; the answer is logged."""
        if self.auto:
            answer = default
        else:
            answer = input(f'  >> {question} ').strip() or default
        self.event(step, 'answer', f'{question} = {answer}')
        return answer

    def pause_for(self, step: str, instruction: str) -> None:
        """Wait for the owner to do something by hand and press Enter."""
        if not self.auto:
            input(f'  >> {instruction} Press Enter when done. ')
        self.event(step, 'operator', instruction)

    def wait(self, seconds: float) -> None:
        """Sleep, shortened by time_scale in automatic test mode."""
        time.sleep(seconds * self.scale)

    # --- processes -------------------------------------------------------
    def start_bag(self) -> None:
        """Record every topic except point clouds, images and maps."""
        log = open(os.path.join(self.out, 'bag_record.log'), 'w')
        self.bag = subprocess.Popen(
            ['ros2', 'bag', 'record', '-a', '-x', BAG_EXCLUDE,
             '-o', os.path.join(self.out, 'bag')],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        self.event('setup', 'bag_start')

    def start_launch(self, overrides: Optional[str] = None) -> None:
        """Start mission_nav with robot output and wait for the enabled line."""
        self.launch_count += 1
        log_path = os.path.join(self.out, f'launch_{self.launch_count}.log')
        cmd = ['ros2', 'launch', 'lite3_mission', 'mission_nav.launch.py',
               'robot_output:=true', 'slam:=false']
        if overrides:
            cmd.append(f'locomotion_overrides:={overrides}')
        self.launch = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=open(log_path, 'w'),
            stderr=subprocess.STDOUT, start_new_session=True)
        end = time.monotonic() + LAUNCH_READY_TIMEOUT_S
        while time.monotonic() < end:
            with open(log_path) as f:
                if ENABLED_LINE in f.read():
                    self.event('setup', 'launch_ready',
                               f'launch_{self.launch_count} {overrides or ""}')
                    return
            if self.launch.poll() is not None:
                break
            time.sleep(0.5)
        raise RuntimeError(f'launch not ready; see {log_path}')

    def check_robot_link(self) -> None:
        """Stop unless the robot side subscribes to both command topics."""
        end = time.monotonic() + BRIDGE_WAIT_S * self.scale
        found: dict = {}
        while time.monotonic() < end:
            found = {t: self.driver.robot_subscribers(t)
                     for t in ROBOT_CMD_TOPICS}
            if all(found.values()):
                break
            time.sleep(0.5)
        for topic, names in found.items():
            self.event('1', 'robot_subscribers',
                       f'{topic}: {", ".join(names) or "none"}')
        missing = [t for t, names in found.items() if not names]
        if missing:
            raise RuntimeError('no robot-side subscriber on '
                               f'{", ".join(missing)}: commands would not '
                               'reach the robot')

    @staticmethod
    def _stop(proc: Optional[subprocess.Popen]) -> None:
        if proc is None or proc.poll() is not None:
            return
        for sig, wait_s in [(signal.SIGINT, SHUTDOWN_WAIT_S),
                            (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)]:
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=wait_s)
                return
            except subprocess.TimeoutExpired:
                continue
            except ProcessLookupError:
                return

    def stop_launch(self) -> None:
        """Stop the mission_nav launch."""
        self._stop(self.launch)
        self.launch = None

    def safe_stop(self) -> None:
        """
        Teleop off, lock on, launch and bag stopped.

        The lock is best effort: after Ctrl-C rclpy's own handler may already
        have shut the context down, and a failed publish must never stop the
        launch and the recorder from being stopped. Stopping the launch stops
        robot output (zero velocity at shutdown) and the heartbeat.
        """
        self.driver.teleop_on = False
        try:
            self.driver.set_lock()
            time.sleep(0.5)
        except Exception as exc:          # context gone after Ctrl-C
            print(f'  (lock not published: {exc!r})', flush=True)
        self.stop_launch()
        self._stop(self.bag)
        self.event('end', 'safe_stop')

    def close(self) -> None:
        """Shut ROS down and close the log."""
        self._executor.shutdown()
        self.driver.destroy_node()
        rclpy.shutdown()
        self._csv_file.close()

    # --- helpers for the steps ------------------------------------------
    def move(self, step: str) -> None:
        """Release the lock and stream teleop; logged as an expected start."""
        if self.floor:
            self.pause_for(step, f'Floor: at least {CLEAR_AHEAD_M} m clear in '
                                 'front of the robot? Reposition it with the '
                                 'remote if needed.')
        self.driver.lock_release_on = True
        self.driver.teleop_on = True
        self.event(step, 'cmd_start', f'teleop {TELEOP_MPS} m/s')

    def write_overrides(self, moving_mode: bool, heartbeat: bool) -> str:
        """Write a locomotion_manager override file for the gait fallback."""
        path = os.path.join(self.out, f'overrides_{int(moving_mode)}{int(heartbeat)}.yaml')
        with open(path, 'w') as f:
            f.write('locomotion_manager:\n  ros__parameters:\n'
                    f'    send_moving_mode: {str(moving_mode).lower()}\n'
                    f'    heartbeat_enabled: {str(heartbeat).lower()}\n')
        return path

    def gait_round(self, step: str) -> bool:
        """set_gait 2 then 0 with the legs still; True if both changed."""
        self.driver.teleop_on = False
        self.wait(STILL_S)
        changed = True
        for gait, name in [(2, 'RUG general obstacle'), (0, 'REG low speed')]:
            result = self.driver.set_gait(gait)
            self.event(step, 'set_gait', f'{gait} ({name}) -> {result}')
            seen = self.ask(step, f'Did the App show the gait change to {name}? (y/n)', 'y')
            changed = changed and result == 'success' and seen.lower().startswith('y')
            self.wait(STILL_S)
        return changed

    # --- the procedure --------------------------------------------------
    def halt(self, step: str) -> None:
        """Stop streaming teleop, so the robot is still before a question."""
        self.driver.teleop_on = False
        self.event(step, 'cmd_stop', 'teleop off')
        self.wait(STILL_S)

    def run(self) -> None:
        """Steps 1-14 of the G3 procedure."""
        if self.floor:
            print('\nP2 G3 on the floor (no stand). Open flat floor, '
                  'remote in hand.')
            setup = (f'Robot standing on open flat floor, at least '
                     f'{CLEAR_AHEAD_M} m clear in front and nobody within 1 m? (y/n)')
        else:
            print('\nP2 G3 lifted test. Robot on its stand, legs free, '
                  'remote in hand.')
            setup = 'Robot on its stand with all legs off the ground? (y/n)'
        for q in [setup,
                  'You hold the vendor remote, ready to E-stop? (y/n)',
                  'Group 10 told and not controlling the robot? (y/n)']:
            if not self.ask('0', q, 'y').lower().startswith('y'):
                print('Stopping: precondition not met.')
                return
        self.ask('0', 'Robot state at start from the App (gait, AI on/off)?',
                 'unknown')

        self.start_bag()
        self.wait(3.0)
        self.event('1', 'step', 'launch with robot output')
        # --heartbeat: the robot obeys velocity only while the 2 Hz heartbeat
        # runs (P2 G3, 2026-11-20), so it is on from the first launch.
        self.start_launch(self.write_overrides(False, True)
                          if self.heartbeat else None)
        self.check_robot_link()

        self.event('2', 'step', 'autonomous mode')
        self.pause_for('2', 'In another window run lite3_auto.')

        self.event('3-4', 'step', 'lock released, slow forward')
        self.move('4')
        self.wait(self.move_s)
        self.halt('4')
        self.ask('4', 'Did the legs step? (y/n)', 'y')

        self.event('5', 'step', 'lock set while moving')
        self.move('5')
        self.wait(self.move_s)
        self.driver.set_lock()
        self.event('5', 'expect_stop', 'lock set')
        self.wait(self.observe_s)
        self.halt('5')
        self.ask('5', 'Did the legs stop? (y/n)', 'y')

        self.event('6', 'step', 'source stopped while moving')
        self.move('6')
        self.wait(self.move_s)
        self.driver.teleop_on = False
        self.event('6', 'expect_stop', 'teleop source stopped')
        self.wait(self.observe_s)
        self.ask('6', 'Did the legs stop? (y/n)', 'y')

        self.event('7', 'step', 'lock publisher silent while moving')
        self.move('7')
        self.wait(self.move_s)
        self.driver.lock_release_on = False
        self.event('7', 'expect_stop',
                   'lock release stopped (mission control re-locks at 1 Hz; '
                   'timeout 3 s)')
        self.wait(LOCK_SILENCE_S)
        self.halt('7')
        self.ask('7', 'Did the legs stop? (y/n)', 'y')

        self.event('8', 'step', 'gait switches from a stop')
        self.driver.lock_release_on = True
        needed = 'none'
        if not self.gait_round('8'):
            for moving_mode, heartbeat, label in [
                    (True, False, 'send_moving_mode'),
                    (True, True, 'send_moving_mode + heartbeat_enabled')]:
                self.event('8', 'retry', label)
                self.stop_launch()
                self.start_launch(self.write_overrides(moving_mode, heartbeat))
                self.driver.lock_release_on = True
                if self.gait_round('8'):
                    needed = label
                    break
            else:
                needed = 'no setting worked'
        self.event('8', 'result', f'P2-D12 setting needed: {needed}')

        self.event('9', 'step', 'stairs gait must be refused')
        result = self.driver.set_gait(1)
        self.event('9', 'set_gait', f'1 (stairs) -> {result}')

        for name, code in STOP_CODES:
            self.event('10', 'step', f'soft emergency stop {name}')
            self.move('10')
            self.wait(self.move_s)
            self.driver.send_stop_code(code)
            self.event('10', 'expect_stop', f'stop code {name}')
            self.wait(self.observe_s)
            self.halt('10')
            self.ask('10', f'Did {name} stop the robot? (y/n)', 'n')
            self.ask('10', 'What did the robot do, and how did you recover it?',
                     '')
            self.pause_for('10', 'Recover the robot to standing (App) and run '
                                 'lite3_auto again if needed.')

        self.event('11', 'step', 'manual mode')
        self.pause_for('11', 'Run lite3_manual.')
        self.move('11')
        self.wait(self.move_s)
        self.halt('11')
        self.ask('11', 'Did the legs move from our commands in manual mode? (y/n)',
                 'n')
        self.ask('11', 'What happened when you moved the remote sticks?', '')

        self.event('12', 'step', 'App and remote topics')
        self.event('12', 'baseline_start')
        self.wait(BUTTONS_S)
        self.event('12', 'baseline_end')
        self.pause_for('12', f'Get ready to press App and remote buttons for '
                             f'{BUTTONS_S:.0f} s (no driving).')
        self.event('12', 'buttons_start')
        print(f'  Press buttons now for {BUTTONS_S:.0f} s.', flush=True)
        self.wait(BUTTONS_S)
        self.event('12', 'buttons_end')

        self.event('13', 'step', 'our stream stops while moving')
        if self.floor:
            print('  Step 13 stops our whole launch while the robot walks. If '
                  'it keeps walking afterwards, stop it at once with the '
                  'remote (or lite3_manual).', flush=True)
        self.pause_for('13', 'Run lite3_auto.')
        self.move('13')
        self.wait(self.move_s)
        self.stop_launch()
        self.event('13', 'expect_stop', 'mission_nav launch stopped')
        self.wait(self.observe_s)
        self.halt('13')
        self.ask('13', 'Did the robot keep moving after our launch stopped? (y/n)',
                 'n')

        self.event('14', 'step', 'manual mode')
        self.pause_for('14', 'Run lite3_manual.')


def main() -> int:
    """Run the guided session and the analysis."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--out', default=None)
    ap.add_argument('--floor', action='store_true',
                    help='robot on the floor, no stand: short motions, '
                         'clear-space check before each')
    ap.add_argument('--heartbeat', action='store_true',
                    help='send the 2 Hz heartbeat from the first launch '
                         '(needed for the robot to obey velocity)')
    ap.add_argument('--auto-test', action='store_true',
                    help='agent self-test only: default answers, short waits; '
                         'refused unless ROS_LOCALHOST_ONLY=1')
    args = ap.parse_args()
    if args.auto_test and os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        print('--auto-test needs ROS_LOCALHOST_ONLY=1 (never on the robot)')
        return 2
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = os.path.expanduser(args.out or f'~/p2_g3_{stamp}')
    os.makedirs(out, exist_ok=True)
    session = Session(out, args.auto_test, 0.25 if args.auto_test else 1.0,
                      floor=args.floor, heartbeat=args.heartbeat)
    session.event('setup', 'mode', ('floor' if args.floor else 'lifted')
                  + (' heartbeat' if args.heartbeat else ''))
    try:
        session.run()
    except KeyboardInterrupt:
        session.event('end', 'interrupted')
    except Exception as exc:          # stop safely on any failure, then report
        session.event('end', 'error', repr(exc))
        raise
    finally:
        session.safe_stop()
        session.close()
    analyse = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           'p2_g3_analyse.py')
    subprocess.run([sys.executable, analyse, out], check=False)
    print(f'\nSession folder: {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

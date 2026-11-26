# `rr manual-mode` hangs at the alias step (2026-11-26)

From: launch_seq (WS). To: mission_nav (Luke) and the agent working for him.

What happened on the robot, what causes it, and a proposed fix in `src/mission_nav/tools/run_robot.sh`. That file is mission_nav's, so per AGENTS.md 3 this is a proposal only: Luke decides and edits.

## 1. What happened

On the robot, 2026-11-26, about 14:13 UTC, with the stack up (`rr up` READY):

- **`rr manual-mode` hung.** It printed `our output off (rr manual):`, `pub line: cmd_code 553716738 (6 messages at 2 Hz)` and `alias: lite3_manual`, then never returned.
- **The manual mode itself arrived.** `mission_control` logged `mission state: MANUAL` (`manual: manual service`) at 14:13:58.
- **The process list after more than 6 min** showed both the timeout and the shell it should have stopped still alive:

  ```
  79958  06:20  pts/3  /bin/bash .../run_robot.sh manual-mode
  80068  06:13  pts/3  timeout 20 bash -ic lite3_manual
  80071  06:13  pts/3  bash -ic lite3_manual
  ```

- **Ctrl+C did not stop it.** The operator pressed it several times.
- **The commands typed after it never ran.** The operator had typed `rr auto-mode` and `rr launch-align`, which stayed waiting as typed text. LAUNCH_ALIGN was never entered.
- **Only closing the ssh terminal ended it.**

## 2. Cause

Two things combine. Both were checked on a laptop with ROS 2 Humble.

1. **`ros2 topic pub --once` waits for a subscriber with no time limit.**
   - In Humble, `-w/--wait-matching-subscriptions` defaults to 1 with `--once` (`ros2 topic pub --help`).
   - With no subscriber on the topic it never publishes and never exits. Laptop test: `timeout 20 ros2 topic pub --once /lstest std_msgs/msg/Empty "{}"` was ended by the timeout at 20 s (exit 124).
   - The robot's `lite3_manual` alias is `ros2 topic pub /simple_cmd ... --once`.
2. **`timeout 20` does not end an interactive `bash -ic` on a terminal.**
   - An interactive bash ignores SIGTERM, which is `timeout`'s default signal.
   - With job control (`-i` on a tty), the bash puts its command in its own process group. So neither `timeout`'s signal nor the operator's Ctrl+C reach the hung `ros2 topic pub` reliably.
   - Laptop test without a tty: even `timeout -s KILL 3 bash -ic 'sleep 12'` left the `sleep 12` running.

**Why the alias found no subscriber, when the 6-message pub line just before it did:** still UNVERIFIED. Two candidates:
- (a) `bash -ic` reads `~/.bashrc`, which might set a different ROS environment. **Ruled out (robot, 15:33 UTC):** `~/.bashrc` sets only `ROS_DOMAIN_ID=9` and sources `/opt/ros/humble`, `~/lite3_ws`, `~/ros2_ws` and our workspace. It sets no `ROS_LOCALHOST_ONLY`, no `FASTRTPS_*` and no `RMW_*`, so the alias inherits `rr`'s domain and DDS profile.
- (b) The domain bridge subscribes on domain 9 only while something publishes there (your history, 2026-11-18). After the pub line ended, it may not have re-subscribed in time for the new publisher. **Most likely.** To check it on the robot: run `ros2 topic info -v /simple_cmd` right after `rr manual-mode` ends, and see whether `lite3_domain_bridge_9` is still listed as a subscriber.

## 3. Proposed fix (`run_robot.sh`, `mode()`)

The pub line already sends the mode code 6 times, and that is what changed the mode in this case. The alias step only needs to be unable to hang:

```diff
-  timeout 20 bash -ic "$alias" 2>&1 | grep -v "no job control\|cannot set terminal process group" | tail -5
+  # The alias is "ros2 topic pub --once", which waits for a subscriber with
+  # no limit, and an interactive bash ignores timeout's SIGTERM: kill hard,
+  # with no terminal for the alias to take.
+  timeout -k 3 15 bash -ic "$alias" < /dev/null 2>&1 \
+    | grep -v "no job control\|cannot set terminal process group" | tail -5
+  pkill -f "topic pub /simple_cmd.*--once" 2>/dev/null || true
```

- `< /dev/null` and the pipe leave the alias no terminal, so no job control and no terminal takeover.
- `-k 3` sends SIGKILL 3 s after the SIGTERM is ignored.
- The `pkill` ends a `ros2 topic pub` left behind by the killed bash.

A simpler alternative: drop the alias step and keep only the pub line, if the pub line alone is known to switch the mode. The log above suggests it does, but that is for you to confirm on the robot.

## 4. Workaround until then (operator)

If `rr manual-mode` or `rr auto-mode` stops after printing `alias: lite3_...`, the mode code has already been sent by then. Do this:

1. Open a second terminal and ssh into the robot.
2. Run:

   ```bash
   pkill -KILL -f "bash -ic lite3_"; pkill -f "topic pub /simple_cmd"
   ```

3. The first terminal returns to its prompt. Check the mode in the App.
4. Type each `rr` command on its own, and wait for the prompt before the next.

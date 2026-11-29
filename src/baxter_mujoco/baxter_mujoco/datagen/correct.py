"""Collect corrections in sim as the robot's were collected: the policy runs, and the scripted expert
takes over when it fails, its span marked on /teleop/{arm}/takeover.

The bags are the robot's correction rollouts in form, so the same path exports and trains them:
adapt corrections SESSION --whole, adapt lerobot --intervention (the per-frame intervention flag), and
train.py --corrections_skip_before. Needs what evaluate.py needs plus the RethoughtAI recorder, as
generate.py does:

    scripts/run_sim_teleop.sh --cup --cameras --left --policy     # sim, cameras, RViz, teleop
    scripts/run_inference --NAME STEP                             # RethoughtAI: not started
    uv run --group ros python -m baxter_mujoco.datagen.correct --task cup --region ood \\
        --seeds 3000-3999 --corrections 20 --out corrections.jsonl

Each attempt is one recording from home to home. The policy drives until it succeeds or the first
takeover trigger (`trigger`): no progress for TAKEOVER_STALL s, the gripper closed MISS s without
holding the cup (closing on air beside it, the robot's failure), the cup lost outside the container,
or the policy's --timeout. The expert then replans from the state the sim reports (Task.replan, as the
expert labels do) and finishes, takeover true throughout. A recording ending with the cup in the
container is saved, else discarded; a policy success has no takeover, and the export drops it as it
drops a robot rollout nobody corrected. Collection stops once --corrections saved attempts have one.
One JSON line per attempt; seeds already in --out are skipped, so a rerun resumes.

Human time on the robot is the person's: here it is the takeover's duration (takeover_s), against a
demonstration's full length, so corrections and demos compare per second of expert driving.
"""

import argparse
import json
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from std_msgs.msg import Bool

from baxter_mujoco import scenes
from baxter_mujoco.datagen.evaluate import SAMPLE, TIMEOUT, Evaluator, seed_list
from baxter_mujoco.datagen.expert import STRETCH
from baxter_mujoco.datagen.generate import TASKS, conditions
from baxter_mujoco.datagen.motion import PolicyArm
from baxter_mujoco.datagen.navigator import Navigator
from baxter_mujoco.datagen.outcome import CLOSED, Attempt

TAKEOVER_STALL = 2.0  # s without progress: a person steps in sooner than the evaluator's STALL gives up
MISS = 2.5  # s closed without the cup held: the expert's grasp (a 1.16 s close hold, then a slow lift) takes about 1.2
FLAG_RATE = 20.0  # Hz, /teleop/{arm}/takeover, as the teleop publishes it every cycle


def trigger(score, elapsed, timeout):
    """Why the expert takes over now, or None: `score` the attempt so far, `elapsed` s since engage."""
    if score.stalled(TAKEOVER_STALL):
        return 'stalled'
    t = np.array(score.t)
    if len(t) and t[-1] - t[0] >= MISS:
        window = t >= t[-1] - MISS
        if np.all(np.array(score.grip)[window] < CLOSED) and not np.any(np.array(score.held)[window]):
            return 'missed grasp'
    losses = score.losses()
    if losses and not score.held[-1] and not score.over[-1]:
        return 'dropped in transit' if losses[-1][1] == 'drop' else 'released outside'
    if elapsed >= timeout:
        return 'timeout'
    return None


class Corrector(Evaluator):
    def __init__(self, node, task, arm='left', home_topic='/vive/right/b_button', cup_color='blue'):
        super().__init__(node, task, arm, home_topic, cup_color)
        self.expert, self.navigator = PolicyArm(node, arm, home_topic), Navigator(node)
        self.taking = False
        self._flag = node.create_publisher(Bool, f'/teleop/{arm}/takeover', 10)
        threading.Thread(target=self._stream_flag, daemon=True).start()

    def _stream_flag(self):
        while True:
            self._flag.publish(Bool(data=self.taking))
            time.sleep(1 / FLAG_RATE)

    def require_policy(self, timeout):
        super().require_policy(timeout)
        time.sleep(2.0)  # discovery
        if self._flag.get_subscription_count() == 0:
            raise RuntimeError(f'nothing records {self._flag.topic_name}: is the recorder up?')
        if self.node.count_publishers(self._flag.topic_name) > 1:
            raise RuntimeError(f'another node publishes {self._flag.topic_name}: is the teleop in takeover mode?')

    def take_over(self, home, layout):
        """The expert from the state now to the end of the task; its duration in s, or None (no plan)."""
        tcp = self.expert.tcp()
        replan = self.task.replan(tcp, 1.0 - self.grip.position / 100.0, self.scene.poses(), home, layout)
        if replan is None:
            return None
        start = time.monotonic()
        self.taking = True
        try:
            self.expert.grip = replan.grip
            # engage on the current pose (the target maps 1:1 onto the TCP), then finish a close or open
            self.expert.hold(tcp, max(0.5, STRETCH * replan.wait))
            self.expert.follow(replan.waypoints, tcp)
        finally:
            self.taking = False
        return time.monotonic() - start

    def correct(self, seed, layout, lighting, timeout):
        park_failed = self.prepare(seed, layout, lighting)
        home = self.expert.tcp()
        self.navigator.press('record')
        self.set_engaged(True)
        score, start, reason = Attempt(self.task, layout), time.monotonic(), None
        while True:
            score.add(time.monotonic() - start, *self.sample())
            if score.done() == 'success' or (reason := trigger(score, score.t[-1], timeout)):
                break
            time.sleep(max(0.0, start + len(score.t) / SAMPLE - time.monotonic()))
        policy_s = time.monotonic() - start
        self.set_engaged(False)
        takeover_s = self.take_over(home, layout) if reason else None
        self.navigator.press('record')
        time.sleep(0.5)
        success = self.task.success(layout, self.scene.objects())
        self.navigator.press('save' if success else 'discard')
        row = {
            'seed': seed,
            'saved': bool(success),
            'trigger': reason,
            'policy': score.outcome(stalled=reason == 'stalled'),
            'policy_s': round(policy_s, 2),
            'takeover_s': None if takeover_s is None else round(takeover_s, 2),
            'no_plan': bool(reason) and takeover_s is None,
        }
        if park_failed:
            row['park_failed'] = park_failed
        return {**row, 'layout': [round(float(v), 4) for v in layout]}

    def collect(self, seeds, out, corrections, timeout=TIMEOUT, randomize_lighting=True, ready=900.0):
        out = Path(out)
        rows = [json.loads(line) for line in out.read_text().splitlines() if line.strip()] if out.exists() else []
        done, have = {r['seed'] for r in rows}, sum(r['saved'] and r['takeover_s'] is not None for r in rows)
        print(f'{have} of {corrections} corrections already in {out}', flush=True)
        if have >= corrections:
            return
        self.require_policy(ready)
        out.parent.mkdir(parents=True, exist_ok=True)
        for seed in (s for s in seeds if s not in done):
            layout, lighting = next(conditions(self.task, seed, randomize_lighting))
            row = self.correct(seed, layout, lighting, timeout)
            with out.open('a') as f:
                f.write(json.dumps(row) + '\n')
            have += row['saved'] and row['takeover_s'] is not None
            what = f'takeover ({row["trigger"]}, {row["takeover_s"]} s)' if row['trigger'] else 'policy success'
            print(f'seed {seed}: {what}, {"saved" if row["saved"] else "discarded"} ({have}/{corrections})', flush=True)
            if have >= corrections:
                break
        else:
            print(f'seeds ran out at {have} of {corrections} corrections', flush=True)
        self.go_home()


def main():
    parser = argparse.ArgumentParser(description='Collect corrections: the policy runs, the expert takes over')
    parser.add_argument('--task', choices=sorted(TASKS), required=True)
    parser.add_argument('--seeds', type=seed_list, required=True, help='e.g. 3000-3999; tried in order')
    parser.add_argument('--corrections', type=int, required=True, help='stop at this many saved takeovers')
    parser.add_argument('--out', required=True, help='JSON lines, one per attempt (appended)')
    parser.add_argument('--arm', default='left')
    parser.add_argument('--timeout', type=float, default=TIMEOUT, help="s of the policy's before a takeover")
    parser.add_argument('--ready-timeout', type=float, default=900.0, help='s to wait for the policy server')
    parser.add_argument('--lab-lighting', action='store_true', help="the lab's lighting, not the seed's")
    parser.add_argument('--cup-color', choices=sorted(scenes.CUP_COLORS), default='blue')
    parser.add_argument('--region', choices=sorted(scenes.REGIONS), help='as the generator and evaluator')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=['correct', *ros_args])
    node = rclpy.create_node('correct')
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    Corrector(node, type(TASKS[args.task])(args.region), args.arm, cup_color=args.cup_color).collect(
        args.seeds, args.out, args.corrections, args.timeout, not args.lab_lighting, args.ready_timeout
    )
    rclpy.shutdown()


if __name__ == '__main__':
    main()

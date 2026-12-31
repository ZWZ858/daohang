#!/usr/bin/env python3
"""Task 3: waypoint navigation through the upstream SMBU follow_waypoints action.

The route comes from config/nav_tasks.yaml (task3.waypoints) and is executed by the
upstream Nav2 waypoint_follower built into pb2025_nav_bringup (no custom
controller or planner). This script only:
  - sends the FollowWaypoints goal (all poses in the same frame, map),
  - watches feedback.current_waypoint to time each leg,
  - enforces the shared per-waypoint timeout: on timeout it cancels the goal so
    the robot stops in place and no further waypoints are attempted,
  - waits for the base to settle, samples TF, and writes a JSON record with each
    waypoint's result, position error, yaw error, duration and the overall result.

Stop-on-failure: the upstream waypoint_follower is configured with
stop_on_failure: true (see scripts/apply_sim_tf_overlay.sh), so if a waypoint
fails the follower stops at that waypoint, returns the failed index in
missed_waypoints and does not continue.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


def status_name(code):
    return STATUS_NAMES.get(code, 'CODE_%s' % code)


class Task3Node(Node):
    def __init__(self, cfg):
        overrides = [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        super().__init__('nav_task3_waypoints', parameter_overrides=overrides)
        self.cfg = cfg
        self.nav = cfg['navigation']
        self.xy_tol = float(self.nav['xy_tolerance'])
        self.yaw_tol = float(self.nav['yaw_tolerance'])
        self.timeout = float(self.nav['goal_timeout'])
        self.base_frame = str(self.nav['robot_base_frame'])
        self.goal_frame = str(self.nav['goal_frame'])
        self.settle_timeout = float(self.nav['settle_timeout'])
        self.settle_linear_eps = float(self.nav['settle_linear_eps'])
        self.settle_yaw_eps = float(self.nav['settle_yaw_eps'])
        self.settle_window = float(self.nav['settle_window'])

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        action_name = self.nav['actions']['follow_waypoints']
        self.action_name = action_name
        self.client = ActionClient(self, FollowWaypoints, action_name)

        # first-seen record of each feedback.current_waypoint value:
        # {'index': int, 'time': sim seconds, 'pose': pose or None}
        self.feedback_history = []
        self._last_fb_idx = None

    # ---- time helpers --------------------------------------------------
    def now_sim(self):
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def secs(delta):
        return delta.nanoseconds / 1e9

    # ---- TF helpers ----------------------------------------------------
    def current_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.goal_frame, self.base_frame, Time())
        except Exception:
            return None
        return {
            'x': float(tf.transform.translation.x),
            'y': float(tf.transform.translation.y),
            'yaw': float(yaw_from_quaternion(tf.transform.rotation)),
        }

    def wait_for_pose(self, timeout_s=30.0):
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.1)
            p = self.current_pose()
            if p is not None:
                return p
        return None

    def wait_until_stopped(self):
        """Sample TF until the base stops moving for settle_window sim seconds."""
        start = self.now_sim()
        samples = []
        pose = None
        while self.now_sim() - start < self.settle_timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.current_pose()
            if p is None:
                continue
            pose = p
            now = self.now_sim()
            samples.append((now, p))
            samples = [(t, q) for t, q in samples if now - t <= self.settle_window]
            if samples and samples[0][0] <= now - self.settle_window + 1e-3:
                moved = any(
                    math.hypot(q['x'] - samples[0][1]['x'], q['y'] - samples[0][1]['y']) > self.settle_linear_eps
                    or abs(wrap_angle(q['yaw'] - samples[0][1]['yaw'])) > self.settle_yaw_eps
                    for _, q in samples
                )
                if not moved:
                    return pose, True, False, self.now_sim() - start
        return pose, False, True, self.now_sim() - start

    # ---- action feedback ----------------------------------------------
    def on_feedback(self, msg):
        # rclpy hands the callback a FollowWaypoints_FeedbackMessage wrapper;
        # the actual feedback fields live under .feedback
        fb = getattr(msg, 'feedback', msg)
        idx = int(fb.current_waypoint)
        if self._last_fb_idx is None or idx != self._last_fb_idx:
            self._last_fb_idx = idx
            self.feedback_history.append({
                'index': idx,
                'time': self.now_sim(),
                'pose': self.current_pose(),
            })


def pose_error(pose, wp):
    if pose is None:
        return None, None
    pos = math.hypot(pose['x'] - wp['x'], pose['y'] - wp['y'])
    yaw = abs(wrap_angle(pose['yaw'] - wp['yaw']))
    return pos, yaw


def run_task3(cfg, args):
    node = Task3Node(cfg)
    wps = []
    for raw in cfg['task3']['waypoints']:
        wps.append({
            'frame': str(raw.get('frame', node.goal_frame)),
            'x': float(raw['x']),
            'y': float(raw['y']),
            'yaw': float(raw.get('yaw', 0.0)),
        })
    n = len(wps)

    try:
        t0 = time.time()
        while not node.client.server_is_ready() and time.time() - t0 < 20.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.client.server_is_ready():
            print('[task3] follow_waypoints action server not available', file=sys.stderr)
            return 2

        initial = node.wait_for_pose(timeout_s=30.0)
        if initial is None:
            print('[task3] TF %s -> %s not available' % (node.goal_frame, node.base_frame), file=sys.stderr)
            return 2

        goal = FollowWaypoints.Goal()
        for wp in wps:
            ps = PoseStamped()
            ps.header.frame_id = wp['frame']
            ps.header.stamp = node.get_clock().now().to_msg()
            ps.pose.position.x = wp['x']
            ps.pose.position.y = wp['y']
            ps.pose.position.z = 0.0
            qz, qw = quaternion_from_yaw(wp['yaw'])
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            goal.poses.append(ps)

        wall_start = time.time()
        send_future = node.client.send_goal_async(goal, feedback_callback=node.on_feedback)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            record = {
                'task': 'task3_waypoints',
                'action': node.action_name,
                'initial_pose': initial,
                'waypoints': [
                    dict(i, status='not_reached', pose=None, position_error_m=None,
                         yaw_error_rad=None, yaw_error_deg=None, within_tolerance=None,
                         elapsed_sim_sec=None)
                    for i in [{'index': k, 'frame': wp['frame'], 'goal': {'x': wp['x'], 'y': wp['y'], 'yaw': wp['yaw']}} for k, wp in enumerate(wps)]
                ],
                'overall': {
                    'outcome': 'failed',
                    'failure_reason': 'goal_rejected_or_not_sent',
                    'action_status': 'REJECTED',
                    'total_waypoints': n,
                },
                'outcome': 'failed',
            }
            write_record(args, record, node)
            print('[task3] goal was rejected or action server unavailable')
            return 1

        t_goal_start = node.now_sim()
        result_future = goal_handle.get_result_async()
        timeout_triggered = False
        cancel_requested = False
        t_cancel = None
        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.02)
            if result_future.done():
                break
            # active waypoint and its start time
            if node.feedback_history:
                active = node.feedback_history[-1]['index']
                active_start = node.feedback_history[-1]['time']
            else:
                active = 0
                active_start = t_goal_start
            # also make sure the very first waypoint has a start time
            if active_start < t_goal_start:
                active_start = t_goal_start
            if not cancel_requested and node.now_sim() - active_start > node.timeout:
                cancel_requested = True
                timeout_triggered = True
                t_cancel = node.now_sim()
                node.get_logger().warn(
                    'waypoint %d timeout (%.1fs sim) exceeded, cancelling to stop in place'
                    % (active, node.timeout))
                goal_handle.cancel_goal_async()
            if cancel_requested and node.now_sim() - t_cancel > 10.0:
                break

        t_action_end = node.now_sim()
        pose_at_action_end = node.current_pose()
        action_status = goal_handle.status
        result_msg = None
        if result_future.done():
            try:
                response = result_future.result()
                if response is not None:
                    action_status = response.status
                    result_msg = response.result
            except Exception:
                result_msg = None
        elapsed_sim = t_action_end - t_goal_start
        elapsed_wall = time.time() - wall_start

        stop_pose, settle_detected, settle_timed_out, settle_elapsed_sim = node.wait_until_stopped()
        if stop_pose is None:
            stop_pose = pose_at_action_end or node.current_pose()

        action_status_name = status_name(action_status)
        missed = set(int(x) for x in getattr(result_msg, 'missed_waypoints', []) or [])

        hist = node.feedback_history
        first_seen = {}
        for h in hist:
            if h['index'] not in first_seen:
                first_seen[h['index']] = h
        last_active = hist[-1]['index'] if hist else 0

        # per waypoint records
        wp_records = []
        for i, wp in enumerate(wps):
            st = first_seen.get(i)
            started = (i == 0) or (st is not None)
            start_time = st['time'] if st is not None else (t_goal_start if i == 0 else None)
            if start_time is not None and start_time < t_goal_start:
                start_time = t_goal_start

            end_time = None
            pose = None
            status = 'not_reached'
            if started:
                if i < last_active:
                    # the next first-seen feedback index marks the moment robot left this point
                    next_times = [h['time'] for h in hist if h['index'] > i and h['time'] >= start_time]
                    end_time = min(next_times) if next_times else t_action_end
                    next_h = None
                    for h in hist:
                        if h['index'] > i and h['time'] == end_time:
                            next_h = h
                            break
                    pose = next_h['pose'] if next_h and next_h['pose'] is not None else None
                    if i in missed:
                        status = 'failed'
                    else:
                        status = 'reached'
                elif i == last_active:
                    end_time = t_action_end
                    pose = stop_pose
                    if timeout_triggered:
                        status = 'timeout'
                    elif i in missed:
                        status = 'failed'
                    elif action_status_name == 'SUCCEEDED':
                        status = 'reached'
                        if pose is None:
                            pose = pose_at_action_end
                    elif action_status_name in ('ABORTED', 'CANCELED'):
                        status = 'failed'
                        pose = stop_pose
                    else:
                        status = 'failed'
            if i in missed and status == 'not_reached':
                status = 'failed'
            pos_err, yaw_err = pose_error(pose, wp) if status in ('reached', 'timeout', 'failed') and pose is not None else (None, None)
            within = None
            if pos_err is not None and status == 'reached':
                within = (pos_err <= node.xy_tol) and (yaw_err <= node.yaw_tol)
            wp_records.append({
                'index': i,
                'frame': wp['frame'],
                'goal': {'x': wp['x'], 'y': wp['y'], 'yaw': wp['yaw']},
                'started': started,
                'status': status,
                'pose': pose,
                'position_error_m': pos_err,
                'yaw_error_rad': yaw_err,
                'yaw_error_deg': None if yaw_err is None else math.degrees(yaw_err),
                'within_tolerance': within,
                'elapsed_sim_sec': None if (start_time is None or end_time is None) else (end_time - start_time),
            })

        reached_within = sum(1 for r in wp_records if r['status'] == 'reached' and r['within_tolerance'])
        reached_total = sum(1 for r in wp_records if r['status'] == 'reached')
        all_reached = reached_total == n
        within_all = reached_within == n
        timeout_any = timeout_triggered

        if timeout_any:
            outcome = 'failed'
            reason = 'waypoint_timeout'
        elif action_status_name != 'SUCCEEDED':
            outcome = 'failed'
            reason = 'action_' + action_status_name.lower()
        elif not all_reached:
            outcome = 'failed'
            reason = 'waypoint_failed'
        elif not within_all:
            outcome = 'failed'
            reason = 'waypoint_outside_tolerance'
        else:
            outcome = 'success'
            reason = None

        record = {
            'task': 'task3_waypoints',
            'action': node.action_name,
            'initial_pose': initial,
            'waypoints': wp_records,
            'overall': {
                'total_waypoints': n,
                'reached_count': reached_total,
                'within_tolerance_count': reached_within,
                'missed_waypoints': sorted(missed),
                'timeout_triggered': timeout_any,
                'cancel_requested': cancel_requested,
                'action_status': action_status_name,
                'action_status_code': int(action_status) if action_status is not None else None,
                'elapsed_sim_sec': elapsed_sim,
                'elapsed_wall_sec': elapsed_wall,
                'pose_at_action_end': pose_at_action_end,
                'stop_pose': stop_pose,
                'settle_detected': settle_detected,
                'settle_timed_out': settle_timed_out,
                'settle_elapsed_sim_sec': settle_elapsed_sim,
                'tolerance': {
                    'xy_tolerance_m': node.xy_tol,
                    'yaw_tolerance_rad': node.yaw_tol,
                    'goal_timeout_s': node.timeout,
                },
                'within_tolerance': within_all and all_reached and action_status_name == 'SUCCEEDED',
                'outcome': outcome,
                'failure_reason': reason,
            },
            'outcome': outcome,
            'failure_reason': reason,
            'overall_complete': outcome == 'success',
        }
        write_record(args, record, node)

        print('\n===== task3 waypoints =====')
        print('action        : %s' % node.action_name)
        print('waypoints     : %d  frame=%s' % (n, wps[0]['frame']))
        for r in wp_records:
            g = r['goal']
            if r['pose'] is not None:
                pose_txt = 'x=%.3f y=%.3f' % (r['pose']['x'], r['pose']['y'])
            else:
                pose_txt = 'pose=n/a'
            err_txt = 'n/a' if r['position_error_m'] is None else '%.4f m' % r['position_error_m']
            yaw_txt = 'n/a' if r['yaw_error_rad'] is None else '%.4f rad' % r['yaw_error_rad']
            dt_txt = 'n/a' if r['elapsed_sim_sec'] is None else '%.2f s' % r['elapsed_sim_sec']
            print('  [%d] goal=(%.2f, %.2f, %.2f) status=%-10s %s err=%s yaw=%s t=%s' % (
                r['index'], g['x'], g['y'], g['yaw'], r['status'], pose_txt, err_txt, yaw_txt, dt_txt))
        print('reached       : %d/%d (within tolerance %d/%d)' % (reached_total, n, reached_within, n))
        print('elapsed       : %.2f s (sim) / %.2f s (wall)' % (elapsed_sim, elapsed_wall))
        print('action status : %s' % action_status_name)
        print('outcome       : %s%s' % (outcome, '' if reason is None else ' (%s)' % reason))
        return 0 if outcome == 'success' else 1
    finally:
        node.destroy_node()


def write_record(args, record, node):
    out = Path(args.output)
    if not out.is_absolute():
        out = Path(args.config).resolve().parent.parent / out
    out.parent.mkdir(parents=True, exist_ok=True)
    record = dict(record)
    record['generated_at_sim'] = node.now_sim()
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(record, fh, indent=2, ensure_ascii=False)
        fh.write('\n')
    print('[task3] record written to %s' % out)


def main():
    parser = argparse.ArgumentParser(description='Task 3: waypoint navigation with recording')
    parser.add_argument('--config', default=str(Path(__file__).resolve().parent.parent / 'config' / 'nav_tasks.yaml'))
    parser.add_argument('--output', default='results/task3_run.json')
    args, ros_args = parser.parse_known_args()

    with open(args.config, 'r', encoding='utf-8') as fh:
        cfg = yaml.safe_load(fh)

    nav = cfg['navigation']
    remaps = [
        '--ros-args',
        '-r', '/tf:=' + nav['tf_topic'],
        '-r', '/tf_static:=' + nav['tf_static_topic'],
    ]
    rclpy.init(args=remaps + ros_args)
    try:
        sys.exit(run_task3(cfg, args))
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

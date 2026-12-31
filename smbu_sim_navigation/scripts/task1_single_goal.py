#!/usr/bin/env python3
"""Task 1: send one NavigateToPose goal and record the run.

Uses the upstream SMBU modules only:
  - localisation / TF come from the running simulation + navigation stack
  - the goal is executed by the upstream Nav2 bt_navigator (navigate_to_pose action)

The script only orchestrates and measures: it sends the goal, enforces the
configured timeout, waits for the base to actually stop, then samples
map -> robot_base_frame from TF and writes a JSON record.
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
from nav2_msgs.action import NavigateToPose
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
    return STATUS_NAMES.get(code, f'CODE_{code}')


class Task1Node(Node):
    def __init__(self, cfg, extra_remaps):
        overrides = [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        super().__init__('nav_task1_single_goal', parameter_overrides=overrides)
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
        self.client = ActionClient(self, NavigateToPose, self.nav['actions']['navigate_to_pose'])

    # ---- clock helpers -------------------------------------------------
    def sim_now(self):
        return self.get_clock().now()

    @staticmethod
    def secs(delta):
        return delta.nanoseconds / 1e9

    # ---- TF helpers ----------------------------------------------------
    def wait_for_pose(self, timeout_s=30.0, target=None, source=None):
        """Wait until map->base TF is available; return (x, y, yaw) or None."""
        target = target or self.goal_frame
        source = source or self.base_frame
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:
                continue
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = yaw_from_quaternion(tf.transform.rotation)
            return {'x': x, 'y': y, 'yaw': yaw}
        return None

    def current_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.goal_frame, self.base_frame, Time())
        except Exception:
            return None
        return {
            'x': tf.transform.translation.x,
            'y': tf.transform.translation.y,
            'yaw': yaw_from_quaternion(tf.transform.rotation),
        }

    # ---- waiting helpers ----------------------------------------------
    def wait_until_stopped(self):
        """Sample TF until the base stops moving for `settle_window` sim seconds.

        Returns (pose, settle_detected, settle_timed_out, elapsed_sim_sec).
        """
        start = self.sim_now()
        samples = []
        pose = None
        while self.secs(self.sim_now() - start) < self.settle_timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.current_pose()
            if p is None:
                continue
            pose = p
            now = self.sim_now()
            samples.append((now, p))
            # keep only the samples inside the settle window
            samples = [(t, q) for t, q in samples if self.secs(now - t) <= self.settle_window]
            if self.secs(now - samples[0][0]) >= self.settle_window - 1e-3:
                moved = any(
                    math.hypot(q['x'] - samples[0][1]['x'], q['y'] - samples[0][1]['y']) > self.settle_linear_eps
                    or abs(wrap_angle(q['yaw'] - samples[0][1]['yaw'])) > self.settle_yaw_eps
                    for _, q in samples
                )
                if not moved:
                    return pose, True, False, self.secs(now - start)
        return pose, False, True, self.secs(self.sim_now() - start)


def run_task1(cfg, args):
    node = Task1Node(cfg, sys.argv)
    try:
        # wait for the upstream action server to show up
        t0 = time.time()
        while not node.client.server_is_ready() and time.time() - t0 < 20.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.client.server_is_ready():
            print('[task1] navigate_to_pose action server not available', file=sys.stderr)
            return 2

        initial = node.wait_for_pose(timeout_s=30.0) or node.current_pose()
        if initial is None:
            print('[task1] TF %s -> %s not available' % (node.goal_frame, node.base_frame), file=sys.stderr)
            return 2

        goal_cfg = cfg['task1']['goal']
        gx = float(args.goal_x if args.goal_x is not None else goal_cfg['x'])
        gy = float(args.goal_y if args.goal_y is not None else goal_cfg['y'])
        gyaw = float(args.goal_yaw if args.goal_yaw is not None else goal_cfg['yaw'])
        gframe = str(goal_cfg.get('frame', node.goal_frame))

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = gframe
        goal.pose.header.stamp = node.sim_now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.position.z = 0.0
        qz, qw = quaternion_from_yaw(gyaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        wall_start = time.time()
        t_sim_start = node.sim_now()
        send_future = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None or not goal_handle.accepted:
            record = {
                'task': 'task1_single_goal',
                'goal': {'frame': gframe, 'x': gx, 'y': gy, 'yaw': gyaw},
                'initial_pose': initial,
                'outcome': 'failed',
                'failure_reason': 'goal_rejected_or_not_sent',
                'action_status': 'REJECTED',
            }
            write_record(args, record, node)
            print('[task1] goal was rejected or action server unavailable')
            return 1

        result_future = goal_handle.get_result_async()
        timed_out = False
        cancel_requested = False
        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not timed_out and node.secs(node.sim_now() - t_sim_start) > node.timeout:
                timed_out = True
                cancel_requested = True
                node.get_logger().warn('goal timeout (%.1fs sim) exceeded, cancelling' % node.timeout)
                cancel_future = goal_handle.cancel_goal_async()
                # give the server a moment to accept the cancel; keep spinning until the result arrives
                rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=2.0)
            # stop if result showed up while spinning

        t_sim_end = node.sim_now()
        pose_at_action_end = node.current_pose()
        # The action result response carries the authoritative status. goal_handle.status can
        # still read EXECUTING right after the result future completes (rclpy race), so prefer
        # the status from the response and fall back to goal_handle.status.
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

        elapsed_sim = node.secs(t_sim_end - t_sim_start)
        elapsed_wall = time.time() - wall_start

        stop_pose, settle_detected, settle_timed_out, settle_elapsed_sim = node.wait_until_stopped()
        if stop_pose is None:
            stop_pose = node.current_pose()

        action_end_pos_err = None
        if pose_at_action_end is not None:
            action_end_pos_err = math.hypot(pose_at_action_end['x'] - gx, pose_at_action_end['y'] - gy)

        pos_err = math.hypot(stop_pose['x'] - gx, stop_pose['y'] - gy)
        yaw_err = abs(wrap_angle(stop_pose['yaw'] - gyaw))
        within = (pos_err <= node.xy_tol) and (yaw_err <= node.yaw_tol)

        action_status_name = status_name(action_status)
        if timed_out:
            outcome = 'failed'
            reason = 'timeout'
        elif action_status_name == 'SUCCEEDED':
            outcome = 'success' if within else 'failed'
            reason = None if within else 'final_pose_outside_tolerance'
        elif action_status_name == 'CANCELED':
            outcome = 'canceled'
            reason = 'canceled_by_caller'
        else:
            outcome = 'failed'
            reason = 'action_' + action_status_name.lower()

        record = {
            'task': 'task1_single_goal',
            'goal': {'frame': gframe, 'x': gx, 'y': gy, 'yaw': gyaw},
            'initial_pose': initial,
            'pose_at_action_end': pose_at_action_end,
            'action_end_position_error_m': action_end_pos_err,
            'stop_pose': stop_pose,
            'stop_pose_frame': node.goal_frame,
            'stop_pose_source_frame': node.base_frame,
            'settle_detected': settle_detected,
            'settle_timed_out': settle_timed_out,
            'settle_elapsed_sim_sec': settle_elapsed_sim,
            'position_error_m': pos_err,
            'yaw_error_rad': yaw_err,
            'yaw_error_deg': math.degrees(yaw_err),
            'tolerance': {
                'xy_tolerance_m': node.xy_tol,
                'yaw_tolerance_rad': node.yaw_tol,
                'goal_timeout_s': node.timeout,
            },
            'within_tolerance': within,
            'action_status': action_status_name,
            'action_status_code': int(action_status) if action_status is not None else None,
            'timeout_triggered': timed_out,
            'cancel_requested': cancel_requested,
            'elapsed_sim_sec': elapsed_sim,
            'elapsed_wall_sec': elapsed_wall,
            'outcome': outcome,
            'failure_reason': reason,
        }
        if result_msg is not None:
            record['action_result'] = {
                'error_code': int(getattr(result_msg, 'error_code', -1)),
            }
            if hasattr(result_msg, 'pose') and result_msg.pose is not None:
                record['action_result']['reported_pose'] = {
                    'frame': result_msg.pose.header.frame_id,
                    'x': result_msg.pose.pose.position.x,
                    'y': result_msg.pose.pose.position.y,
                    'yaw': yaw_from_quaternion(result_msg.pose.pose.orientation),
                }

        write_record(args, record, node)
        print('\n===== task1 single goal =====')
        print('goal          : frame=%s x=%.3f y=%.3f yaw=%.3f' % (gframe, gx, gy, gyaw))
        if pose_at_action_end is not None:
            print('action-end    : x=%.3f y=%.3f yaw=%.3f (error %.4f m)' % (
                pose_at_action_end['x'], pose_at_action_end['y'], pose_at_action_end['yaw'],
                action_end_pos_err))
        print('stop pose     : x=%.3f y=%.3f yaw=%.3f' % (stop_pose['x'], stop_pose['y'], stop_pose['yaw']))
        print('settle        : detected=%s elapsed=%.2f s (sim)' % (settle_detected, settle_elapsed_sim))
        print('position error: %.4f m   (tolerance %.3f m)' % (pos_err, node.xy_tol))
        print('yaw error     : %.4f rad / %.2f deg   (tolerance %.3f rad)' % (yaw_err, math.degrees(yaw_err), node.yaw_tol))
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
    record['generated_at_sim'] = node.secs(node.sim_now())
    with open(out, 'w', encoding='utf-8') as fh:
        json.dump(record, fh, indent=2, ensure_ascii=False)
        fh.write('\n')
    print('[task1] record written to %s' % out)


def main():
    parser = argparse.ArgumentParser(description='Task 1: single goal navigation with recording')
    parser.add_argument('--config', default=str(Path(__file__).resolve().parent.parent / 'config' / 'nav_tasks.yaml'))
    parser.add_argument('--goal-x', type=float, default=None)
    parser.add_argument('--goal-y', type=float, default=None)
    parser.add_argument('--goal-yaw', type=float, default=None)
    parser.add_argument('--output', default='results/task1_run.json')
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
        rc = run_task1(cfg, args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Snapshot the TF tree of the SMBU stack as JSON + Graphviz DOT + text list.

Subscribes to the namespaced TF topics and records every parent->child edge it
sees during the capture window, marking each edge as static (from tf_static)
or dynamic (from tf).
"""

import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TfSnapshot(Node):
    def __init__(self):
        super().__init__(
            'tf_snapshot',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.edges = {}

        qos_static = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(TFMessage, '/tf_static', self._on_static, qos_static)
        self.create_subscription(TFMessage, '/tf', self._on_dynamic, 100)

    def _record(self, msg, is_static):
        for tf in msg.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            e = self.edges.setdefault(key, {'static': False, 'count': 0})
            e['static'] = e['static'] or is_static
            e['count'] += 1

    def _on_static(self, msg):
        self._record(msg, True)

    def _on_dynamic(self, msg):
        self._record(msg, False)


def make_dot(edges):
    lines = [
        'digraph TF {',
        '  rankdir=LR;',
        '  node [shape=box, fontname="Helvetica", fontsize=10];',
    ]
    for e in edges:
        style = 'solid' if e['static'] else 'dashed bold'
        color = 'gray40' if e['static'] else 'blue'
        lines.append(
            '  "%s" -> "%s" [style=%s, color=%s];' % (e['parent'], e['child'], style, color)
        )
    lines.append('  subgraph cluster_legend {')
    lines.append('    label="solid gray = tf_static (static), dashed blue = tf (dynamic)";')
    lines.append('    color=white;')
    lines.append('  }')
    lines.append('}')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Capture the TF tree edge set')
    parser.add_argument('--output', default='results/tf/tf_snapshot.json')
    parser.add_argument('--dot', default=None)
    parser.add_argument('--duration', type=float, default=6.0)
    parser.add_argument('--tf-topic', default='/red_standard_robot1/tf')
    parser.add_argument('--tf-static-topic', default='/red_standard_robot1/tf_static')
    args = parser.parse_args()

    rclpy.init(args=[
        '--ros-args',
        '-r', '/tf:=' + args.tf_topic,
        '-r', '/tf_static:=' + args.tf_static_topic,
    ])
    node = TfSnapshot()
    try:
        t0 = time.time()
        while time.time() - t0 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
        edges = [
            {'parent': p, 'child': c, 'static': v['static'], 'count': v['count']}
            for (p, c), v in node.edges.items()
        ]
        edges.sort(key=lambda e: (e['parent'], e['child']))

        out = Path(args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, 'w', encoding='utf-8') as fh:
            json.dump({'captured_duration_sec': args.duration, 'edge_count': len(edges), 'edges': edges},
                      fh, indent=2, ensure_ascii=False)
            fh.write('\n')
        if args.dot:
            dot = Path(args.dot)
            dot.parent.mkdir(parents=True, exist_ok=True)
            dot.write_text(make_dot(edges), encoding='utf-8')
        print('TF edges (%d):' % len(edges))
        for e in edges:
            kind = 'static ' if e['static'] else 'dynamic'
            print('  %-32s -> %-32s [%s]' % (e['parent'], e['child'], kind))
        print('written to %s' % out)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

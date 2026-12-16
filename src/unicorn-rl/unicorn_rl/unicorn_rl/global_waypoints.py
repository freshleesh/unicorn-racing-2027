"""global_waypoints: the raceline as ur-racestack's /global_waypoints (ur_msgs/WpntArray), for nodes written for that
stack that run here: the team's A* local planner and obstacle map (src/unicorn-rl/astar, astar.launch.py).

Reads <maps_root>/<map>/raceline/global_waypoints.json and publishes its `global_traj_wpnts_iqp` as it is, the way
racestack's track module does, every `period` seconds on a volatile topic (a node that starts later gets the next one;
the team's nodes ignore a republished raceline that did not change). Needs ur_msgs (astar/build_astar.sh).
"""
from __future__ import annotations

import json
import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from unicorn_rl import core

WPNT_FIELDS = ('s_m', 'd_m', 'x_m', 'y_m', 'd_right', 'd_left', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2')


def load_wpnts(folder: str, key: str = 'global_traj_wpnts_iqp') -> list[dict]:
    """The waypoints of `key` in <folder>/global_waypoints.json, each with every Wpnt field (a clear error if not)."""
    path = os.path.join(folder, 'global_waypoints.json')
    with open(path) as f:
        wpnts = (json.load(f).get(key) or {}).get('wpnts') or []
    if len(wpnts) < 3:
        raise RuntimeError(f'{path}: {key} has {len(wpnts)} waypoints')
    missing = sorted({k for w in wpnts for k in WPNT_FIELDS if k not in w})
    if missing:
        raise RuntimeError(f'{path}: {key} waypoints without {missing}')
    return wpnts


class GlobalWaypoints(Node):
    def __init__(self):
        super().__init__('global_waypoints')
        try:
            from ur_msgs.msg import Wpnt, WpntArray
        except ImportError as e:
            raise RuntimeError('global_waypoints needs ur_msgs: build it with src/unicorn-rl/astar/build_astar.sh and '
                               'source <ur-racestack>/ros/.msgs_unicorn/install/local_setup.bash in this terminal') from e
        folder = core.raceline_dir(self.declare_parameter('map', '').value,
                                   self.declare_parameter('maps_root', '').value)
        wpnts = load_wpnts(folder)
        self.msg = WpntArray()
        self.msg.header.frame_id = self.declare_parameter('frame_id', 'map').value
        for i, w in enumerate(wpnts):
            p = Wpnt(id=int(w.get('id', i)))
            for k in WPNT_FIELDS:
                setattr(p, k, float(w[k]))
            self.msg.wpnts.append(p)
        topic = self.declare_parameter('topic', '/global_waypoints').value
        self.pub = self.create_publisher(WpntArray, topic, 10)
        self.create_timer(float(self.declare_parameter('period', 2.0).value), self.publish)
        self.publish()
        self.get_logger().info(f'{topic}: {len(wpnts)} waypoints from {folder}, '
                               f'lap {wpnts[-1]["s_m"]:.2f} m, frame {self.msg.header.frame_id}')

    def publish(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = GlobalWaypoints()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise  # else SIGTERM shut the context down while spinning
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # the launch and the terminal both send one: finish cleanly
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

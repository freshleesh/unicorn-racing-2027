#!/usr/bin/env python3
"""Static obstacles in the simulator: an RViz Publish Point click adds a cylinder, a click on one removes it.

Obstacles are created and removed through the Gazebo world services (gz-transport), so no gz CLI is needed.
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseArray, PointStamped
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty as GzEmpty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node as GzNode
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_srvs.srv import Empty, Trigger
from visualization_msgs.msg import Marker, MarkerArray

PREFIX = 'sim_obstacle_'
MIN_HEIGHT = 0.25


def model_sdf(name, item):
    if item['kind'] == 'cylinder':
        height = item['height']
        geometry = f'<cylinder><radius>{item["diameter"] / 2:.4f}</radius><length>{height:.4f}</length></cylinder>'
        z = height / 2
    else:
        length, width, box_height = item['size']
        geometry = f'<box><size>{length} {width} {box_height}</size></box>'
        z = box_height / 2
    return (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f'<pose>{item["x"]:.4f} {item["y"]:.4f} {z:.4f} 0 0 {item["yaw"]:.5f}</pose>'
        f'<link name="link"><collision name="collision"><geometry>{geometry}</geometry></collision>'
        f'<visual name="visual"><geometry>{geometry}</geometry>'
        '<material><ambient>0.85 0.55 0.05 1</ambient><diffuse>0.95 0.65 0.10 1</diffuse></material>'
        '</visual></link></model></sdf>')


def load_items(path, raceline, default_height):
    """Entries {x, y | s, d} with `diameter` (cylinder) or `size: [l, w, h]` (box); s, d are relative to the raceline."""
    with open(path) as f:
        entries = yaml.safe_load(f)['obstacles']
    items = []
    for entry in entries:
        if 's' in entry:
            k = int(np.argmin(np.abs(raceline['s'] - float(entry['s']))))
            psi, d = float(raceline['psi'][k]), float(entry.get('d', 0.0))
            x = float(raceline['xy'][k, 0] - d * math.sin(psi))
            y = float(raceline['xy'][k, 1] + d * math.cos(psi))
        else:
            x, y = float(entry['x']), float(entry['y'])
        yaw = float(entry.get('yaw', 0.0))
        if 'diameter' in entry:
            items.append({'kind': 'cylinder', 'x': x, 'y': y, 'yaw': yaw,
                          'diameter': float(entry['diameter']), 'height': float(entry.get('height', default_height))})
        else:
            items.append({'kind': 'box', 'x': x, 'y': y, 'yaw': yaw,
                          'size': [float(v) for v in entry['size']]})
    return items


class SimObstacles(Node):
    def __init__(self):
        super().__init__('sim_obstacles')
        self.world = self.declare_parameter('world', 'sensors_1ms').value
        self.diameter = self.declare_parameter('diameter', 0.30).value
        self.height = self.declare_parameter('height', 0.50).value
        self.ready = False
        self.tolerance = self.declare_parameter('remove_margin', 0.05).value
        self.save_dir = os.path.expanduser(
            self.declare_parameter('save_dir', '~/.cache/unicorn_gz/obstacles').value)
        self.add_on_set_parameters_callback(self.check_parameters)
        self.gz = GzNode()
        self.items = {}
        self.counter = 0
        self.pending = self.initial_items()

        self.poses = self.create_publisher(PoseArray, '/sim/gt_obstacles/poses', 5)
        self.markers = self.create_publisher(MarkerArray, '/sim/obstacles/markers', 5)
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
        self.create_service(Empty, '/sim/obstacles/clear', self.on_clear)
        self.create_service(Trigger, '/sim/obstacles/save', self.on_save)
        self.create_timer(0.5, self.publish)
        self.starter = self.create_timer(1.0, self.start)

    def initial_items(self):
        path = self.declare_parameter('obstacles_yaml', '').value
        if not path:
            return []
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import sim_common
        return load_items(path, sim_common.load_raceline(self.declare_parameter('map', '').value), self.height)

    def check_parameters(self, params):
        for p in params:
            if p.name in ('diameter', 'height') and not p.value > 0.0:
                return SetParametersResult(successful=False, reason=f'{p.name} must be positive')
        return SetParametersResult(successful=True)

    def call(self, service, request, request_type, timeout_ms=3000):
        ok, reply = self.gz.request(f'/world/{self.world}/{service}', request, request_type, Boolean,
                                    timeout_ms)
        return bool(ok and reply.data)

    def start(self):
        ok, scene = self.gz.request(f'/world/{self.world}/scene/info', GzEmpty(), GzEmpty, Scene, 1000)
        if not ok:
            return
        self.starter.cancel()
        self.ready = True
        for model in scene.model:
            if model.name.startswith(PREFIX):
                self.remove_model(model.name)
        for item in self.pending:
            self.add(item)
        self.get_logger().info(f'ready: {len(self.items)} obstacle(s), click with Publish Point to add or remove')

    def add(self, item):
        name = f'{PREFIX}{self.counter}'
        self.counter += 1
        if not self.call('create', EntityFactory(sdf=model_sdf(name, item)), EntityFactory):
            self.get_logger().error(f'could not create {name}')
            return
        self.items[name] = item
        self.publish()

    def remove_model(self, name):
        return self.call('remove', Entity(name=name, type=Entity.MODEL), Entity)

    def radius(self, item):
        if item['kind'] == 'cylinder':
            return item['diameter'] / 2
        return 0.5 * math.hypot(item['size'][0], item['size'][1])

    def on_click(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().warn(f'clicked point is in "{msg.header.frame_id}", expected map: ignored')
            return
        if not self.ready:
            self.get_logger().warn('the world is not ready yet: click ignored')
            return
        hits = [(math.hypot(msg.point.x - it['x'], msg.point.y - it['y']) - self.radius(it), name)
                for name, it in self.items.items()]
        hits = [h for h in hits if h[0] <= self.tolerance]
        if hits:
            name = min(hits)[1]
            if self.remove_model(name):
                del self.items[name]
                self.get_logger().info(f'removed {name}')
                self.publish()
            return
        diameter, height = float(self.get_parameter('diameter').value), float(self.get_parameter('height').value)
        if height < MIN_HEIGHT:
            self.get_logger().warn(f'height {height} m is close to the lidar plane (0.14 m)')
        self.add({'kind': 'cylinder', 'x': msg.point.x, 'y': msg.point.y, 'yaw': 0.0, 'diameter': diameter,
                  'height': height})
        self.get_logger().info(f'added at ({msg.point.x:.2f}, {msg.point.y:.2f}), diameter {diameter:.2f} m')

    def on_clear(self, request, response):
        for name in list(self.items):
            if self.remove_model(name):
                del self.items[name]
        self.publish()
        self.get_logger().info('all obstacles removed')
        return response

    def on_save(self, request, response):
        entries = []
        for item in self.items.values():
            entry = {'x': round(item['x'], 4), 'y': round(item['y'], 4)}
            if item['kind'] == 'cylinder':
                entry['diameter'] = round(item['diameter'], 4)
                entry['height'] = round(item['height'], 4)
            else:
                entry['size'] = item['size']
                entry['yaw'] = round(item['yaw'], 5)
            entries.append(entry)
        os.makedirs(self.save_dir, exist_ok=True)
        path = os.path.join(self.save_dir, time.strftime('obstacles_%Y%m%d_%H%M%S.yaml'))
        with open(path, 'w') as f:
            f.write('# Reuse with: ros2 launch unicorn_gz_bringup bringup.launch.py obstacles:=<this file>\n')
            yaml.safe_dump({'obstacles': entries}, f, default_flow_style=None)
        response.success, response.message = True, path
        self.get_logger().info(f'saved {len(entries)} obstacle(s) to {path}')
        return response

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        poses, markers = PoseArray(), MarkerArray()
        poses.header.frame_id, poses.header.stamp = 'map', stamp
        for name, item in self.items.items():
            pose = Pose()
            pose.position.x, pose.position.y = item['x'], item['y']
            pose.orientation.z, pose.orientation.w = math.sin(item['yaw'] / 2), math.cos(item['yaw'] / 2)
            poses.poses.append(pose)
            marker = Marker()
            marker.header = poses.header
            marker.ns, marker.id, marker.action = 'sim_obstacle', int(name[len(PREFIX):]), Marker.ADD
            marker.pose.position.x, marker.pose.position.y = item['x'], item['y']
            marker.pose.orientation = pose.orientation
            if item['kind'] == 'cylinder':
                marker.type = Marker.CYLINDER
                marker.scale.x = marker.scale.y = item['diameter']
                marker.scale.z = item['height']
            else:
                marker.type = Marker.CUBE
                marker.scale.x, marker.scale.y, marker.scale.z = item['size']
            marker.pose.position.z = marker.scale.z / 2
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.65, 0.10, 0.9
            markers.markers.append(marker)
        self.poses.publish(poses)
        clear = Marker()
        clear.header, clear.ns, clear.action = poses.header, 'sim_obstacle', Marker.DELETEALL
        markers.markers.insert(0, clear)
        self.markers.publish(markers)


def main():
    rclpy.init()
    node = SimObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

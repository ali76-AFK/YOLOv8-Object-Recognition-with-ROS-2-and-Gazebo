"""Spawns random objects at the start of the belt and removes them at the end."""
import math
import os
import random
import subprocess
import tempfile

import rclpy
from rclpy.node import Node

from .common import CLASSES, object_sdf


class Spawner(Node):
    def __init__(self):
        super().__init__('conveyor_spawner')
        self.declare_parameter('world', 'conveyor_world')
        self.declare_parameter('interval', 2.0)     # s (sim time) between objects
        self.declare_parameter('speed', 0.25)       # m/s along +X
        self.declare_parameter('x_start', -1.35)
        self.declare_parameter('x_end', 1.45)
        self.declare_parameter('belt_top', 0.10)
        self.declare_parameter('y_max', 0.12)       # lateral jitter on the belt

        g = self.get_parameter
        self.world = g('world').value
        self.speed = g('speed').value
        self.x_start = g('x_start').value
        self.x_end = g('x_end').value
        self.belt_top = g('belt_top').value
        self.y_max = g('y_max').value
        self.lifetime = (self.x_end - self.x_start) / self.speed

        self.tmp = tempfile.mkdtemp(prefix='conveyor_')
        self.live = {}      # name -> spawn time
        self.procs = []
        self.n = 0
        self.create_timer(g('interval').value, self.spawn)
        self.create_timer(0.5, self.cleanup)
        self.get_logger().info(
            f'Spawning every {g("interval").value}s, speed {self.speed} m/s, '
            f'object lifetime {self.lifetime:.1f}s')

    def _gz(self, service, reqtype, req):
        cmd = ['gz', 'service', '-s', f'/world/{self.world}/{service}',
               '--reqtype', reqtype, '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', req]
        self.procs.append(subprocess.Popen(
            cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))

    def spawn(self):
        cls = random.choice(CLASSES)
        name = f'obj_{self.n}'
        self.n += 1
        sdf, half = object_sdf(name, cls, self.speed,
                               scale=random.uniform(0.85, 1.15),
                               yaw=random.uniform(-math.pi, math.pi))
        path = os.path.join(self.tmp, f'{name}.sdf')
        with open(path, 'w') as f:
            f.write(sdf)
        y = random.uniform(-self.y_max, self.y_max)
        z = self.belt_top + half + 0.002
        req = (f'sdf_filename: "{path}", name: "{name}", '
               f'pose: {{position: {{x: {self.x_start}, y: {y:.3f}, z: {z:.4f}}}, '
               f'orientation: {{w: 1}}}}')
        self._gz('create', 'gz.msgs.EntityFactory', req)
        self.live[name] = self.get_clock().now()
        self.get_logger().info(f'spawn {name} ({cls["name"]})')

    def cleanup(self):
        self.procs = [p for p in self.procs if p.poll() is None]
        now = self.get_clock().now()
        for name, t in list(self.live.items()):
            if (now - t).nanoseconds * 1e-9 > self.lifetime:
                self._gz('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')
                del self.live[name]
                try:
                    os.remove(os.path.join(self.tmp, f'{name}.sdf'))
                except OSError:
                    pass


def main():
    rclpy.init()
    node = Spawner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

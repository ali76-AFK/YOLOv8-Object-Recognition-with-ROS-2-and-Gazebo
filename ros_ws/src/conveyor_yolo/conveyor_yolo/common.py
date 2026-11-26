"""Object classes and SDF generation shared by the spawner and the collector."""
import math

# Classes differ by shape AND color (color also drives the auto-labeler).
CLASSES = [
    dict(name='red_cube',       rgb=(0.9, 0.1, 0.1),   kind='box',      dims=(0.08, 0.08, 0.06)),
    dict(name='green_bar',      rgb=(0.1, 0.8, 0.1),   kind='box',      dims=(0.16, 0.05, 0.05)),
    dict(name='blue_cylinder',  rgb=(0.1, 0.2, 0.9),   kind='cylinder', dims=(0.04, 0.07)),
    dict(name='yellow_capsule', rgb=(0.95, 0.85, 0.05), kind='capsule', dims=(0.03, 0.10)),
]
NAMES = [c['name'] for c in CLASSES]


def object_sdf(name, cls, speed, scale, yaw):
    """Return (sdf_string, half_height).

    The object has no collision and no gravity; the VelocityControl plugin gives it a
    constant velocity along +X. Yaw is applied to the visual so the model frame stays
    aligned with the world (velocity is then unambiguous).
    """
    d = [v * scale for v in cls['dims']]
    pitch = 0.0
    if cls['kind'] == 'box':
        geom = f'<box><size>{d[0]:.4f} {d[1]:.4f} {d[2]:.4f}</size></box>'
        half = d[2] / 2
    elif cls['kind'] == 'cylinder':
        geom = f'<cylinder><radius>{d[0]:.4f}</radius><length>{d[1]:.4f}</length></cylinder>'
        half = d[1] / 2
    else:  # capsule lying on its side
        geom = f'<capsule><radius>{d[0]:.4f}</radius><length>{d[1]:.4f}</length></capsule>'
        half = d[0]
        pitch = math.pi / 2
    r, g, b = cls['rgb']
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <initial_linear>{speed} 0 0</initial_linear>
    </plugin>
    <link name="link">
      <gravity>false</gravity>
      <inertial><mass>0.2</mass>
        <inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia>
      </inertial>
      <visual name="visual">
        <pose>0 0 0 0 {pitch:.5f} {yaw:.5f}</pose>
        <geometry>{geom}</geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    return sdf, half

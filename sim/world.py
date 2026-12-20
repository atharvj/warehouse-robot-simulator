"""Generate an asset-free Gazebo warehouse in metres."""
from xml.etree import ElementTree as ET

from grid import generate

NAVY = '0.045 0.12 0.23'
ORANGE = '1 0.28 0.035'
GOLD = '1 0.72 0.08'
WHITE = '0.93 0.96 1'


def warehouse(robot, view, blocked=False, reference=True):
    sdf = ET.fromstring("""<sdf version="1.10"><world name="depot">
    <physics name="dart" type="ignored"><max_step_size>0.002</max_step_size>
      <real_time_factor>1</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.62 0.64 0.68 1</ambient><background>0.15 0.19 0.24 1</background></scene>
    <light name="day" type="directional"><pose>0 0 10 0 0 0</pose>
      <cast_shadows>true</cast_shadows><diffuse>0.78 0.76 0.72 1</diffuse>
      <direction>0.35 0.45 -1</direction></light>
    <model name="building"><static>true</static><link name="structure"/></model>
    </world></sdf>""")
    world = sdf.find('world')
    link = world.find('model/link')

    def box(x, y, z, dx, dy, dz, color, solid=False):
        name = f'part_{len(link)}'
        shape = f"""<pose>{x} {y} {z} 0 0 0</pose>
          <geometry><box><size>{dx} {dy} {dz}</size></box></geometry>"""
        link.append(ET.fromstring(f"""<visual name="{name}">{shape}
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>
          </material></visual>"""))
        if solid:
            link.append(ET.fromstring(f'<collision name="{name}">{shape}</collision>'))

    box(0, 0, -.1, 16, 14, .2, '0.39 0.44 0.49', True)
    for side in (-1, 1):
        for z, height, color in [(2, 4, '0.72 0.77 0.81'), (.35, .7, NAVY), (.76, .09, GOLD)]:
            box(side*8, 0, z, .2 if z == 2 else .22, 14, height, color, z == 2)
            box(0, side*7, z, 16, .2 if z == 2 else .22, height, color, z == 2)
        box(0, side*1.16, .003, 10, .055, .005, GOLD)
        for x in range(-4, 5, 2):
            box(x, side*1.02, .003, .85, .045, .005, WHITE)

    for y in (-5, -2, 2, 5):
        for x in range(-4, 5, 2):
            for edge in (-.51, .51):
                box(x, y+edge, 1.25, .085, .085, 2.5, NAVY, True)
                box(x, y+edge, .16, .13, .13, .32, GOLD, True)
        for level in range(3):
            z = .17 + level*.8
            box(0, y, z, 8, 1, .11, ORANGE, True)
            for i in range(12):
                if (i+level+int(y)) % 7 == 0:
                    continue
                x = (i-5.5)*.66
                h = .38 + .09*((i+level)%4)
                color = ['0.72 0.44 0.23', '0.88 0.62 0.34', '0.12 0.39 0.48'][i%3]
                box(x, y, z+.055+h/2, .57, .81, h, color, True)
                for edge in (-.407, .407):
                    box(x-.13, y+edge, z+.24, .16, .006, .1, WHITE)

    # Pickup, delivery and a low freight crate in the central aisle.
    for x, color in [(-4, '0.02 0.64 0.39'), (5.7, '0.03 0.38 0.95')]:
        box(x, 0, .003, 1.65, 1.65, .004, color)
        for side in (-1, 1):
            box(x+side*.76, 0, .006, .045, 1.55, .002, WHITE)
            box(x, side*.76, .006, 1.55, .045, .002, WHITE)
    box(0, 0, .36, .8, 1, .72, '0.74 0.46 0.25', True)
    for y in (-.32, .32):
        box(0, y, .36, .805, .055, .725, NAVY)

    if blocked:
        # Seal the entire central aisle. Both outer aisles remain accessible.
        for y in (-.99, .99):
            box(0, y, .36, .8, .98, .72, ORANGE, True)
    if reference:
        generate(link)

    if view:
        pose = '-7.6 -0.85 2.35 0 0.43 0.18' if view == 'aisle' else '-7 -4 11 0 0.97 0.52'
        from overlay import HEIGHT, FOV
        if view in ('route', 'survey'):
            pose = f"0 0 {16 if view == 'survey' else HEIGHT} 0 1.57079633 1.57079633"
        link.append(ET.fromstring(f"""<sensor name="monitor" type="camera">
          <pose>{pose}</pose><topic>/view</topic><update_rate>{6 if view == 'route' else 3}</update_rate>
          <camera><horizontal_fov>{FOV}</horizontal_fov>
          <image><width>1152</width><height>720</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>40</far></clip></camera></sensor>"""))
    model = ET.parse(robot).find('model')
    ET.SubElement(model, 'pose').text = '-4 0 0.105 0 0 0'
    world.append(model)
    ET.ElementTree(sdf).write('/tmp/depot.sdf')

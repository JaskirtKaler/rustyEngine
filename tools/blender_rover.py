"""Build the original MK1 survey rover in Blender and export the GLB.

Run in a clean Blender process, for example
    blender --background --factory-startup --python tools/blender_rover.py

Geometry is authored in metres, with +X right, +Y forward and +Z up. Only
the glTF exporter changes the coordinate basis. All mesh vertices are local
to the part origin, including the tread blocks around each wheel axle.
"""

from math import cos, radians, sin, tau
from pathlib import Path

import bpy
from mathutils import Vector


DESTINATION = Path(__file__).resolve().parents[1] / "assets/robots/rover_mk1/rover.glb"


def paint(name, rgb, metallic=0.0, roughness=0.6):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb, 1)
    mat.use_backface_culling = True
    if bpy.app.version < (5, 0, 0):
        mat.use_nodes = True
    shader = mat.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*rgb, 1)
    shader.inputs["Metallic"].default_value = metallic
    shader.inputs["Roughness"].default_value = roughness
    return mat


def node(name, parent, at=(0, 0, 0), mesh=None):
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    obj.parent = parent
    obj.location = at
    if mesh is None:
        obj.empty_display_type = "ARROWS"
        obj.empty_display_size = 0.10
    return obj


class Part:
    """Group disconnected hard-surface details in a single multi-material mesh."""

    def __init__(self):
        self.points = []
        self.faces = []
        self.colors = []

    def solid(self, color, rings):
        # Each profile ring is counterclockwise as seen from the top.
        start = len(self.points)
        n = len(rings[0])
        for ring in rings:
            self.points.extend(ring)
        self.faces.append(tuple(reversed(range(start, start + n))))
        for _ in rings[1:]:
            for i in range(n):
                a, b = start + i, start + (i + 1) % n
                self.faces.append((a, b, b + n, a + n))
            start += n
        self.faces.append(tuple(range(start, start + n)))
        self.colors.extend([color] * (len(self.faces) - len(self.colors)))

    def box(self, color, center, size, chamfer=0, bevel=0):
        """An octagonal footprint with optional sloped top and bottom edges."""
        x, y, z = center
        a, b, h = (s / 2 for s in size)
        levels = [(-h, 0), (h, 0)]
        if bevel:
            levels = [(-h, bevel), (-h + bevel, 0), (h - bevel, 0), (h, bevel)]
        rings = []
        for level, inset in levels:
            u, v, c = a - inset, b - inset, chamfer
            corners = [(u, v), (-u, v), (-u, -v), (u, -v)]
            if c:
                corners = [(u, v-c), (u-c, v), (-u+c, v), (-u, v-c),
                           (-u, -v+c), (-u+c, -v), (u-c, -v), (u, -v+c)]
            rings.append([(x + i, y + j, z + level) for i, j in corners])
        self.solid(color, rings)

    def drum(self, color, a, b, radius, sides=12):
        start, end = Vector(a), Vector(b)
        direction = (end - start).normalized()
        u = direction.orthogonal().normalized() * radius
        v = direction.cross(u)
        circle = [u * cos(i * tau / sides) + v * sin(i * tau / sides) for i in range(sides)]
        self.solid(color, [[p + delta for delta in circle] for p in (start, end)])

    def build(self, name):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.points, [], self.faces)
        palette = list(dict.fromkeys(self.colors))
        for mat in palette:
            mesh.materials.append(mat)
        for poly, mat in zip(mesh.polygons, self.colors):
            poly.material_index = palette.index(mat)
        mesh.update()
        assert not mesh.validate(verbose=True), name
        return mesh


def wheel(side):
    """Closed axle-centred tire with alternating chevrons, bead and hex lugs."""
    p = Part()
    p.drum(rubber, (-0.108, 0, 0), (0.108, 0, 0), 0.287, 24)
    # Each corner lies on the chosen cylinder. Even the tallest blocks stay
    # inside the 0.32 m physics radius. Splitting the tread leaves a groove.
    for index in range(20):
        angle = tau * index / 20
        for hand in (-1, 1):
            rings = []
            for r in (0.273, 0.320):
                points = []
                for x, turn in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
                    shoulder = x == hand
                    theta = angle + turn * 0.100 + (0.092 if shoulder else 0)
                    points.append((hand * (0.120 if shoulder else 0.005),
                                   r * sin(theta), r * cos(theta)))
                rings.append(points)
            p.solid(tread, rings)

    for radius, offset, color in [(0.240, 0.110, tread), (0.199, 0.112, alloy),
                                  (0.178, 0.114, ink), (0.136, 0.116, ember),
                                  (0.090, 0.118, frame), (0.040, 0.120, alloy)]:
        p.drum(color, (side * 0.104, 0, 0), (side * offset, 0, 0), radius, 16)
    for i in range(6):
        y, z = 0.156 * sin(i * tau / 6), 0.156 * cos(i * tau / 6)
        p.drum(alloy, (side * 0.112, y, z), (side * 0.119, y, z), 0.014, 6)
    return p.build("Left tire" if side < 0 else "Right tire")


def deck():
    p = Part()
    # Sealed lower tub, contrasting gasket and chamfered upper shell.
    p.box(frame, (0, 0, -0.055), (1.00, 1.50, 0.210), 0.10, 0.046)
    p.box(ink, (0, 0, 0.012), (1.04, 1.56, 0.060), 0.105)
    p.box(ember, (0, 0, 0.092), (1.04, 1.56, 0.136), 0.105, 0.034)
    p.box(frame, (0, 0, 0.158), (0.86, 1.37, 0.024), 0.09)
    for side in (-1, 1):
        # Wheel motor housings and suspension guards stay with the hull.
        for end in (-1, 1):
            y = end * 0.54
            p.drum(frame, (side * 0.285, y, -0.20), (side * 0.557, y, -0.20), 0.116)
            p.drum(alloy, (side * 0.43, y, -0.20), (side * 0.475, y, -0.20), 0.121)
            p.box(ink, (side * 0.40, y, -0.13), (0.19, 0.28, 0.16), 0.03)
            p.box(ember, (side * 0.459, y, 0.161), (0.083, 0.22, 0.04), 0.020)
            p.drum(alloy, (side * 0.462, y, 0.167), (side * 0.462, y, 0.187), 0.018, 6)

            # Paired lamp clusters. Rear lenses split into red and amber.
            p.box(ink, (side * 0.307, end * 0.769, 0.078), (0.245, 0.036, 0.104), 0.01)
            for k in (-1, 1):
                color = white if end > 0 else (red if k == 1 else ember)
                p.box(color, (side * (0.307 + k * 0.054), end * 0.789, 0.078),
                      (0.096, 0.016, 0.057))
            p.box(alloy, (side * 0.253, end * 0.735, -0.082), (0.098, 0.11, 0.13), 0.012)

        # Contrasting grab handles, side armor, access vents and sill.
        p.box(ember, (side * 0.51, 0, -0.038), (0.035, 0.44, 0.15), 0.012)
        p.box(ink, (side * 0.534, 0, -0.038), (0.022, 0.36, 0.105))
        for i in range(-2, 3):
            p.box(frame, (side * 0.548, i * 0.061, -0.035), (0.011, 0.023, 0.085))
        for y in (-0.37, 0.37):
            p.box(ink, (side * 0.465, y, 0.181), (0.068, 0.088, 0.079), 0.012)
        p.drum(alloy, (side * 0.465, -0.394, 0.215), (side * 0.465, 0.394, 0.215), 0.024)
    for end in (-1, 1):
        p.box(frame, (0, end * 0.760, -0.082), (0.88, 0.082, 0.083), 0.024, 0.008)
        p.box(alloy, (0, end * 0.795, -0.061), (0.390, 0.028, 0.094), 0.009)
        for i in range(-2, 3):
            p.box(ink, (i * 0.066, end * 0.81, -0.059), (0.042, 0.008, 0.045))

    # The posts stay fixed when a sensor head is knocked out of alignment.
    p.drum(frame, (0, 0, 0.16), (0, 0, 0.39), 0.085)
    p.drum(alloy, (0, 0, 0.32), (0, 0, 0.43), 0.069)
    p.box(alloy, (0, 0.538, 0.280), (0.077, 0.088, 0.245), 0.014)
    # A short rear telemetry whip and high-visibility ferrule identify port.
    p.drum(frame, (-0.37, -0.553, 0.12), (-0.37, -0.553, 0.25), 0.04)
    p.drum(ink, (-0.37, -0.553, 0.24), (-0.37, -0.553, 0.624), 0.01, 8)
    p.drum(ember, (-0.37, -0.553, 0.59), (-0.37, -0.553, 0.65), 0.019, 8)
    return p.build("Survey deck")


def sensor_heads(chassis):
    """Keep the heads in the local coordinates of their named sensor Empties."""
    lidar = node("Sensor_LiDAR", chassis, (0, 0, 0.48))
    p = Part()
    p.drum(ink, (0, 0, 0.405), (0, 0, 0.55), 0.157, 20)
    p.drum(glass, (0, 0, 0.449), (0, 0, 0.51), 0.16, 20)
    p.drum(teal, (0, 0, 0.483), (0, 0, 0.503), 0.162, 20)
    p.drum(alloy, (0, 0, 0.548), (0, 0, 0.567), 0.143, 20)
    p.drum(frame, (0, 0, 0.56), (0, 0, 0.571), 0.071, 12)
    # An orange index stripe shows the direction of the scan fan.
    p.box(ember, (0, 0.103, 0.569), (0.022, 0.062, 0.006))
    mesh = p.build("Scanner head")
    mesh.transform(lidar.matrix_basis.inverted())
    node("Scanner_Head", lidar, mesh=mesh)

    # The optical center is just outside the lens to keep the view clear.
    camera = node("Sensor_Camera", chassis, (0, 0.65, 0.44))
    camera.rotation_euler.x = radians(-9)
    p = Part()
    p.box(frame, (0, 0.550, 0.455), (0.275, 0.122, 0.150), 0.025, 0.014)
    p.box(ember, (0, 0.557, 0.523), (0.29, 0.152, 0.037), 0.012)
    p.drum(ink, (0, 0.590, 0.450), (0, 0.628, 0.445), 0.068, 16)
    p.drum(teal, (0, 0.623, 0.445), (0, 0.636, 0.443), 0.049, 16)
    p.drum(glass, (0, 0.630, 0.445), (0, 0.639, 0.442), 0.032, 12)
    mesh = p.build("Camera head")
    mesh.transform(camera.matrix_basis.inverted())
    node("Camera_Head", camera, mesh=mesh)


def battery():
    p = Part()
    p.box(alloy, (0, 0, 0), (0.68, 1.24, 0.186), 0.045, 0.012)
    p.box(ink, (0, 0, 0.096), (0.645, 1.208, 0.033), 0.041)
    p.box(ember, (0, 0, 0.126), (0.53, 1.160, 0.042), 0.057, 0.012)
    # Service hatch and a two-digit fleet mark facing the rear.
    p.box(frame, (0, -0.358, 0.151), (0.425, 0.334, 0.021), 0.024)
    for x in (-0.126, -0.022, 0.102):
        p.box(white, (x, -0.358, 0.163), (0.032, 0.201, 0.004))
    for end in (-1, 1):
        p.box(white, (-0.074, -0.358 + end * 0.0845, 0.163), (0.072, 0.032, 0.004))
    for side in (-1, 1):
        for y in (-0.23, 0.23):
            p.box(teal, (side * 0.295, y, 0.112), (0.039, 0.30, 0.010))
        for i in range(5):
            p.box(frame, (side * 0.118, 0.204 + i * 0.055, 0.148), (0.148, 0.027, 0.015))
    return p.build("Battery enclosure")


def build():
    bpy.context.window.scene = bpy.data.scenes.new("Survey rover")
    bpy.context.scene.unit_settings.system = "METRIC"
    root = node("Rover_MK1", None)
    chassis = node("Chassis", root, mesh=deck())
    node("Battery_Box", chassis, (0, 0, 0.10), battery())
    rail = Part()
    rail.box(alloy, (0, 0, 0), (0.04, 1.4, 0.04))
    rail_mesh = rail.build("Frame rail")
    for label, side in [("Left", -1), ("Right", 1)]:
        node("Frame_" + label, chassis, (side * 0.43, 0, 0), rail_mesh)
        tire = wheel(side)
        for end, y in [("F", 0.54), ("R", -0.54)]:
            node("Wheel_" + end + label[0], root, (side * 0.68, y, -0.20), tire)
    node("Sensor_IMU", chassis)
    sensor_heads(chassis)
    node("Axis_Right", root, (0.7, 0, 0))
    node("Axis_Forward", root, (0, 1.1, 0))
    node("Axis_Up", root, (0, 0, 0.8))
    DESTINATION.parent.mkdir(parents=True, exist_ok=True)
    result = bpy.ops.export_scene.gltf(
        filepath=str(DESTINATION), export_format="GLB", use_active_scene=True,
        export_yup=True, export_texcoords=False, export_normals=True,
        export_animations=False, export_cameras=False, export_lights=False,
    )
    if "FINISHED" not in result:
        raise RuntimeError("Blender could not export the MK1")


if __name__ == "__main__":
    # Linear RGB values. Shader names intentionally carry no physics IDs.
    ember = paint("Safety orange", (1.0, 0.252, 0.012), 0.09, 0.43)
    frame = paint("Slate", (0.063, 0.088, 0.119), 0.22)
    ink = paint("Charcoal", (0.015, 0.022, 0.032))
    alloy = paint("Satin silver", (0.64, 0.738, 0.768), 0.46, 0.45)
    rubber = paint("Sidewall", (0.016, 0.020, 0.028), 0, 0.90)
    tread = paint("Trail tread", (0.038, 0.048, 0.062), 0, 0.84)
    glass = paint("Optics", (0.004, 0.064, 0.110), 0.24, 0.18)
    teal = paint("Turquoise", (0.009, 0.890, 0.802), 0.06, 0.35)
    white = paint("Porcelain", (0.98, 0.99, 0.95), 0.03, 0.39)
    red = paint("Signal red", (1.0, 0.018, 0.008), 0.05, 0.37)
    build()

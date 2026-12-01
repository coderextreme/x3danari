import x3d
import anari
import helide
import numpy as np
from PIL import Image
import math
import time
import os

# --- Matplotlib for real-time display ---
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button

# --- Helper Functions ---

def parse_x3d_coord_index(coord_index):
    if not coord_index: return []
    flat_indices, polygons, current_poly = list(coord_index), [], []
    for idx in flat_indices:
        if idx == -1:
            if len(current_poly) >= 3: polygons.append(current_poly)
            current_poly = []
        else: current_poly.append(idx)
    if len(current_poly) >= 3: polygons.append(current_poly)
    triangles = []
    for poly in polygons:
        for i in range(1, len(poly) - 1): triangles.extend([poly[0], poly[i], poly[i + 1]])
    return triangles

def quat_from_axis_angle(axis, angle):
    axis_norm = np.linalg.norm(axis)
    if axis_norm < 1e-6:
        return np.array([0, 0, 0, 1], dtype=np.float32) # [x, y, z, w]
    axis = axis / axis_norm
    half_angle = angle / 2.0
    s = np.sin(half_angle)
    return np.array([axis[0] * s, axis[1] * s, axis[2] * s, np.cos(half_angle)], dtype=np.float32)

def get_matrix_from_quat(q):
    x, y, z, w = q
    m = np.identity(4, dtype=np.float32)
    m[0, 0] = 1 - 2*y*y - 2*z*z; m[0, 1] = 2*x*y - 2*w*z; m[0, 2] = 2*x*z + 2*w*y
    m[1, 0] = 2*x*y + 2*w*z; m[1, 1] = 1 - 2*x*x - 2*z*z; m[1, 2] = 2*y*z - 2*w*x
    m[2, 0] = 2*x*z - 2*w*y; m[2, 1] = 2*y*z + 2*w*x; m[2, 2] = 1 - 2*x*x - 2*y*y
    return m

# --- Camera State Helper ---
class CameraState:
    def __init__(self, look_from, look_at):
        self.look_at = np.array(look_at, dtype=np.float32)
        vec = np.array(look_from, dtype=np.float32) - self.look_at
        self.radius = np.linalg.norm(vec) if np.linalg.norm(vec) > 0 else 1.0
        self.azimuth = np.arctan2(vec[2], vec[0])
        self.elevation = np.arcsin(np.clip(vec[1] / self.radius, -1.0, 1.0)) if self.radius > 0 else 0
        self.is_dragging = False
        self.last_mouse_pos = (0, 0)

# --- H-Anim Data Helper ---
class HAnimData:
    def __init__(self):
        self.root_joint = None
        self.joints = {}
        self.base_vertices = None
        self.indices = None
        self.anari_geometry = None
        self.anari_vertex_array = None
        self.anari_index_array = None

# --- Main Renderer Class ---
class InteractiveAnariRenderer:
    def __init__(self, x3d_scene, width, height):
        self.width = width
        self.height = height
        self.x3d_scene = x3d_scene
        self.start_time = time.time()

        helide_dir = os.path.dirname(os.path.abspath(helide.__file__))
        self.library = anari.loadLibrary(
            f'helide,{helide_dir}{os.sep}',
            anari.error_status_handle
        )
        if self.library is None:
            self.library = anari.loadLibrary('helide', anari.error_status_handle)
        if self.library is None:
            raise RuntimeError("Could not load ANARI 'helide' library.")

        self.device = self.library.newDevice('default')
        if not self.device or self.device.handle == anari.ffi.NULL:
            raise RuntimeError("Could not create ANARI 'helide' device.")
        self.device.commitParameters()

        self._initialize_scene()
        self._setup_display()

    def _initialize_scene(self):
        self.world = self.device.newWorld()
        self.surfaces = []
        self.lights = []
        self.def_map = {}
        self.time_sensors = {}
        self.interpolators = {}
        self.pos_interpolators = {}
        self.routes = []
        self.touch_labels = {}
        self.menu_items = []
        self.timer_states = {}
        self.timer_routes = {}
        self.interp_routes = {}
        self.touch_routes = {}
        self.active_menu_touch = None
        self.hanim_humanoid = None
        self.viewpoint_node = None

        scene_node = self.x3d_scene.Scene
        self._traverse(scene_node)

        if self.viewpoint_node:
            pos = (
                self.viewpoint_node.position[0],
                self.viewpoint_node.position[1],
                -self.viewpoint_node.position[2],
            )
            at = tuple(getattr(self.viewpoint_node, 'centerOfRotation', (0.0, 1.0, 0.0)))
            if np.allclose(pos, at):
                at = (pos[0], pos[1], pos[2] + 1.0)
            self.initial_camera_pos = pos
            self.initial_camera_at = at
        else:
            self.initial_camera_pos = (0, 1, 3)
            self.initial_camera_at = (0, 1, 0)

        for interp in self.interpolators.values():
            kv = getattr(interp, 'keyValue', None)
            if kv:
                key_values_aa = np.array(kv, dtype=np.float32).reshape(-1, 4)
                interp.quaternionValue = [quat_from_axis_angle(aa[:3], aa[3]) for aa in key_values_aa]
            else:
                interp.quaternionValue = []

        for interp in self.pos_interpolators.values():
            kv = getattr(interp, 'keyValue', None)
            if kv:
                interp.vectorValue = np.array(kv, dtype=np.float32).reshape(-1, 3)
            else:
                interp.vectorValue = np.empty((0, 3), dtype=np.float32)

        # Build X3D ROUTE graph: TouchSensor -> TimeSensor -> Interpolator -> Joint
        for route in self.routes:
            if route.fromField == 'touchTime':
                entry = self.touch_routes.setdefault(route.fromNode, {'start': [], 'stop': []})
                if route.toField == 'set_startTime':
                    entry['start'].append(route.toNode)
                elif route.toField == 'set_stopTime':
                    entry['stop'].append(route.toNode)
            elif route.fromField == 'fraction_changed' and route.toField == 'set_fraction':
                self.timer_routes.setdefault(route.fromNode, []).append(route.toNode)
            elif 'value_changed' in route.fromField:
                self.interp_routes.setdefault(route.fromNode, []).append((route.toField, route.toNode))

        # Initialize TimeSensor states (in X3D, loop=True sensors start active at t=0)
        for timer_def, timer_node in self.time_sensors.items():
            enabled = getattr(timer_node, 'enabled', True)
            loop = getattr(timer_node, 'loop', False)
            self.timer_states[timer_def] = {
                'node': timer_node,
                'active': bool(enabled and loop),
                'start_time': self.start_time,
            }

        # Populate menu items in scene order if touchTime -> TimeSensor routes exist
        for touch_def, actions in self.touch_routes.items():
            if actions['start'] or actions['stop']:
                label = self.touch_labels.get(touch_def, touch_def.replace('_Touch', ''))
                self.menu_items.append({'touch_def': touch_def, 'label': label})

        humanoid_node = next((n for n in self.def_map.values() if isinstance(n, x3d.HAnimHumanoid)), None)

        if humanoid_node:
            self.hanim_humanoid = HAnimData()
            self._setup_hanim_rigid(humanoid_node)
            if self.surfaces:
                self.surface_array = self.device.newArray1D(self.surfaces, anari.SURFACE)
                self.world.setParameter('surface', anari.ARRAY1D, self.surface_array)

        light = self.device.newLight("directional")
        light.setParameter('direction', anari.FLOAT32_VEC3, (0.2, -1.0, -1.0))
        light.setParameter('irradiance', anari.FLOAT32, 2.0)
        light.commitParameters()
        self.lights.append(light)

        if self.lights:
            self.light_array = self.device.newArray1D(self.lights, anari.LIGHT)
            self.world.setParameter('light', anari.ARRAY1D, self.light_array)
        self.world.commitParameters()

    def _traverse(self, node):
        node_def = getattr(node, 'DEF', None)
        if node_def:
            self.def_map[node_def] = node

        if isinstance(node, x3d.TimeSensor):
            if node_def:
                self.time_sensors[node_def] = node
        elif isinstance(node, x3d.OrientationInterpolator):
            if node_def:
                self.interpolators[node_def] = node
        elif isinstance(node, x3d.PositionInterpolator):
            if node_def:
                self.pos_interpolators[node_def] = node
        elif isinstance(node, x3d.ROUTE):
            self.routes.append(node)
        elif isinstance(node, x3d.Viewpoint):
            if not self.viewpoint_node:
                self.viewpoint_node = node

        nodes_to_visit = []
        if hasattr(node, 'children') and node.children:
            nodes_to_visit.extend(node.children)
            # Pair any DEF'd TouchSensor with a sibling Text label in the same Transform/Group
            touch_defs = [
                getattr(c, 'DEF', None)
                for c in node.children
                if isinstance(c, x3d.TouchSensor) and getattr(c, 'DEF', None)
            ]
            if touch_defs:
                label_text = None
                for c in node.children:
                    if isinstance(c, x3d.Shape):
                        resolved_shape = self._resolve_node(c)
                        geom = getattr(resolved_shape, 'geometry', None)
                        if geom is not None:
                            resolved_geom = self._resolve_node(geom)
                            if isinstance(resolved_geom, x3d.Text):
                                strings = getattr(resolved_geom, 'string', [])
                                if strings:
                                    label_text = " ".join(s.strip() for s in strings if s.strip())
                                    break
                if label_text:
                    for t_def in touch_defs:
                        self.touch_labels[t_def] = label_text

        if hasattr(node, 'skeleton') and node.skeleton:
            nodes_to_visit.extend(node.skeleton)

        for child in nodes_to_visit:
            self._traverse(child)

    def _resolve_node(self, node):
        use_name = getattr(node, 'USE', None)
        if use_name and use_name in self.def_map:
            return self.def_map[use_name]
        return node

    def _get_transform_matrix(self, node):
        if not isinstance(node, (x3d.HAnimSite, x3d.Transform)):
            return np.identity(4, dtype=np.float32)
        trans = getattr(node, 'translation', (0, 0, 0)) or (0, 0, 0)
        scale = getattr(node, 'scale', (1, 1, 1)) or (1, 1, 1)
        rot = getattr(node, 'rotation', (0, 1, 0, 0)) or (0, 1, 0, 0)
        T = np.identity(4, dtype=np.float32)
        T[:3, 3] = trans
        R = get_matrix_from_quat(quat_from_axis_angle(rot[:3], rot[3]))
        S = np.diag(list(scale) + [1.0]).astype(np.float32)
        return T @ R @ S

    def _multiply_quaternions(self, q1, q2):
        x1, y1, z1, w1 = q1; x2, y2, z2, w2 = q2
        w = w1*w2 - x1*x2 - y1*y2 - z1*z2; x = w1*x2 + x1*w2 + y1*z2 - z1*y2
        y = w1*y2 - x1*z2 + y1*w2 + z1*x2; z = w1*z2 + x1*y2 - y1*x2 + z1*w2
        result = np.array([x, y, z, w], dtype=np.float32)
        norm = np.linalg.norm(result)
        if norm > 1e-6: result /= norm
        return result

    def _setup_hanim_rigid(self, humanoid_node):
        self.hanim_humanoid.root_joint = next(
            (n for n in humanoid_node.skeleton if isinstance(n, x3d.HAnimJoint)),
            None
        )
        if self.hanim_humanoid.root_joint is None:
            return

        all_vertices, all_indices = [], []

        def build_skeleton_map(joint_node, parent_node=None):
            if not isinstance(joint_node, x3d.HAnimJoint) or not getattr(joint_node, 'DEF', None):
                return
            name = joint_node.DEF
            rot = getattr(joint_node, 'rotation', (0, 1, 0, 0)) or (0, 1, 0, 0)
            initial_rotation = quat_from_axis_angle(rot[:3], rot[3])
            self.hanim_humanoid.joints[name] = {
                'node': joint_node,
                'parent': parent_node.DEF if parent_node else None,
                'children': [
                    child.DEF for child in joint_node.children
                    if isinstance(child, x3d.HAnimJoint) and getattr(child, 'DEF', None)
                ],
                'initial_rotation': initial_rotation,
                'current_rotation': initial_rotation,
                'current_translation': np.zeros(3, dtype=np.float32),
                'vertex_range': (0, 0),
                'bind_pose_matrix': np.identity(4, dtype=np.float32),
                'inv_bind_pose_matrix': np.identity(4, dtype=np.float32),
            }
            for child in joint_node.children:
                if isinstance(child, x3d.HAnimJoint):
                    build_skeleton_map(child, parent_node=joint_node)

        build_skeleton_map(self.hanim_humanoid.root_joint)

        def append_geometry(geom, transform):
            verts, inds = [], []

            if isinstance(geom, x3d.Cylinder):
                h2, r, sides = geom.height / 2.0, geom.radius, 16
                for i in range(sides):
                    angle = 2 * math.pi * i / sides
                    x, z = r * math.cos(angle), r * math.sin(angle)
                    verts.extend([[x, -h2, z], [x, h2, z]])
                for i in range(sides):
                    p1, p2 = i * 2, ((i + 1) % sides) * 2
                    inds.extend([p1, p2, p2 + 1, p1, p2 + 1, p1 + 1])

            elif isinstance(geom, x3d.Sphere):
                r, lats, longs = geom.radius, 10, 10
                for i in range(lats + 1):
                    lat_angle = math.pi * (-0.5 + i / lats)
                    xy, y_val = math.cos(lat_angle), math.sin(lat_angle)
                    for j in range(longs + 1):
                        long_angle = 2 * math.pi * j / longs
                        x_val, z_val = math.cos(long_angle), math.sin(long_angle)
                        verts.append([xy * x_val * r, y_val * r, xy * z_val * r])
                for i in range(lats):
                    for j in range(longs):
                        p1 = i * (longs + 1) + j
                        p2 = (i + 1) * (longs + 1) + j
                        p3 = i * (longs + 1) + j + 1
                        p4 = (i + 1) * (longs + 1) + j + 1
                        inds.extend([p1, p2, p4, p1, p4, p3])

            elif isinstance(geom, x3d.Cone):
                h2, r, sides = geom.height / 2.0, geom.bottomRadius, 16
                verts.append([0, h2, 0])
                for i in range(sides):
                    angle = 2 * math.pi * i / sides
                    x, z = r * math.cos(angle), r * math.sin(angle)
                    verts.append([x, -h2, z])
                for i in range(1, sides + 1):
                    inds.extend([0, (i % sides) + 1, i])

            elif isinstance(geom, x3d.Box):
                hx, hy, hz = [s / 2.0 for s in geom.size]
                verts = [
                    [-hx, -hy, -hz], [ hx, -hy, -hz], [ hx,  hy, -hz], [-hx,  hy, -hz],
                    [-hx, -hy,  hz], [ hx, -hy,  hz], [ hx,  hy,  hz], [-hx,  hy,  hz],
                ]
                inds = [
                    0, 2, 1, 0, 3, 2,
                    4, 5, 6, 4, 6, 7,
                    0, 1, 5, 0, 5, 4,
                    2, 3, 7, 2, 7, 6,
                    0, 4, 7, 0, 7, 3,
                    1, 2, 6, 1, 6, 5,
                ]

            elif isinstance(geom, x3d.IndexedFaceSet) and geom.coord is not None:
                coord_node = self._resolve_node(geom.coord)
                pts = getattr(coord_node, 'point', [])
                tris = parse_x3d_coord_index(getattr(geom, 'coordIndex', []))
                if pts and tris:
                    verts = [list(p) for p in pts]
                    inds = tris

            elif isinstance(geom, x3d.LineSet) and geom.coord is not None:
                coord_node = self._resolve_node(geom.coord)
                pts = np.array(getattr(coord_node, 'point', []), dtype=np.float32).reshape(-1, 3)
                v_counts = getattr(geom, 'vertexCount', []) or [len(pts)]
                radius, sides, idx = 0.0025, 4, 0
                for count in v_counts:
                    for k in range(count - 1):
                        p0, p1 = pts[idx + k], pts[idx + k + 1]
                        seg = p1 - p0
                        length = np.linalg.norm(seg)
                        if length < 1e-6:
                            continue
                        d = seg / length
                        up = np.array([0, 1, 0], dtype=np.float32) if abs(d[1]) < 0.9 else np.array([1, 0, 0], dtype=np.float32)
                        u = np.cross(d, up); u /= np.linalg.norm(u)
                        v = np.cross(d, u)
                        base = len(verts)
                        for s in range(sides):
                            ang = 2 * math.pi * s / sides
                            off = (math.cos(ang) * u + math.sin(ang) * v) * radius
                            verts.append((p0 + off).tolist())
                            verts.append((p1 + off).tolist())
                        for s in range(sides):
                            a = base + s * 2
                            b = base + ((s + 1) % sides) * 2
                            inds.extend([a, b, b + 1, a, b + 1, a + 1])
                    idx += count

            if verts and inds:
                offset = len(all_vertices)
                verts_h = np.hstack((np.array(verts, dtype=np.float32), np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (transform @ verts_h.T).T[:, :3]
                all_vertices.extend(transformed_verts.tolist())
                all_indices.extend((np.array(inds) + offset).tolist())

        def collect_from_node(node, parent_transform):
            node = self._resolve_node(node)
            if isinstance(node, x3d.HAnimJoint):
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                geom = getattr(node, 'geometry', None)
                if geom is not None:
                    append_geometry(self._resolve_node(geom), local_transform)
                return
            for child in getattr(node, 'children', []):
                collect_from_node(child, local_transform)

        for joint_name, joint_info in self.hanim_humanoid.joints.items():
            joint_node = joint_info['node']
            joint_vertex_start_index = len(all_vertices)
            for child in joint_node.children:
                if isinstance(child, x3d.HAnimSegment):
                    collect_from_node(child, np.identity(4, dtype=np.float32))
            joint_info['vertex_range'] = (joint_vertex_start_index, len(all_vertices))

        def calculate_bind_poses(joint_name, parent_bind_matrix):
            joint_info = self.hanim_humanoid.joints[joint_name]
            parent_name = joint_info['parent']
            parent_center = np.array([0, 0, 0], dtype=np.float32)
            if parent_name:
                parent_center = np.array(self.hanim_humanoid.joints[parent_name]['node'].center)
            joint_center = np.array(joint_info['node'].center)
            local_translation_mat = np.identity(4, dtype=np.float32)
            local_translation_mat[:3, 3] = joint_center - parent_center
            rotation_mat = get_matrix_from_quat(joint_info['initial_rotation'])
            local_matrix = local_translation_mat @ rotation_mat
            bind_matrix = parent_bind_matrix @ local_matrix
            joint_info['bind_pose_matrix'] = bind_matrix
            joint_info['inv_bind_pose_matrix'] = np.linalg.inv(bind_matrix)
            for child_name in joint_info['children']:
                calculate_bind_poses(child_name, bind_matrix)

        calculate_bind_poses(self.hanim_humanoid.root_joint.DEF, np.identity(4, dtype=np.float32))

        self.hanim_humanoid.base_vertices = np.ascontiguousarray(
            np.array(all_vertices, dtype=np.float32).reshape(-1, 3)
        )
        self.hanim_humanoid.indices = np.ascontiguousarray(
            np.array(all_indices, dtype=np.uint32).reshape(-1, 3)
        )

        if len(self.hanim_humanoid.base_vertices) == 0 or len(self.hanim_humanoid.indices) == 0:
            return

        geom = self.device.newGeometry("triangle")
        self.hanim_humanoid.anari_vertex_array = self.device.newArray1D(
            self.hanim_humanoid.base_vertices, anari.FLOAT32_VEC3
        )
        self.hanim_humanoid.anari_index_array = self.device.newArray1D(
            self.hanim_humanoid.indices, anari.UINT32_VEC3
        )
        geom.setParameter("vertex.position", anari.ARRAY1D, self.hanim_humanoid.anari_vertex_array)
        geom.setParameter("primitive.index", anari.ARRAY1D, self.hanim_humanoid.anari_index_array)
        geom.commitParameters()
        self.hanim_humanoid.anari_geometry = geom

        mat = self.device.newMaterial("matte")
        mat.setParameter('color', anari.FLOAT32_VEC3, (0.6, 0.6, 0.6))
        mat.commitParameters()
        self.material = mat

        surface = self.device.newSurface()
        surface.setParameter('geometry', anari.GEOMETRY, geom)
        surface.setParameter('material', anari.MATERIAL, mat)
        surface.commitParameters()
        self.surfaces.append(surface)

    def _trigger_menu_touch(self, touch_def):
        actions = self.touch_routes.get(touch_def)
        if not actions:
            return
        now = time.time()
        for timer_def in actions['stop']:
            if timer_def in self.timer_states:
                self.timer_states[timer_def]['active'] = False
        for timer_def in actions['start']:
            if timer_def in self.timer_states:
                self.timer_states[timer_def]['active'] = True
                self.timer_states[timer_def]['start_time'] = now

        self.active_menu_touch = touch_def
        for item_touch, btn in getattr(self, 'menu_button_map', {}).items():
            is_selected = (item_touch == touch_def)
            btn.color = '#d9862b' if is_selected else '#2c4a34'
            btn.hovercolor = '#e89d4a' if is_selected else '#3d6b49'
            btn.ax.set_facecolor(btn.color)
        self.fig.canvas.draw_idle()

    def _animate_scene(self, t):
        if not self.hanim_humanoid: return
        self._animate_scene_rigid(t)

    def _animate_scene_rigid(self, t):
        if self.hanim_humanoid.root_joint is None or self.hanim_humanoid.anari_geometry is None:
            return

        now = self.start_time + t
        active_timers = [
            (name, state) for name, state in self.timer_states.items() if state['active']
        ]

        if active_timers:
            for joint_info in self.hanim_humanoid.joints.values():
                joint_info['current_rotation'] = joint_info['initial_rotation']
                joint_info['current_translation'] = np.zeros(3, dtype=np.float32)

            for timer_def, state in active_timers:
                timer_node = state['node']
                interval = getattr(timer_node, 'cycleInterval', 1.0) or 1.0
                elapsed = max(0.0, now - state['start_time'])
                if not getattr(timer_node, 'loop', False) and elapsed >= interval:
                    state['active'] = False
                    fraction = 1.0
                else:
                    fraction = (elapsed % interval) / interval

                for interp_def in self.timer_routes.get(timer_def, []):
                    for to_field, joint_def in self.interp_routes.get(interp_def, []):
                        if joint_def not in self.hanim_humanoid.joints:
                            continue
                        if to_field == 'set_rotation' and interp_def in self.interpolators:
                            interp = self.interpolators[interp_def]
                            if interp.quaternionValue:
                                init_rot = self.hanim_humanoid.joints[joint_def]['initial_rotation']
                                anim_rot = self._get_interpolated_value(interp, fraction)
                                self.hanim_humanoid.joints[joint_def]['current_rotation'] = (
                                    self._multiply_quaternions(anim_rot, init_rot)
                                )
                        elif to_field == 'set_translation' and interp_def in self.pos_interpolators:
                            interp = self.pos_interpolators[interp_def]
                            if len(interp.vectorValue) > 0:
                                self.hanim_humanoid.joints[joint_def]['current_translation'] = (
                                    self._get_interpolated_vector(interp, fraction)
                                )

        deformed_vertices = np.copy(self.hanim_humanoid.base_vertices)

        def update_transforms(joint_name, parent_world_matrix):
            joint_info = self.hanim_humanoid.joints[joint_name]
            parent_name = joint_info['parent']
            parent_center = np.array([0, 0, 0], dtype=np.float32)
            if parent_name:
                parent_center = np.array(self.hanim_humanoid.joints[parent_name]['node'].center)

            joint_center = np.array(joint_info['node'].center)
            local_translation_mat = np.identity(4, dtype=np.float32)
            local_translation_mat[:3, 3] = (joint_center - parent_center) + joint_info['current_translation']
            rotation_mat = get_matrix_from_quat(joint_info['current_rotation'])
            local_matrix = local_translation_mat @ rotation_mat
            world_matrix = parent_world_matrix @ local_matrix

            transform_for_verts = world_matrix @ joint_info['inv_bind_pose_matrix']
            start, end = joint_info['vertex_range']
            if end > start:
                verts_h = np.hstack((self.hanim_humanoid.base_vertices[start:end], np.ones((end - start, 1))))
                transformed_verts = (transform_for_verts @ verts_h.T).T[:, :3]
                deformed_vertices[start:end] = transformed_verts

            for child_name in joint_info['children']:
                update_transforms(child_name, world_matrix)

        y_rot_180_quat = quat_from_axis_angle([0, 1, 0], math.pi)
        root_transform = get_matrix_from_quat(y_rot_180_quat)
        update_transforms(self.hanim_humanoid.root_joint.DEF, root_transform)

        deformed_vertices = np.ascontiguousarray(deformed_vertices, dtype=np.float32)
        self.hanim_humanoid.anari_vertex_array = self.device.newArray1D(
            deformed_vertices, anari.FLOAT32_VEC3
        )
        self.hanim_humanoid.anari_geometry.setParameter(
            "vertex.position", anari.ARRAY1D, self.hanim_humanoid.anari_vertex_array
        )
        self.hanim_humanoid.anari_geometry.commitParameters()

    def _get_interpolated_value(self, interpolator, fraction):
        keys = interpolator.key
        values = interpolator.quaternionValue
        n = min(len(keys), len(values))
        if n == 0:
            return np.array([0, 0, 0, 1], dtype=np.float32)

        if fraction <= keys[0]: return values[0]
        if fraction >= keys[n - 1]: return values[n - 1]

        for i in range(n - 1):
            if keys[i] <= fraction < keys[i + 1]:
                t = (fraction - keys[i]) / (keys[i + 1] - keys[i])
                q1, q2 = values[i], values[i + 1]

                dot = np.dot(q1, q2)
                if dot < 0:
                    q2, dot = -q2, -dot

                if dot > 0.9995:
                    result = q1 + t * (q2 - q1)
                else:
                    theta_0 = np.arccos(dot)
                    sin_theta_0 = np.sin(theta_0)
                    if sin_theta_0 > 1e-6:
                        s0 = np.sin((1 - t) * theta_0) / sin_theta_0
                        s1 = np.sin(t * theta_0) / sin_theta_0
                        result = (s0 * q1) + (s1 * q2)
                    else:
                        result = q1 + t * (q2 - q1)

                return result / np.linalg.norm(result)
        return values[n - 1]

    def _get_interpolated_vector(self, interpolator, fraction):
        keys = interpolator.key
        values = interpolator.vectorValue
        n = min(len(keys), len(values))
        if n == 0:
            return np.zeros(3, dtype=np.float32)

        if fraction <= keys[0]: return values[0]
        if fraction >= keys[n - 1]: return values[n - 1]

        for i in range(n - 1):
            if keys[i] <= fraction < keys[i + 1]:
                t = (fraction - keys[i]) / (keys[i + 1] - keys[i])
                return (1.0 - t) * values[i] + t * values[i + 1]
        return values[n - 1]

    def _setup_display(self):
        has_menu = len(self.menu_items) > 0
        render_w_frac = 0.82 if has_menu else 1.0
        render_h_frac = 0.94
        render_w = max(1, int(round(self.width * render_w_frac)))
        render_h = max(1, int(round(self.height * render_h_frac)))

        self.cam_state = CameraState(self.initial_camera_pos, self.initial_camera_at)
        self.camera = self.device.newCamera("perspective")
        self.camera.setParameter('aspect', anari.FLOAT32, render_w / render_h)
        self.camera.setParameter('fovy', anari.FLOAT32, math.radians(60.0))
        self._update_camera()

        self.renderer = self.device.newRenderer("default")
        bg_values = np.array(
            ((.9, .9, .9, 1.), (.15, .25, .8, 1.)), dtype=np.float32
        ).reshape((1, 2, 4))
        self.bg_gradient = self.device.newArray2D(bg_values, anari.FLOAT32_VEC4)
        self.renderer.setParameter('background', anari.ARRAY2D, self.bg_gradient)
        self.renderer.commitParameters()

        self.frame = self.device.newFrame()
        self.frame.setParameter('size', anari.UINT32_VEC2, (render_w, render_h))
        self.frame.setParameter('channel.color', anari.DATA_TYPE, anari.UFIXED8_RGBA_SRGB)
        self.frame.setParameter('world', anari.WORLD, self.world)
        self.frame.setParameter('camera', anari.CAMERA, self.camera)
        self.frame.setParameter('renderer', anari.RENDERER, self.renderer)
        self.frame.commitParameters()

        self.fig = plt.figure(figsize=(self.width / 100, self.height / 100))
        self.ax = self.fig.add_axes([0.0, 0.0, render_w_frac, render_h_frac])
        self.image_display = self.ax.imshow(np.zeros((render_h, render_w, 4), dtype=np.uint8))
        self.ax.set_title("Drag to orbit, Scroll to zoom")
        self.ax.invert_yaxis()
        self.ax.axis('off')

        self.menu_buttons = []
        self.menu_button_map = {}
        if has_menu:
            self.fig.text(
                0.91, 0.96, "Animations",
                ha='center', va='center', fontsize=10, fontweight='bold'
            )
            n = len(self.menu_items)
            top, bottom = 0.92, 0.02
            slot_h = (top - bottom) / n
            btn_h = slot_h * 0.82
            for idx, item in enumerate(self.menu_items):
                y = top - (idx + 1) * slot_h + (slot_h - btn_h) * 0.5
                btn_ax = self.fig.add_axes([0.835, y, 0.15, btn_h])
                btn = Button(btn_ax, item['label'], color='#2c4a34', hovercolor='#3d6b49')
                btn.label.set_color('white')
                btn.label.set_fontsize(8.5)
                touch_def = item['touch_def']
                btn.on_clicked(lambda _event, td=touch_def: self._trigger_menu_touch(td))
                self.menu_buttons.append(btn)
                self.menu_button_map[touch_def] = btn

    def run(self):
        self._setup_interaction_handlers()
        self._ani = FuncAnimation(self.fig, self._update_frame, cache_frame_data=False, interval=16, blit=True)
        try:
            plt.show()
        finally:
            self.close()

    def close(self):
        self.menu_buttons = []
        self.menu_button_map = {}
        self.frame = None
        self.camera = None
        self.renderer = None
        self.bg_gradient = None
        self.world = None
        self.surface_array = None
        self.light_array = None
        self.surfaces = []
        self.lights = []
        self.hanim_humanoid = None
        self.material = None
        self.device = None
        self.library = None

    def _update_frame(self, frame_num):
        elapsed_time = time.time() - self.start_time
        self._animate_scene(elapsed_time)
        self._update_camera()
        self.frame.renderFrame()
        self.frame.frameReady(anari.WAIT)
        pixel_data = self.frame.channelAsNdarray('channel.color')
        self.image_display.set_data(pixel_data)
        return [self.image_display]

    def _update_camera(self):
        s = self.cam_state
        x = s.radius * np.cos(s.elevation) * np.cos(s.azimuth)
        y = s.radius * np.sin(s.elevation)
        z = s.radius * np.cos(s.elevation) * np.sin(s.azimuth)
        pos = s.look_at + np.array([x, y, z], dtype=np.float32)
        direction = s.look_at - pos
        norm = np.linalg.norm(direction)
        if norm > 1e-6:
            direction = direction / norm
        self.camera.setParameter('position', anari.FLOAT32_VEC3, pos.tolist())
        self.camera.setParameter('direction', anari.FLOAT32_VEC3, direction.tolist())
        self.camera.setParameter('up', anari.FLOAT32_VEC3, (0.0, 1.0, 0.0))
        self.camera.commitParameters()

    def _setup_interaction_handlers(self):
        self.fig.canvas.mpl_connect('button_press_event', self._on_press)
        self.fig.canvas.mpl_connect('button_release_event', self._on_release)
        self.fig.canvas.mpl_connect('motion_notify_event', self._on_motion)
        self.fig.canvas.mpl_connect('scroll_event', self._on_scroll)

    def _on_press(self, event):
        if event.inaxes != self.ax: return
        self.last_mouse_pos = (event.x, event.y)
        self.cam_state.is_dragging = True

    def _on_release(self, event):
        self.cam_state.is_dragging = False

    def _on_motion(self, event):
        if not self.cam_state.is_dragging or event.inaxes != self.ax: return
        dx, dy = event.x - self.last_mouse_pos[0], event.y - self.last_mouse_pos[1]
        self.last_mouse_pos = (event.x, event.y)
        self.cam_state.azimuth -= dx * 0.01
        self.cam_state.elevation = np.clip(self.cam_state.elevation + dy * 0.01, -np.pi/2 + 0.01, np.pi/2 - 0.01)

    def _on_scroll(self, event):
        if event.inaxes != self.ax: return
        self.cam_state.radius = max(0.2, self.cam_state.radius * (0.9 if event.button == 'up' else 1.1))

# --- Main execution block ---
if __name__ == "__main__":
    try:
        #from walking_man_gemini3 import X3D0 as scene_to_render
        #print("Rendering scene from 'walking_man_gemini3.py'...")
        #from JinScaledV2L1LOA4Markers11eJoe2Demo5SkinNoSkin3 import X3D0 as scene_to_render
        #print("Rendering scene from 'JinScaledV2L1LOA4Markers11eJoe2Demo5SkinNoSkin3.py'...")
        #from JinLOA4Animated import X3D0 as scene_to_render
        #print("Rendering scene from 'JinLOA4Animated.py'...")
        from JinHumanoidMinus2 import X3D0 as scene_to_render
        print("Rendering scene from 'JinHumanoidMinus2.py'...")
    except ImportError as e:
        print(f"Could not import scene file ({e}). Ensure it is in the same directory.")
        scene_to_render = x3d.X3D(Scene=x3d.Scene(children=[x3d.Viewpoint()]))
    renderer = InteractiveAnariRenderer(scene_to_render, width=1024, height=768)
    renderer.run()

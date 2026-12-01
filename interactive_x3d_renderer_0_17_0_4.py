import x3d
import anari
import helide
import numpy as np
from PIL import Image
import base64
import io
import math
import time
import os
import urllib.request
import urllib.parse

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

def parse_x3d_polygons(coord_index):
    if not coord_index:
        return []
    polygons, current_poly = [], []
    for idx in coord_index:
        if idx == -1:
            if len(current_poly) >= 3:
                polygons.append(current_poly)
            current_poly = []
        else:
            current_poly.append(idx)
    if len(current_poly) >= 3:
        polygons.append(current_poly)
    return polygons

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
        self.skin_coord_node = None

# --- Main Renderer Class ---
class InteractiveAnariRenderer:
    def __init__(self, x3d_scene, width, height, scene_dir=None):
        self.width = width
        self.height = height
        self.x3d_scene = x3d_scene
        self.scene_dir = scene_dir or os.getcwd()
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
        self.texture_cache = {}
        self.render_batches = []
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
        else:
            self._setup_static_scene(scene_node)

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
        if node is None:
            return None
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

    def _load_image_from_url_list(self, url_list):
        if not url_list:
            return None
        if isinstance(url_list, str):
            url_list = [url_list]

        cache_key = tuple(str(u) for u in url_list)
        if cache_key in self.texture_cache:
            return self.texture_cache[cache_key]

        for raw_url in url_list:
            if not raw_url:
                continue
            url = str(raw_url).strip()
            if (url.startswith('"') and url.endswith('"')) or (url.startswith("'") and url.endswith("'")):
                url = url[1:-1].strip()
            if not url:
                continue

            try:
                img = None
                parsed = urllib.parse.urlparse(url)

                if parsed.scheme in ('http', 'https'):
                    req = urllib.request.Request(
                        url,
                        headers={'User-Agent': 'Mozilla/5.0 (InteractiveX3DRenderer)'}
                    )
                    with urllib.request.urlopen(req, timeout=10) as resp:
                        data = resp.read()
                    img = Image.open(io.BytesIO(data))

                elif parsed.scheme == 'data' and ';base64,' in url:
                    b64_data = url.split(';base64,', 1)[1]
                    img = Image.open(io.BytesIO(base64.b64decode(b64_data)))

                else:
                    candidates = []
                    if parsed.scheme == 'file':
                        local_path = urllib.request.url2pathname(parsed.path)
                        if parsed.netloc:
                            local_path = f"//{parsed.netloc}{local_path}"
                        candidates.append(local_path)
                    else:
                        candidates.append(url)
                        if not os.path.isabs(url):
                            candidates.append(os.path.join(self.scene_dir, url))
                            candidates.append(os.path.join(self.scene_dir, os.path.basename(url)))
                            candidates.append(os.path.basename(url))

                    for path in candidates:
                        if path and os.path.isfile(path):
                            img = Image.open(path)
                            url = path
                            break

                    if img is None:
                        raise FileNotFoundError(f"File not found in candidates: {candidates}")

                img_rgba = img.convert('RGBA')
                # Flip vertically so UV (0, 0) corresponds to bottom-left per X3D / ANARI convention
                rgba_float = np.flipud(np.asarray(img_rgba, dtype=np.float32) / 255.0)
                rgba_float = np.ascontiguousarray(rgba_float, dtype=np.float32)
                self.texture_cache[cache_key] = (rgba_float, img.mode)
                print(f"Loaded ImageTexture: {url} ({img_rgba.width}x{img_rgba.height})")
                return self.texture_cache[cache_key]

            except Exception as exc:
                print(f"ImageTexture URL failed ({url}): {exc}")

        print(f"All ImageTexture URLs failed: {list(cache_key)}; falling back to Material color.")
        self.texture_cache[cache_key] = None
        return None

    def _extract_shape_appearance(self, shape_node, geom_node):
        diffuse_color = (0.6, 0.6, 0.6)
        tex_info = None
        tex_transform = None

        app = self._resolve_node(getattr(shape_node, 'appearance', None))
        if isinstance(app, x3d.Appearance):
            mat = self._resolve_node(getattr(app, 'material', None))
            if isinstance(mat, x3d.Material):
                dc = getattr(mat, 'diffuseColor', None)
                if dc is not None and len(dc) >= 3:
                    diffuse_color = (float(dc[0]), float(dc[1]), float(dc[2]))
            tex = self._resolve_node(getattr(app, 'texture', None))
            if isinstance(tex, x3d.ImageTexture):
                urls = getattr(tex, 'url', None)
                loaded = self._load_image_from_url_list(urls)
                if loaded is not None:
                    rgba_float, orig_mode = loaded
                    if orig_mode in ('L', 'LA'):
                        rgba_float = np.copy(rgba_float)
                        rgba_float[..., 0] *= diffuse_color[0]
                        rgba_float[..., 1] *= diffuse_color[1]
                        rgba_float[..., 2] *= diffuse_color[2]
                    tex_info = {
                        'urls': tuple(str(u) for u in (urls if isinstance(urls, (list, tuple)) else [urls])),
                        'rgba': rgba_float,
                        'repeat_s': bool(getattr(tex, 'repeatS', True)),
                        'repeat_t': bool(getattr(tex, 'repeatT', True)),
                    }
            tt = self._resolve_node(getattr(app, 'textureTransform', None))
            if isinstance(tt, x3d.TextureTransform):
                tex_transform = tt

        elif isinstance(geom_node, x3d.LineSet):
            color_node = self._resolve_node(getattr(geom_node, 'color', None))
            if isinstance(color_node, x3d.Color):
                colors = getattr(color_node, 'color', None)
                if colors and len(colors) > 0:
                    c0 = colors[0]
                    diffuse_color = (float(c0[0]), float(c0[1]), float(c0[2]))

        if tex_info is not None:
            app_key = ('tex', tex_info['urls'], tex_info['repeat_s'], tex_info['repeat_t'], diffuse_color if tex_info else None)
        else:
            app_key = ('col', diffuse_color)

        return app_key, diffuse_color, tex_info, tex_transform

    def _apply_texture_transform(self, uvs, tex_transform):
        if tex_transform is None or len(uvs) == 0:
            return uvs
        center = np.array(getattr(tex_transform, 'center', (0.0, 0.0)) or (0.0, 0.0), dtype=np.float32)
        scale = np.array(getattr(tex_transform, 'scale', (1.0, 1.0)) or (1.0, 1.0), dtype=np.float32)
        rot = float(getattr(tex_transform, 'rotation', 0.0) or 0.0)
        trans = np.array(getattr(tex_transform, 'translation', (0.0, 0.0)) or (0.0, 0.0), dtype=np.float32)

        p = uvs - center
        p = p * scale
        if abs(rot) > 1e-7:
            c, s = math.cos(rot), math.sin(rot)
            x = p[:, 0] * c - p[:, 1] * s
            y = p[:, 0] * s + p[:, 1] * c
            p = np.column_stack((x, y))
        return (p + center + trans).astype(np.float32)

    def _default_planar_uvs(self, pts_arr):
        if len(pts_arr) == 0:
            return np.zeros((0, 2), dtype=np.float32)
        mins = pts_arr.min(axis=0)
        spans = pts_arr.max(axis=0) - mins
        axes = np.argsort(spans)[::-1]
        ax_s, ax_t = axes[0], axes[1]
        span_s = spans[ax_s] if spans[ax_s] > 1e-6 else 1.0
        span_t = spans[ax_t] if spans[ax_t] > 1e-6 else 1.0
        u = (pts_arr[:, ax_s] - mins[ax_s]) / span_s
        v = (pts_arr[:, ax_t] - mins[ax_t]) / span_t
        return np.column_stack((u, v)).astype(np.float32)

    def _tessellate_geometry(self, geom):
        verts, uvs, inds = [], [], []
        orig_coord_indices = []
        is_skin_coord = False

        if isinstance(geom, x3d.Cylinder):
            h2, r, sides = geom.height / 2.0, geom.radius, 16
            for i in range(sides + 1):
                u = i / sides
                angle = 2 * math.pi * u
                x, z = r * math.cos(angle), r * math.sin(angle)
                verts.extend([[x, -h2, z], [x, h2, z]])
                uvs.extend([[u, 0.0], [u, 1.0]])
            for i in range(sides):
                p1, p2 = i * 2, (i + 1) * 2
                inds.extend([p1, p2, p2 + 1, p1, p2 + 1, p1 + 1])

        elif isinstance(geom, x3d.Sphere):
            r, lats, longs = geom.radius, 12, 16
            for i in range(lats + 1):
                v = i / lats
                lat_angle = math.pi * (-0.5 + v)
                xy, y_val = math.cos(lat_angle), math.sin(lat_angle)
                for j in range(longs + 1):
                    u = j / longs
                    long_angle = 2 * math.pi * u
                    x_val, z_val = math.cos(long_angle), math.sin(long_angle)
                    verts.append([xy * x_val * r, y_val * r, xy * z_val * r])
                    uvs.append([u, v])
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
            uvs.append([0.5, 1.0])
            for i in range(sides + 1):
                u = i / sides
                angle = 2 * math.pi * u
                x, z = r * math.cos(angle), r * math.sin(angle)
                verts.append([x, -h2, z])
                uvs.append([u, 0.0])
            for i in range(1, sides + 1):
                inds.extend([0, i + 1, i])

        elif isinstance(geom, x3d.Box):
            hx, hy, hz = [s / 2.0 for s in geom.size]
            face_defs = [
                # (p0, p1, p2, p3) CCW from outside
                ([-hx, -hy,  hz], [ hx, -hy,  hz], [ hx,  hy,  hz], [-hx,  hy,  hz]),  # front
                ([ hx, -hy, -hz], [-hx, -hy, -hz], [-hx,  hy, -hz], [ hx,  hy, -hz]),  # back
                ([-hx,  hy,  hz], [ hx,  hy,  hz], [ hx,  hy, -hz], [-hx,  hy, -hz]),  # top
                ([-hx, -hy, -hz], [ hx, -hy, -hz], [ hx, -hy,  hz], [-hx, -hy,  hz]),  # bottom
                ([ hx, -hy,  hz], [ hx, -hy, -hz], [ hx,  hy, -hz], [ hx,  hy,  hz]),  # right
                ([-hx, -hy, -hz], [-hx, -hy,  hz], [-hx,  hy,  hz], [-hx,  hy, -hz]),  # left
            ]
            face_uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
            for p0, p1, p2, p3 in face_defs:
                base = len(verts)
                verts.extend([p0, p1, p2, p3])
                uvs.extend(face_uvs)
                inds.extend([base, base + 1, base + 2, base, base + 2, base + 3])

        elif isinstance(geom, x3d.IndexedFaceSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            if len(pts) > 0:
                is_skin_coord = (
                    self.hanim_humanoid is not None
                    and self.hanim_humanoid.skin_coord_node is not None
                    and coord_node is self.hanim_humanoid.skin_coord_node
                )
                tex_coord_node = self._resolve_node(getattr(geom, 'texCoord', None))
                uv_pts = None
                if isinstance(tex_coord_node, x3d.TextureCoordinate):
                    raw_uvs = getattr(tex_coord_node, 'point', None)
                    if raw_uvs:
                        uv_pts = np.array(raw_uvs, dtype=np.float32).reshape(-1, 2)

                coord_polys = parse_x3d_polygons(getattr(geom, 'coordIndex', []))
                raw_tex_idx = getattr(geom, 'texCoordIndex', None)
                tex_polys = parse_x3d_polygons(raw_tex_idx) if raw_tex_idx else None

                if uv_pts is None or len(uv_pts) == 0:
                    uv_pts = self._default_planar_uvs(pts)
                    tex_polys = None

                if tex_polys is not None and len(tex_polys) == len(coord_polys):
                    vert_map = {}
                    for poly_i, c_poly in enumerate(coord_polys):
                        t_poly = tex_polys[poly_i]
                        if len(t_poly) != len(c_poly):
                            t_poly = c_poly
                        tri_corners = []
                        for k in range(1, len(c_poly) - 1):
                            tri_corners.extend([
                                (c_poly[0], t_poly[0]),
                                (c_poly[k], t_poly[k]),
                                (c_poly[k + 1], t_poly[k + 1]),
                            ])
                        for p_idx, uv_idx in tri_corners:
                            key = (int(p_idx), int(uv_idx))
                            if key not in vert_map:
                                vert_map[key] = len(verts)
                                verts.append(pts[p_idx].tolist())
                                uv = uv_pts[uv_idx] if 0 <= uv_idx < len(uv_pts) else (0.0, 0.0)
                                uvs.append([float(uv[0]), float(uv[1])])
                                orig_coord_indices.append(int(p_idx))
                            inds.append(vert_map[key])
                else:
                    verts = pts.tolist()
                    orig_coord_indices = list(range(len(pts)))
                    if len(uv_pts) >= len(pts):
                        uvs = uv_pts[:len(pts)].tolist()
                    else:
                        uvs = [[0.0, 0.0]] * len(pts)
                    inds = parse_x3d_coord_index(getattr(geom, 'coordIndex', []))

        elif isinstance(geom, x3d.IndexedTriangleSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            raw_idx = getattr(geom, 'index', None) or []
            if len(pts) > 0 and len(raw_idx) >= 3:
                is_skin_coord = (
                    self.hanim_humanoid is not None
                    and self.hanim_humanoid.skin_coord_node is not None
                    and coord_node is self.hanim_humanoid.skin_coord_node
                )
                verts = pts.tolist()
                orig_coord_indices = list(range(len(pts)))
                tex_coord_node = self._resolve_node(getattr(geom, 'texCoord', None))
                if isinstance(tex_coord_node, x3d.TextureCoordinate) and getattr(tex_coord_node, 'point', None):
                    uv_pts = np.array(tex_coord_node.point, dtype=np.float32).reshape(-1, 2)
                    uvs = uv_pts[:len(pts)].tolist() if len(uv_pts) >= len(pts) else self._default_planar_uvs(pts).tolist()
                else:
                    uvs = self._default_planar_uvs(pts).tolist()
                n_tris = (len(raw_idx) // 3) * 3
                inds = [int(i) for i in raw_idx[:n_tris]]

        elif isinstance(geom, x3d.TriangleSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            n_verts = (len(pts) // 3) * 3
            if n_verts >= 3:
                is_skin_coord = (
                    self.hanim_humanoid is not None
                    and self.hanim_humanoid.skin_coord_node is not None
                    and coord_node is self.hanim_humanoid.skin_coord_node
                )
                verts = pts[:n_verts].tolist()
                orig_coord_indices = list(range(n_verts))
                tex_coord_node = self._resolve_node(getattr(geom, 'texCoord', None))
                if isinstance(tex_coord_node, x3d.TextureCoordinate) and getattr(tex_coord_node, 'point', None):
                    uv_pts = np.array(tex_coord_node.point, dtype=np.float32).reshape(-1, 2)
                    uvs = uv_pts[:n_verts].tolist() if len(uv_pts) >= n_verts else self._default_planar_uvs(pts[:n_verts]).tolist()
                else:
                    uvs = self._default_planar_uvs(pts[:n_verts]).tolist()
                inds = list(range(n_verts))

        elif isinstance(geom, x3d.LineSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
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
                        uvs.extend([[s / sides, 0.0], [s / sides, 1.0]])
                    for s in range(sides):
                        a = base + s * 2
                        b = base + ((s + 1) % sides) * 2
                        inds.extend([a, b, b + 1, a, b + 1, a + 1])
                idx += count

        return verts, uvs, inds, orig_coord_indices, is_skin_coord

    def _create_anari_batch(self, batch_data):
        base_vertices = np.ascontiguousarray(np.array(batch_data['vertices'], dtype=np.float32).reshape(-1, 3))
        uvs = np.ascontiguousarray(np.array(batch_data['uvs'], dtype=np.float32).reshape(-1, 2))
        indices = np.ascontiguousarray(np.array(batch_data['indices'], dtype=np.uint32).reshape(-1, 3))

        if len(base_vertices) == 0 or len(indices) == 0:
            return None

        geom = self.device.newGeometry("triangle")
        vertex_array = self.device.newArray1D(base_vertices, anari.FLOAT32_VEC3)
        uv_array = self.device.newArray1D(uvs, anari.FLOAT32_VEC2)
        index_array = self.device.newArray1D(indices, anari.UINT32_VEC3)
        geom.setParameter("vertex.position", anari.ARRAY1D, vertex_array)
        geom.setParameter("vertex.attribute0", anari.ARRAY1D, uv_array)
        geom.setParameter("primitive.index", anari.ARRAY1D, index_array)
        geom.commitParameters()

        mat = self.device.newMaterial("matte")
        sampler = None
        image_array = None
        tex_info = batch_data['tex_info']

        if tex_info is not None:
            try:
                image_array = self.device.newArray2D(tex_info['rgba'], anari.FLOAT32_VEC4)
                sampler = self.device.newSampler("image2D")
                sampler.setParameter("image", anari.ARRAY2D, image_array)
                sampler.setParameter("inAttribute", anari.STRING, "attribute0")
                sampler.setParameter("wrapMode1", anari.STRING, "repeat" if tex_info['repeat_s'] else "clampToEdge")
                sampler.setParameter("wrapMode2", anari.STRING, "repeat" if tex_info['repeat_t'] else "clampToEdge")
                sampler.setParameter("filter", anari.STRING, "linear")
                sampler.commitParameters()
                mat.setParameter("color", anari.SAMPLER, sampler)
            except Exception as exc:
                print(f"ANARI sampler setup failed ({exc}); using diffuseColor fallback.")
                sampler = None
                image_array = None
                mat.setParameter('color', anari.FLOAT32_VEC3, batch_data['diffuse_color'])
        else:
            mat.setParameter('color', anari.FLOAT32_VEC3, batch_data['diffuse_color'])

        mat.commitParameters()

        surface = self.device.newSurface()
        surface.setParameter('geometry', anari.GEOMETRY, geom)
        surface.setParameter('material', anari.MATERIAL, mat)
        surface.commitParameters()
        self.surfaces.append(surface)

        return {
            'mode': batch_data['mode'],
            'base_vertices': base_vertices,
            'uvs': uvs,
            'indices': indices,
            'joint_slices': batch_data.get('joint_slices', []),
            'joint_influences': batch_data.get('joint_influences', {}),
            'unweighted_indices': batch_data.get('unweighted_indices', np.empty(0, dtype=np.int32)),
            'anari_geometry': geom,
            'anari_vertex_array': vertex_array,
            'anari_uv_array': uv_array,
            'anari_index_array': index_array,
            'anari_material': mat,
            'anari_sampler': sampler,
            'anari_image_array': image_array,
            'anari_surface': surface,
        }

    def _setup_static_scene(self, scene_node):
        batches = {}

        def collect_static(node, parent_transform):
            node = self._resolve_node(node)
            if node is None:
                return
            node_def = getattr(node, 'DEF', None)
            if node_def in ('HAnimV2Landmarks', 'AnimationSelectMenu', 'HudXform'):
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                geom = self._resolve_node(getattr(node, 'geometry', None))
                if geom is None:
                    return
                verts, uvs, inds, _, _ = self._tessellate_geometry(geom)
                if not verts or not inds:
                    return
                app_key, diffuse_color, tex_info, tex_transform = self._extract_shape_appearance(node, geom)
                b_key = ('static', app_key)
                if b_key not in batches:
                    batches[b_key] = {
                        'mode': 'static',
                        'vertices': [],
                        'uvs': [],
                        'indices': [],
                        'diffuse_color': diffuse_color,
                        'tex_info': tex_info,
                    }
                batch = batches[b_key]
                offset = len(batch['vertices'])
                verts_h = np.hstack((np.array(verts, dtype=np.float32), np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (local_transform @ verts_h.T).T[:, :3]
                uv_arr = self._apply_texture_transform(np.array(uvs, dtype=np.float32), tex_transform)
                batch['vertices'].extend(transformed_verts.tolist())
                batch['uvs'].extend(uv_arr.tolist())
                batch['indices'].extend((np.array(inds) + offset).tolist())
                return

            for child in getattr(node, 'children', []) or []:
                collect_static(child, local_transform)

        collect_static(scene_node, np.identity(4, dtype=np.float32))
        for b_data in batches.values():
            created = self._create_anari_batch(b_data)
            if created is not None:
                self.render_batches.append(created)

    def _setup_hanim_rigid(self, humanoid_node):
        self.hanim_humanoid.root_joint = next(
            (n for n in humanoid_node.skeleton if isinstance(n, x3d.HAnimJoint)),
            None
        )
        if self.hanim_humanoid.root_joint is None:
            return

        self.hanim_humanoid.skin_coord_node = self._resolve_node(getattr(humanoid_node, 'skinCoord', None))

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
                'bind_pose_matrix': np.identity(4, dtype=np.float32),
                'inv_bind_pose_matrix': np.identity(4, dtype=np.float32),
                'skin_coord_index': getattr(joint_node, 'skinCoordIndex', []) or [],
                'skin_coord_weight': getattr(joint_node, 'skinCoordWeight', []) or [],
            }
            for child in joint_node.children:
                if isinstance(child, x3d.HAnimJoint):
                    build_skeleton_map(child, parent_node=joint_node)

        build_skeleton_map(self.hanim_humanoid.root_joint)

        rigid_batches = {}

        def collect_rigid_from_node(node, parent_transform, joint_name):
            node = self._resolve_node(node)
            if node is None or isinstance(node, x3d.HAnimJoint):
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                geom = self._resolve_node(getattr(node, 'geometry', None))
                if geom is None:
                    return
                verts, uvs, inds, _, _ = self._tessellate_geometry(geom)
                if not verts or not inds:
                    return
                app_key, diffuse_color, tex_info, tex_transform = self._extract_shape_appearance(node, geom)
                b_key = ('rigid', app_key)
                if b_key not in rigid_batches:
                    rigid_batches[b_key] = {
                        'mode': 'rigid',
                        'vertices': [],
                        'uvs': [],
                        'indices': [],
                        'joint_slices': [],
                        'diffuse_color': diffuse_color,
                        'tex_info': tex_info,
                    }
                batch = rigid_batches[b_key]
                start = len(batch['vertices'])
                verts_h = np.hstack((np.array(verts, dtype=np.float32), np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (local_transform @ verts_h.T).T[:, :3]
                uv_arr = self._apply_texture_transform(np.array(uvs, dtype=np.float32), tex_transform)
                batch['vertices'].extend(transformed_verts.tolist())
                batch['uvs'].extend(uv_arr.tolist())
                batch['indices'].extend((np.array(inds) + start).tolist())
                end = len(batch['vertices'])
                if batch['joint_slices'] and batch['joint_slices'][-1][0] == joint_name and batch['joint_slices'][-1][2] == start:
                    prev_j, prev_s, _ = batch['joint_slices'][-1]
                    batch['joint_slices'][-1] = (prev_j, prev_s, end)
                else:
                    batch['joint_slices'].append((joint_name, start, end))
                return

            for child in getattr(node, 'children', []) or []:
                collect_rigid_from_node(child, local_transform, joint_name)

        for joint_name, joint_info in self.hanim_humanoid.joints.items():
            joint_node = joint_info['node']
            for child in joint_node.children:
                if isinstance(child, x3d.HAnimSegment):
                    collect_rigid_from_node(child, np.identity(4, dtype=np.float32), joint_name)

        # Collect skin weights per original skinCoord vertex index
        skin_weights_by_coord = {}
        for j_name, j_info in self.hanim_humanoid.joints.items():
            for c_idx, weight in zip(j_info['skin_coord_index'], j_info['skin_coord_weight']):
                if weight > 0:
                    skin_weights_by_coord.setdefault(int(c_idx), []).append((j_name, float(weight)))
        for c_idx, pairs in skin_weights_by_coord.items():
            total_w = sum(w for _, w in pairs)
            if total_w > 1e-6:
                skin_weights_by_coord[c_idx] = [(jn, w / total_w) for jn, w in pairs]

        # Collect HAnimHumanoid.skin meshes if present
        skin_batches = {}

        def collect_skin_from_node(node, parent_transform):
            node = self._resolve_node(node)
            if node is None:
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                geom = self._resolve_node(getattr(node, 'geometry', None))
                if geom is None:
                    return
                verts, uvs, inds, orig_coord_indices, is_skin_coord = self._tessellate_geometry(geom)
                if not verts or not inds:
                    return
                app_key, diffuse_color, tex_info, tex_transform = self._extract_shape_appearance(node, geom)
                b_key = ('skin', app_key)
                if b_key not in skin_batches:
                    skin_batches[b_key] = {
                        'mode': 'skin',
                        'vertices': [],
                        'uvs': [],
                        'indices': [],
                        'orig_indices': [],
                        'diffuse_color': diffuse_color,
                        'tex_info': tex_info,
                    }
                batch = skin_batches[b_key]
                start = len(batch['vertices'])
                verts_h = np.hstack((np.array(verts, dtype=np.float32), np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (local_transform @ verts_h.T).T[:, :3]
                uv_arr = self._apply_texture_transform(np.array(uvs, dtype=np.float32), tex_transform)
                batch['vertices'].extend(transformed_verts.tolist())
                batch['uvs'].extend(uv_arr.tolist())
                batch['indices'].extend((np.array(inds) + start).tolist())
                if (is_skin_coord or self.hanim_humanoid.skin_coord_node is None) and orig_coord_indices:
                    batch['orig_indices'].extend(orig_coord_indices)
                else:
                    batch['orig_indices'].extend([-1] * len(verts))
                return

            for child in getattr(node, 'children', []) or []:
                collect_skin_from_node(child, local_transform)

        for skin_node in getattr(humanoid_node, 'skin', []) or []:
            collect_skin_from_node(skin_node, np.identity(4, dtype=np.float32))

        for batch in skin_batches.values():
            joint_influences_lists = {}
            unweighted = []
            for v_idx, orig_idx in enumerate(batch['orig_indices']):
                pairs = skin_weights_by_coord.get(orig_idx) if orig_idx >= 0 else None
                if not pairs:
                    unweighted.append(v_idx)
                else:
                    for j_name, w in pairs:
                        entry = joint_influences_lists.setdefault(j_name, ([], []))
                        entry[0].append(v_idx)
                        entry[1].append(w)
            batch['joint_influences'] = {
                jn: (np.array(v_list, dtype=np.int32), np.array(w_list, dtype=np.float32))
                for jn, (v_list, w_list) in joint_influences_lists.items()
            }
            batch['unweighted_indices'] = np.array(unweighted, dtype=np.int32)

        def calculate_bind_poses(joint_name, parent_bind_matrix):
            joint_info = self.hanim_humanoid.joints[joint_name]
            parent_name = joint_info['parent']
            parent_center = np.array([0, 0, 0], dtype=np.float32)
            if parent_name:
                parent_center = np.array(getattr(self.hanim_humanoid.joints[parent_name]['node'], 'center', (0, 0, 0)) or (0, 0, 0), dtype=np.float32)
            joint_center = np.array(getattr(joint_info['node'], 'center', (0, 0, 0)) or (0, 0, 0), dtype=np.float32)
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

        for b_data in list(rigid_batches.values()) + list(skin_batches.values()):
            created = self._create_anari_batch(b_data)
            if created is not None:
                self.render_batches.append(created)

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
        if not self.hanim_humanoid or not self.render_batches:
            return
        self._animate_scene_rigid(t)

    def _animate_scene_rigid(self, t):
        if self.hanim_humanoid.root_joint is None:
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

        joint_skin_matrices = {}

        def update_transforms(joint_name, parent_world_matrix):
            joint_info = self.hanim_humanoid.joints[joint_name]
            parent_name = joint_info['parent']
            parent_center = np.array([0, 0, 0], dtype=np.float32)
            if parent_name:
                parent_center = np.array(getattr(self.hanim_humanoid.joints[parent_name]['node'], 'center', (0, 0, 0)) or (0, 0, 0), dtype=np.float32)

            joint_center = np.array(getattr(joint_info['node'], 'center', (0, 0, 0)) or (0, 0, 0), dtype=np.float32)
            local_translation_mat = np.identity(4, dtype=np.float32)
            local_translation_mat[:3, 3] = (joint_center - parent_center) + joint_info['current_translation']
            rotation_mat = get_matrix_from_quat(joint_info['current_rotation'])
            local_matrix = local_translation_mat @ rotation_mat
            world_matrix = parent_world_matrix @ local_matrix

            joint_skin_matrices[joint_name] = world_matrix @ joint_info['inv_bind_pose_matrix']

            for child_name in joint_info['children']:
                update_transforms(child_name, world_matrix)

        y_rot_180_quat = quat_from_axis_angle([0, 1, 0], math.pi)
        root_transform = get_matrix_from_quat(y_rot_180_quat)
        update_transforms(self.hanim_humanoid.root_joint.DEF, root_transform)

        for batch in self.render_batches:
            if batch['mode'] == 'rigid':
                deformed_vertices = np.copy(batch['base_vertices'])
                for joint_name, start, end in batch['joint_slices']:
                    if end > start and joint_name in joint_skin_matrices:
                        m = joint_skin_matrices[joint_name]
                        verts_h = np.hstack((batch['base_vertices'][start:end], np.ones((end - start, 1), dtype=np.float32)))
                        deformed_vertices[start:end] = (m @ verts_h.T).T[:, :3]
            elif batch['mode'] == 'skin':
                deformed_vertices = np.zeros_like(batch['base_vertices'])
                u_idx = batch['unweighted_indices']
                if len(u_idx) > 0:
                    verts_h = np.hstack((batch['base_vertices'][u_idx], np.ones((len(u_idx), 1), dtype=np.float32)))
                    deformed_vertices[u_idx] = (root_transform @ verts_h.T).T[:, :3]
                for joint_name, (v_idx, weights) in batch['joint_influences'].items():
                    if joint_name in joint_skin_matrices:
                        m = joint_skin_matrices[joint_name]
                        verts_h = np.hstack((batch['base_vertices'][v_idx], np.ones((len(v_idx), 1), dtype=np.float32)))
                        transformed = (m @ verts_h.T).T[:, :3]
                        deformed_vertices[v_idx] += transformed * weights[:, None]
            else:
                continue

            deformed_vertices = np.ascontiguousarray(deformed_vertices, dtype=np.float32)
            batch['anari_vertex_array'] = self.device.newArray1D(
                deformed_vertices, anari.FLOAT32_VEC3
            )
            batch['anari_geometry'].setParameter(
                "vertex.position", anari.ARRAY1D, batch['anari_vertex_array']
            )
            batch['anari_geometry'].commitParameters()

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
        self.render_batches = []
        self.texture_cache = {}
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
    scene_dir = os.getcwd()
    try:
        #import walking_man_gemini3 as scene_mod
        #import JinScaledV2L1LOA4Markers11eJoe2Demo5SkinNoSkin3 as scene_mod
        import JinLOA4Animated as scene_mod
        #import JinHumanoidMinus2 as scene_mod
        scene_to_render = scene_mod.X3D0
        scene_dir = os.path.dirname(os.path.abspath(scene_mod.__file__))
        print(f"Rendering scene from '{scene_mod.__name__}.py'...")
    except ImportError as e:
        print(f"Could not import scene file ({e}). Ensure it is in the same directory.")
        scene_to_render = x3d.X3D(Scene=x3d.Scene(children=[x3d.Viewpoint()]))
    renderer = InteractiveAnariRenderer(scene_to_render, width=1024, height=768, scene_dir=scene_dir)
    renderer.run()

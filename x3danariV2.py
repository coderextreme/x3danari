# merged_x3d_renderer.py
# Combines:
#   - Model selection, UV/tangent PBR texture mapping, 3-point lighting, and skinning
#     from skinned_x3d_renderer_0_17_0_2.py
#   - Segmented HAnim rendering, Animation Menu (TouchSensor/TimeSensor/Interpolator ROUTEs),
#     rich geometry tessellation, URL/TextureTransform support, and cleanup
#     from interactive_x3d_renderer_0_17_0_4.py
#   - Full multi-HAnimHumanoid support (e.g., JinScaledV2L1LOA4Markers11eJoe2Demo5SkinNoSkin3.py)
#   - Loop-back model selection menu with Quit / window-close exit
#
# Node coverage added in this revision (see addIfNotPresent.txt):
#   Rendered      : Appearance, Material (transparency / emissive), Box, Sphere, Cylinder, Extrusion,
#                   Coordinate (IndexedFaceSet / TriangleSet ...), LineSet (+ LineProperties width scale),
#                   Text (+ FontStyle), Shape, Group, Transform, Switch, Layer, LayerSet,
#                   HAnimHumanoid / HAnimJoint / HAnimSegment (+ HAnimSite)
#   Scene settings: Background (sky / ground gradient), NavigationInfo (type NONE, speed), Viewpoint
#   Recognised, not executed (no visual output): TouchSensor (drives the animation menu), CylinderSensor,
#                   PlaneSensor, StringSensor, Script, field, component, head, meta, Comment
#
# Dependencies:
#   pip install "anari==0.17.0.post1" helide-gpu helide x3d numpy pillow matplotlib

import base64
import gc
import importlib
import importlib.util
import io
import math
import os
import sys
import time
import urllib.parse
import urllib.request

import anari
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import tkinter as tk
from tkinter import filedialog, messagebox
import x3d

# x3d.py stores every field with a leading underscore; only these point back up the tree
_X3D_BACK_REFERENCES = ('_parentNode', '_humanoidNode')


def _x3d_types(*names):
    """Resolves x3d class names to classes, skipping any the installed x3d.py does not define."""
    found = []
    for name in names:
        cls = getattr(x3d, name, None)
        if isinstance(cls, type):
            found.append(cls)
    return tuple(found)


# Node types this renderer renders, interprets, or deliberately ignores (non-visual).
# Anything else is reported once per type instead of once per node.
_KNOWN_NODE_TYPES = _x3d_types(
    'X3D', 'head', 'component', 'meta', 'Comment', 'Scene', 'Script', 'field',
    'Appearance', 'Material', 'PhysicalMaterial', 'ImageTexture', 'TextureTransform',
    'TextureCoordinate', 'MultiTextureCoordinate', 'LineProperties', 'FontStyle',
    'Background', 'NavigationInfo', 'Viewpoint',
    'Group', 'Transform', 'Switch', 'Layer', 'LayerSet', 'Shape',
    'Box', 'Sphere', 'Cone', 'Cylinder', 'Extrusion', 'IndexedFaceSet', 'IndexedTriangleSet',
    'TriangleSet', 'LineSet', 'Text', 'Coordinate', 'Color',
    'TouchSensor', 'CylinderSensor', 'PlaneSensor', 'StringSensor', 'TimeSensor',
    'OrientationInterpolator', 'PositionInterpolator', 'ROUTE',
    'HAnimHumanoid', 'HAnimJoint', 'HAnimSegment', 'HAnimSite',
)


def _as_array(value, cols):
    """Flat or nested X3D multi-field -> float32 array of shape (N, cols). None -> (0, cols)."""
    if value is None:
        return np.empty((0, cols), dtype=np.float32)
    arr = np.asarray(value, dtype=np.float32).ravel()
    n = (len(arr) // cols) * cols
    return arr[:n].reshape(-1, cols)


# --- Text rendering helpers (FontStyle -> PIL font) ---
_BUNDLED_FONT_DIR = os.path.join(matplotlib.get_data_path(), 'fonts', 'ttf')
# index: 0 PLAIN, 1 BOLD, 2 ITALIC, 3 BOLDITALIC
_SYSTEM_FONTS = {
    'SANS': ('arial.ttf', 'arialbd.ttf', 'ariali.ttf', 'arialbi.ttf'),
    'SERIF': ('times.ttf', 'timesbd.ttf', 'timesi.ttf', 'timesbi.ttf'),
    'TYPEWRITER': ('cour.ttf', 'courbd.ttf', 'couri.ttf', 'courbi.ttf'),
}
_BUNDLED_FONTS = {
    'SANS': ('DejaVuSans.ttf', 'DejaVuSans-Bold.ttf', 'DejaVuSans-Oblique.ttf', 'DejaVuSans-BoldOblique.ttf'),
    'SERIF': ('DejaVuSerif.ttf', 'DejaVuSerif-Bold.ttf', 'DejaVuSerif-Italic.ttf', 'DejaVuSerif-BoldItalic.ttf'),
    'TYPEWRITER': (
        'DejaVuSansMono.ttf', 'DejaVuSansMono-Bold.ttf',
        'DejaVuSansMono-Oblique.ttf', 'DejaVuSansMono-BoldOblique.ttf',
    ),
}
_FONT_CACHE = {}


def _load_font(family, style, px):
    fam = str(family).strip('"\' ').upper()
    if fam not in _BUNDLED_FONTS:
        if any(k in fam for k in ('MONO', 'COURIER', 'TYPEWRITER')):
            fam = 'TYPEWRITER'
        elif any(k in fam for k in ('SANS', 'ARIAL', 'HELVETICA', 'VERDANA', 'TAHOMA')):
            fam = 'SANS'
        else:
            fam = 'SERIF'
    idx = {'PLAIN': 0, 'BOLD': 1, 'ITALIC': 2, 'BOLDITALIC': 3}.get(
        str(style).strip('"\' ').upper(), 0
    )
    key = (fam, idx, px)
    if key in _FONT_CACHE:
        return _FONT_CACHE[key]
    font = None
    for name in (_SYSTEM_FONTS[fam][idx], os.path.join(_BUNDLED_FONT_DIR, _BUNDLED_FONTS[fam][idx])):
        try:
            font = ImageFont.truetype(name, px)
            break
        except Exception:
            font = None
    if font is None:
        try:
            font = ImageFont.load_default(size=px)
        except TypeError:
            font = ImageFont.load_default()
    _FONT_CACHE[key] = font
    return font


def _font_text_width(font, text):
    if not text:
        return 0.0
    try:
        return float(font.getlength(text))
    except Exception:
        try:
            return float(font.getbbox(text)[2])
        except Exception:
            return float(font.getsize(text)[0])


def _font_ascent_descent(font, px):
    try:
        ascent, descent = font.getmetrics()
        return float(ascent), float(descent)
    except Exception:
        return px * 0.8, px * 0.2


# --- Polygon triangulation (Extrusion caps) ---
def _triangulate_polygon_2d(pts):
    """Ear-clipping triangulation of a simple 2D polygon. Returns a list of (i0, i1, i2) index triples."""
    pts = np.asarray(pts, dtype=np.float64)
    n = len(pts)
    if n < 3:
        return []
    idx = list(range(n))
    area = 0.5 * sum(
        pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n)
    )
    if area < 0:
        idx.reverse()

    def inside(p, a, b, c):
        d1 = (p[0] - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (p[1] - b[1])
        d2 = (p[0] - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (p[1] - c[1])
        d3 = (p[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (p[1] - a[1])
        has_neg = d1 < -1e-12 or d2 < -1e-12 or d3 < -1e-12
        has_pos = d1 > 1e-12 or d2 > 1e-12 or d3 > 1e-12
        return not (has_neg and has_pos)

    tris = []
    guard = 0
    while len(idx) > 3 and guard < n * n:
        guard += 1
        clipped = False
        for pos in range(len(idx)):
            i0, i1, i2 = idx[pos - 1], idx[pos], idx[(pos + 1) % len(idx)]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) <= 1e-12:
                continue  # reflex or degenerate corner
            blocked = False
            for j in idx:
                if j in (i0, i1, i2):
                    continue
                p = pts[j]
                if (np.allclose(p, a) or np.allclose(p, b) or np.allclose(p, c)):
                    continue
                if inside(p, a, b, c):
                    blocked = True
                    break
            if blocked:
                continue
            tris.append((i0, i1, i2))
            idx.pop(pos)
            clipped = True
            break
        if not clipped:
            break
    if len(idx) == 3:
        tris.append((idx[0], idx[1], idx[2]))
    elif len(idx) > 3:  # degenerate / self-touching outline: fall back to a fan
        for k in range(1, len(idx) - 1):
            tris.append((idx[0], idx[k], idx[k + 1]))
    return tris


# --- ANARI Device Creation (SDK 0.17.0 Python bindings + helide_gpu / helide) ---
def _anari_status(device, source, source_type, severity, code, message):
    """Status callback: warnings by default, everything up to INFO when ANARI_VERBOSE is set."""
    limit = anari.SEVERITY_INFO if os.environ.get("ANARI_VERBOSE") else anari.SEVERITY_WARNING
    if severity <= limit and severity not in (anari.SEVERITY_ERROR, anari.SEVERITY_FATAL_ERROR):
        print(f"[ANARI {severity}] {message}")


def create_anari_device():
    """Creates an ANARI device from ANARI_DEVICE (default: helide_gpu, fallback: helide).
    Returns (device, library_ref_or_None)."""
    env_name = os.environ.get("ANARI_DEVICE")
    candidates = [env_name.lower()] if env_name else ["helide_gpu", "helide"]

    last_err = None
    for name in candidates:
        try:
            module = importlib.import_module(name)
        except ImportError as exc:
            last_err = exc
            continue

        if hasattr(module, "set_status_callback"):
            module.set_status_callback(_anari_status)

        if hasattr(module, "newDevice"):
            device = module.newDevice("default")
            if device and getattr(device, "handle", True) != getattr(anari.ffi, "NULL", None):
                device.commitParameters()
                print(f"Using ANARI device: {name}")
                return device, None

        # Fallback for helide wheels that expose the shared library via anari.loadLibrary
        mod_dir = os.path.dirname(os.path.abspath(module.__file__))
        library = anari.loadLibrary(f"{name},{mod_dir}{os.sep}", anari.error_status_handle)
        if library is None:
            library = anari.loadLibrary(name, anari.error_status_handle)
        if library is not None:
            device = library.newDevice("default")
            if device and device.handle != anari.ffi.NULL:
                device.commitParameters()
                print(f"Using ANARI device via loadLibrary: {name}")
                return device, library

    raise RuntimeError(
        f"Could not initialize an ANARI device (tried {candidates}). "
        f"Install 'helide-gpu' or 'helide'. Last error: {last_err}"
    )


# --- Color, Math & Geometry Helpers ---
def srgb_to_linear(srgb_array):
    """Converts a NumPy array from sRGB color space to linear color space."""
    linear = np.array(srgb_array, dtype=np.float32)
    return np.where(
        linear <= 0.04045,
        linear / 12.92,
        np.power((linear + 0.055) / 1.055, 2.4),
    )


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
            current_poly.append(int(idx))
    if len(current_poly) >= 3:
        polygons.append(current_poly)
    return polygons


def unroll_indexed_face_set(positions, texcoords, pos_indices_str, tex_indices_str):
    """Unrolls an IndexedFaceSet into per-triangle vertices for clean UV seams and tangents."""
    if not pos_indices_str or positions is None or len(positions) == 0:
        return None, None, None, None

    pos_polygons = parse_x3d_polygons(pos_indices_str)
    if not pos_polygons:
        return None, None, None, None

    use_tex_indices = tex_indices_str is not None and len(tex_indices_str) > 0
    tex_polygons = parse_x3d_polygons(tex_indices_str) if use_tex_indices else pos_polygons
    if len(pos_polygons) != len(tex_polygons):
        tex_polygons = pos_polygons

    final_positions, final_texcoords, original_indices_map = [], [], []
    n_pos = len(positions)
    n_uv = len(texcoords) if texcoords is not None else 0

    for pos_poly, tex_poly in zip(pos_polygons, tex_polygons):
        if len(tex_poly) != len(pos_poly):
            tex_poly = pos_poly
        for i in range(1, len(pos_poly) - 1):
            tri_pos = (pos_poly[0], pos_poly[i], pos_poly[i + 1])
            tri_tex = (tex_poly[0], tex_poly[i], tex_poly[i + 1])
            if any(v < 0 or v >= n_pos for v in tri_pos):
                continue
            for v_idx, t_idx in zip(tri_pos, tri_tex):
                final_positions.append(positions[v_idx])
                original_indices_map.append(v_idx)
                if texcoords is not None and n_uv > 0:
                    if 0 <= t_idx < n_uv:
                        final_texcoords.append(texcoords[t_idx])
                    else:
                        final_texcoords.append((0.0, 0.0))

    if not final_positions:
        return None, None, None, None

    final_indices = np.arange(len(final_positions), dtype=np.uint32).reshape(-1, 3)
    return (
        np.array(final_positions, dtype=np.float32),
        np.array(final_texcoords, dtype=np.float32) if final_texcoords else None,
        final_indices,
        np.array(original_indices_map, dtype=np.int32),
    )


def calculate_tangents_indexed(positions, texcoords, indices):
    """Calculates per-vertex tangent vectors for indexed or unrolled triangle meshes."""
    if texcoords is None or len(texcoords) == 0 or len(positions) == 0 or len(indices) == 0:
        return None

    tangents = np.zeros_like(positions, dtype=np.float32)
    for tri in indices:
        i0, i1, i2 = int(tri[0]), int(tri[1]), int(tri[2])
        p0, p1, p2 = positions[i0], positions[i1], positions[i2]
        uv0, uv1, uv2 = texcoords[i0], texcoords[i1], texcoords[i2]

        edge1 = p1 - p0
        edge2 = p2 - p0
        d_uv1 = uv1 - uv0
        d_uv2 = uv2 - uv0

        denom = d_uv1[0] * d_uv2[1] - d_uv2[0] * d_uv1[1]
        if abs(denom) > 1e-6:
            f = 1.0 / denom
            tangent = np.array(
                [
                    f * (d_uv2[1] * edge1[0] - d_uv1[1] * edge2[0]),
                    f * (d_uv2[1] * edge1[1] - d_uv1[1] * edge2[1]),
                    f * (d_uv2[1] * edge1[2] - d_uv1[1] * edge2[2]),
                ],
                dtype=np.float32,
            )
            norm = np.linalg.norm(tangent)
            if norm > 1e-6:
                tangent /= norm
                tangents[i0] += tangent
                tangents[i1] += tangent
                tangents[i2] += tangent

    norms = np.linalg.norm(tangents, axis=1, keepdims=True)
    valid = norms[:, 0] > 1e-6
    tangents[valid] /= norms[valid]
    return tangents


def quat_from_axis_angle(axis, angle):
    axis_arr = np.array(axis, dtype=np.float32)
    axis_norm = np.linalg.norm(axis_arr)
    if axis_norm < 1e-6:
        return np.array([0, 0, 0, 1], dtype=np.float32)  # [x, y, z, w]
    axis_arr = axis_arr / axis_norm
    half_angle = float(angle) / 2.0
    s = math.sin(half_angle)
    return np.array(
        [axis_arr[0] * s, axis_arr[1] * s, axis_arr[2] * s, math.cos(half_angle)],
        dtype=np.float32,
    )


def get_matrix_from_quat(q):
    x, y, z, w = q
    m = np.identity(4, dtype=np.float32)
    m[0, 0] = 1 - 2 * y * y - 2 * z * z
    m[0, 1] = 2 * x * y - 2 * w * z
    m[0, 2] = 2 * x * z + 2 * w * y
    m[1, 0] = 2 * x * y + 2 * w * z
    m[1, 1] = 1 - 2 * x * x - 2 * z * z
    m[1, 2] = 2 * y * z - 2 * w * x
    m[2, 0] = 2 * x * z - 2 * w * y
    m[2, 1] = 2 * y * z + 2 * w * x
    m[2, 2] = 1 - 2 * x * x - 2 * y * y
    return m


# --- Camera State Helper ---
class CameraState:
    def __init__(self, look_from, look_at):
        self.look_at = np.array(look_at, dtype=np.float32)
        vec = np.array(look_from, dtype=np.float32) - self.look_at
        norm = np.linalg.norm(vec)
        if norm > 1e-6:
            self.radius = float(norm)
            self.azimuth = float(np.arctan2(vec[2], vec[0]))
            self.elevation = float(np.arcsin(np.clip(vec[1] / self.radius, -1.0, 1.0)))
        else:
            self.radius = 4.0
            self.azimuth = float(np.pi / 2.0)
            self.elevation = 0.0
        self.is_dragging = False
        self.last_mouse_pos = (0, 0)


# --- Per-Humanoid H-Anim Data Helper ---
class HAnimData:
    def __init__(self, humanoid_node, world_transform):
        self.node = humanoid_node
        self.world_transform = world_transform.astype(np.float32)
        self.root_joint = None
        self.root_joint_key = None
        self.joints = {}
        self.skin_coord_node = None
        self.base_vertices = None          # Master skinCoord points (N, 3)
        self.master_joint_influences = {}  # {joint_key: (v_idx_arr, norm_weights_arr)}
        self.master_unweighted_indices = np.empty(0, dtype=np.int32)
        self.render_batches = []


# --- Main Renderer Class ---
class InteractiveAnariRenderer:
    def __init__(self, x3d_scene, width, height, scene_dir=None):
        self.width = width
        self.height = height
        self.x3d_scene = x3d_scene
        self.scene_dir = scene_dir or os.getcwd()
        self.start_time = time.time()

        self.device, self.library = create_anari_device()
        self._initialize_scene()
        self._setup_display()

    def _create_array2d(self, data, dtype, width, height):
        try:
            return self.device.newArray2D(data, dtype, int(width), int(height))
        except TypeError:
            return self.device.newArray2D(data, dtype)

    # --- Scene Initialization & Traversal ---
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
        self.sampler_cache = {}
        self.static_batches = []
        self.humanoids = []
        self.joint_def_to_humanoids = {}
        self.viewpoint_node = None
        self.scene_node = None
        self.background_node = None
        self.navigation_node = None
        self._warned_types = set()
        # ANARI KHR_FRAME_CHANNEL_OBJECT_ID: maps rendered surfaces to X3D labels.
        self.pick_id_to_label = {}
        self._next_pick_id = 1
        self._object_id_channel_enabled = False
        self.selected_pick_label = None

        self._visited_ids = set()
        self._traverse(self.x3d_scene)
        if not self.scene_node:
            self.scene_node = getattr(self.x3d_scene, 'Scene', self.x3d_scene)
        if not self.viewpoint_node:
            self.viewpoint_node = next(
                (n for n in self.def_map.values() if isinstance(n, x3d.Viewpoint)),
                None,
            )

        if self.viewpoint_node and getattr(self.viewpoint_node, 'position', None) is not None:
            vp_pos = self.viewpoint_node.position
            pos = (float(vp_pos[0]), float(vp_pos[1]), -float(vp_pos[2]))
            at = tuple(float(v) for v in getattr(self.viewpoint_node, 'centerOfRotation', (0.0, 1.0, 0.0)))
            if np.allclose(pos, at):
                at = (pos[0], pos[1], pos[2] + 1.0)
            self.initial_camera_pos = pos
            self.initial_camera_at = at
        else:
            self.initial_camera_pos = (0.0, 1.0, 3.5)
            self.initial_camera_at = (0.0, 1.0, 0.0)

        # NavigationInfo: type NONE disables mouse navigation; speed scales the zoom step
        nav = self.navigation_node
        nav_types = getattr(nav, 'type', None) if nav is not None else None
        if isinstance(nav_types, str):
            nav_types = [nav_types]
        nav_types = [str(t).strip('"\' ').upper() for t in (nav_types or [])]
        self.nav_enabled = not (nav_types and nav_types[0] == 'NONE')
        nav_speed = getattr(nav, 'speed', 1.0) if nav is not None else 1.0
        self.nav_speed = float(nav_speed) if nav_speed else 1.0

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
            from_field = getattr(route, 'fromField', '') or ''
            to_field = getattr(route, 'toField', '') or ''
            if from_field == 'touchTime':
                entry = self.touch_routes.setdefault(route.fromNode, {'start': [], 'stop': []})
                if to_field in ('set_startTime', 'startTime'):
                    entry['start'].append(route.toNode)
                elif to_field in ('set_stopTime', 'stopTime'):
                    entry['stop'].append(route.toNode)
            elif from_field == 'fraction_changed' and to_field in ('set_fraction', 'fraction'):
                self.timer_routes.setdefault(route.fromNode, []).append(route.toNode)
            elif 'value_changed' in from_field:
                self.interp_routes.setdefault(route.fromNode, []).append((to_field, route.toNode))

        for touch_def, actions in self.touch_routes.items():
            if actions['start'] or actions['stop']:
                label = self.touch_labels.get(touch_def, touch_def.replace('_Touch', ''))
                self.menu_items.append({'touch_def': touch_def, 'label': label})

        # Initialize TimeSensor states.
        # If there is no interactive menu, enabled timers run and loop automatically.
        has_menu = len(self.menu_items) > 0
        for timer_def, timer_node in self.time_sensors.items():
            enabled = getattr(timer_node, 'enabled', True)
            loop = getattr(timer_node, 'loop', False)
            auto_loop = not has_menu
            self.timer_states[timer_def] = {
                'node': timer_node,
                'active': bool(enabled and (loop or auto_loop)),
                'force_loop': auto_loop,
                'start_time': self.start_time,
            }

        # Discover ALL HAnimHumanoids in the scene along with their accumulated transforms
        humanoid_entries = self._find_humanoids_with_transforms(
            self.scene_node, np.identity(4, dtype=np.float32), set()
        )
        seen_humanoid_ids = {id(h_node) for h_node, _ in humanoid_entries}
        for node in self.def_map.values():
            if isinstance(node, x3d.HAnimHumanoid) and id(node) not in seen_humanoid_ids:
                seen_humanoid_ids.add(id(node))
                humanoid_entries.append((node, self._get_transform_matrix(node)))

        print(f"Discovered {len(humanoid_entries)} HAnimHumanoid(s) in scene.")

        consumed_shape_ids = set()
        for h_node, h_world_xform in humanoid_entries:
            h_data = HAnimData(h_node, h_world_xform)
            h_consumed = self._setup_hanim(h_data)
            consumed_shape_ids.update(h_consumed)
            self.humanoids.append(h_data)

        # Collect any non-humanoid static scene geometry (excluding menus/landmarks)
        self._setup_static_scene(self.scene_node, skip_shape_ids=consumed_shape_ids)

        if self.surfaces:
            self.surface_array = self.device.newArray1D(self.surfaces, anari.SURFACE)
            self.world.setParameter('surface', anari.ARRAY1D, self.surface_array)

        # --- Artistic Three-Point Lighting Setup (from skinned_x3d_renderer) ---
        key_light = self.device.newLight("directional")
        key_light.setParameter('direction', anari.FLOAT32_VEC3, (0.5, -0.8, -0.6))
        key_light.setParameter('color', anari.FLOAT32_VEC3, (1.0, 0.9, 0.7))
        key_light.setParameter('irradiance', anari.FLOAT32, 3.5)
        key_light.commitParameters()
        self.lights.append(key_light)

        fill_light = self.device.newLight("directional")
        fill_light.setParameter('direction', anari.FLOAT32_VEC3, (-0.3, -0.2, 0.4))
        fill_light.setParameter('color', anari.FLOAT32_VEC3, (0.7, 0.8, 1.0))
        fill_light.setParameter('irradiance', anari.FLOAT32, 1.0)
        fill_light.commitParameters()
        self.lights.append(fill_light)

        rim_light = self.device.newLight("directional")
        rim_light.setParameter('direction', anari.FLOAT32_VEC3, (-0.4, 0.5, 0.8))
        rim_light.setParameter('color', anari.FLOAT32_VEC3, (1.0, 1.0, 1.0))
        rim_light.setParameter('irradiance', anari.FLOAT32, 2.0)
        rim_light.commitParameters()
        self.lights.append(rim_light)

        if self.lights:
            self.light_array = self.device.newArray1D(self.lights, anari.LIGHT)
            self.world.setParameter('light', anari.ARRAY1D, self.light_array)
        self.world.commitParameters()

    def _find_humanoids_with_transforms(self, node, parent_transform, visited_ancestors):
        node = self._resolve_node(node)
        if node is None or not hasattr(node, '__dict__'):
            return []
        node_id = id(node)
        if node_id in visited_ancestors:
            return []

        next_ancestors = visited_ancestors | {node_id}
        local_xform = parent_transform @ self._get_transform_matrix(node)

        if hasattr(x3d, 'Switch') and isinstance(node, x3d.Switch):
            choice = getattr(node, 'whichChoice', -1)
            children = getattr(node, 'children', []) or []
            if 0 <= choice < len(children):
                return self._find_humanoids_with_transforms(children[choice], local_xform, next_ancestors)
            return []

        if isinstance(node, x3d.HAnimHumanoid):
            return [(node, local_xform)]

        results = []
        for child in self._child_nodes(node):
            results.extend(self._find_humanoids_with_transforms(child, local_xform, next_ancestors))
        return results

    def _traverse(self, node):
        if node is None or not hasattr(node, '__dict__'):
            return
        node_id = id(node)
        if node_id in self._visited_ids:
            return
        self._visited_ids.add(node_id)

        if isinstance(node, x3d.Scene):
            self.scene_node = node

        node_def = getattr(node, 'DEF', None)
        if node_def:
            self.def_map[node_def] = node

        if isinstance(node, x3d.TimeSensor) and node_def:
            self.time_sensors[node_def] = node
        elif isinstance(node, x3d.OrientationInterpolator) and node_def:
            self.interpolators[node_def] = node
        elif isinstance(node, x3d.PositionInterpolator) and node_def:
            self.pos_interpolators[node_def] = node
        elif isinstance(node, x3d.ROUTE):
            self.routes.append(node)
        elif isinstance(node, x3d.Viewpoint):
            if not self.viewpoint_node:
                self.viewpoint_node = node
        elif isinstance(node, x3d.Background):
            if self.background_node is None:
                self.background_node = node
        elif isinstance(node, x3d.NavigationInfo):
            if self.navigation_node is None:
                self.navigation_node = node
        else:
            self._note_node_type(node)


        # Extract menu labels when TouchSensor and Text Shape share a parent
        children = getattr(node, 'children', None)
        if children:
            touch_defs = [
                getattr(c, 'DEF', None)
                for c in children
                if isinstance(c, x3d.TouchSensor) and getattr(c, 'DEF', None)
            ]
            if touch_defs:
                label_text = None
                for c in children:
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

        for attr_name, attr_value in vars(node).items():
            if attr_name in _X3D_BACK_REFERENCES:
                continue
            if hasattr(attr_value, '__dict__'):
                self._traverse(attr_value)
            elif isinstance(attr_value, (list, tuple)):
                for item in attr_value:
                    if hasattr(item, '__dict__'):
                        self._traverse(item)

    def _note_node_type(self, node):
        """Reports node types that are neither rendered nor deliberately ignored, once per type."""
        if isinstance(node, _KNOWN_NODE_TYPES):
            return
        node_type = type(node)
        if node_type not in self._warned_types:
            self._warned_types.add(node_type)
            print(f"Note: {node_type.__name__} nodes are not rendered or interpreted by this viewer.")

    def _child_nodes(self, node):
        """Renderable children of a grouping node. LayerSet exposes its Layers; Layer/Group/Transform use children."""
        layer_set_cls = getattr(x3d, 'LayerSet', None)
        if isinstance(layer_set_cls, type) and isinstance(node, layer_set_cls):
            layers = list(getattr(node, 'layers', None) or [])
            order = [int(i) for i in (getattr(node, 'order', None) or [])]
            # Layer 0 is the scene root and is always drawn. A default/empty order draws every layer.
            if not order or order == [0]:
                return layers
            return [layers[i - 1] for i in order if 1 <= i <= len(layers)]
        return list(getattr(node, 'children', None) or [])

    def _resolve_node(self, node):
        if node is None:
            return None
        use_name = getattr(node, 'USE', None)
        if use_name and use_name in self.def_map:
            return self.def_map[use_name]
        return node

    def _get_transform_matrix(self, node):
        if not isinstance(node, (x3d.HAnimSite, x3d.Transform, x3d.HAnimHumanoid)):
            return np.identity(4, dtype=np.float32)
        trans = getattr(node, 'translation', (0, 0, 0)) or (0, 0, 0)
        center = getattr(node, 'center', (0, 0, 0)) or (0, 0, 0)
        rot = getattr(node, 'rotation', (0, 1, 0, 0)) or (0, 1, 0, 0)
        scale = getattr(node, 'scale', (1, 1, 1)) or (1, 1, 1)
        scale_orient = getattr(node, 'scaleOrientation', (0, 1, 0, 0)) or (0, 1, 0, 0)

        T = np.identity(4, dtype=np.float32)
        T[:3, 3] = trans

        C = np.identity(4, dtype=np.float32)
        C[:3, 3] = center
        C_inv = np.identity(4, dtype=np.float32)
        C_inv[:3, 3] = -np.array(center, dtype=np.float32)

        R = get_matrix_from_quat(quat_from_axis_angle(rot[:3], rot[3]))
        SR = get_matrix_from_quat(quat_from_axis_angle(scale_orient[:3], scale_orient[3]))
        SR_inv = SR.T
        S = np.diag([float(scale[0]), float(scale[1]), float(scale[2]), 1.0]).astype(np.float32)

        return T @ C @ R @ SR @ S @ SR_inv @ C_inv

    def _multiply_quaternions(self, q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
        x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
        y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
        z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
        result = np.array([x, y, z, w], dtype=np.float32)
        norm = np.linalg.norm(result)
        return result / norm if norm > 1e-6 else result

    # --- Textures & PBR Material Extraction ---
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
                        headers={'User-Agent': 'Mozilla/5.0 (InteractiveX3DRenderer)'},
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

                orig_mode = img.mode
                img_rgba = img.convert('RGBA')
                # X3D's t=0 is the image bottom; ANARI's row 0 is v=0
                img_rgba = img_rgba.transpose(Image.FLIP_TOP_BOTTOM)
                rgba_float = np.asarray(img_rgba, dtype=np.float32) / 255.0
                rgba_float = np.ascontiguousarray(rgba_float, dtype=np.float32)
                self.texture_cache[cache_key] = (rgba_float, orig_mode)
                print(f"Loaded ImageTexture: {url} ({img_rgba.width}x{img_rgba.height})")
                return self.texture_cache[cache_key]

            except Exception as exc:
                print(f"ImageTexture URL failed ({url}): {exc}")

        print(f"All ImageTexture URLs failed: {list(cache_key)}; falling back to Material color.")
        self.texture_cache[cache_key] = None
        return None

    def _build_sampler_spec(self, tex_node_ref, map_type="color", diffuse_color=(0.8, 0.8, 0.8)):
        tex_node = self._resolve_node(tex_node_ref)
        if not isinstance(tex_node, x3d.ImageTexture):
            return None
        urls = getattr(tex_node, 'url', None)
        loaded = self._load_image_from_url_list(urls)
        if loaded is None:
            return None

        rgba_float, orig_mode = loaded
        rgba_out = np.copy(rgba_float)

        if map_type == 'color':
            if orig_mode in ('L', 'LA'):
                rgba_out[..., 0] *= diffuse_color[0]
                rgba_out[..., 1] *= diffuse_color[1]
                rgba_out[..., 2] *= diffuse_color[2]
            rgba_out[..., :3] = srgb_to_linear(rgba_out[..., :3])

        rgba_out = np.ascontiguousarray(rgba_out, dtype=np.float32)
        url_key = tuple(str(u) for u in (urls if isinstance(urls, (list, tuple)) else [urls]))
        repeat_s = bool(getattr(tex_node, 'repeatS', True))
        repeat_t = bool(getattr(tex_node, 'repeatT', True))

        return {
            'key': (
                map_type,
                url_key,
                repeat_s,
                repeat_t,
                diffuse_color if (map_type == 'color' and orig_mode in ('L', 'LA')) else None,
            ),
            'map_type': map_type,
            'rgba': rgba_out,
            'repeat_s': repeat_s,
            'repeat_t': repeat_t,
        }

    def _get_or_create_anari_sampler(self, spec):
        if spec is None:
            return None
        key = spec['key']
        if key in self.sampler_cache:
            return self.sampler_cache[key]

        tex_h, tex_w = spec['rgba'].shape[:2]
        img_array = self._create_array2d(spec['rgba'], anari.FLOAT32_VEC4, tex_w, tex_h)

        sampler = self.device.newSampler("image2D")
        sampler.setParameter("image", anari.ARRAY2D, img_array)
        sampler.setParameter("inAttribute", anari.STRING, "attribute0")
        sampler.setParameter("filter", anari.STRING, "linear")
        sampler.setParameter("wrapMode1", anari.STRING, "repeat" if spec['repeat_s'] else "clampToEdge")
        sampler.setParameter("wrapMode2", anari.STRING, "repeat" if spec['repeat_t'] else "clampToEdge")

        if spec['map_type'] == 'normal':
            # helide_gpu uses the sampler output as-is for normals: decode [0,1] -> [-1,1]
            sampler.setParameter(
                "outTransform",
                anari.FLOAT32_MAT4,
                (2.0, 0.0, 0.0, 0.0,
                 0.0, 2.0, 0.0, 0.0,
                 0.0, 0.0, 2.0, 0.0,
                 0.0, 0.0, 0.0, 1.0),
            )
            sampler.setParameter("outOffset", anari.FLOAT32_VEC4, (-1.0, -1.0, -1.0, 0.0))

        sampler.commitParameters()
        self.sampler_cache[key] = (sampler, img_array)
        return self.sampler_cache[key]

    @staticmethod
    def _make_app_key(mat_props, sampler_specs):
        return (
            tuple(float(c) for c in mat_props['diffuse']),
            round(mat_props['metallic'], 4),
            round(mat_props['roughness'], 4),
            round(mat_props.get('opacity', 1.0), 4),
            mat_props.get('alpha_mode'),
            tuple((k, sampler_specs[k]['key']) for k in sorted(sampler_specs.keys())),
        )

    def _extract_shape_appearance(self, shape_node, geom_node):
        mat_props = {
            'diffuse': (0.8, 0.8, 0.8),
            'metallic': 0.1,
            'roughness': 0.8,
            'opacity': 1.0,
            'has_material': False,
            'emissive': None,
            'line_scale': 1.0,
        }
        sampler_specs = {}
        tex_transform = None

        app = self._resolve_node(getattr(shape_node, 'appearance', None))
        if isinstance(app, x3d.Appearance):
            mat = self._resolve_node(getattr(app, 'material', None))
            if mat is not None:
                mat_props['has_material'] = True
                dc = getattr(mat, 'diffuseColor', None)
                if dc is None:
                    dc = getattr(mat, 'baseColor', None)
                if dc is not None and len(dc) >= 3:
                    mat_props['diffuse'] = (float(dc[0]), float(dc[1]), float(dc[2]))

                ec = getattr(mat, 'emissiveColor', None)
                if ec is not None and len(ec) >= 3:
                    emissive = (float(ec[0]), float(ec[1]), float(ec[2]))
                    mat_props['emissive'] = emissive
                    # Unlit-style materials: black diffuse + emissive colour -> show the emissive colour
                    if max(emissive) > 0.0 and max(mat_props['diffuse']) <= 1e-6:
                        mat_props['diffuse'] = emissive

                transparency = getattr(mat, 'transparency', None)
                if transparency:
                    mat_props['opacity'] = float(np.clip(1.0 - float(transparency), 0.0, 1.0))

                if hasattr(x3d, 'PhysicalMaterial') and isinstance(mat, x3d.PhysicalMaterial):
                    m_val = getattr(mat, 'metallic', None)
                    if m_val is None:
                        m_val = getattr(mat, 'metallicFactor', 0.1)
                    r_val = getattr(mat, 'roughness', None)
                    if r_val is None:
                        r_val = getattr(mat, 'roughnessFactor', 0.8)
                    mat_props['metallic'] = float(np.clip(m_val, 0.0, 1.0))
                    mat_props['roughness'] = float(np.clip(r_val, 0.05, 1.0))
                else:
                    shininess = getattr(mat, 'shininess', 0.2)
                    if shininess is not None:
                        mat_props['roughness'] = float(np.clip(1.0 - float(shininess), 0.05, 1.0))

                tex_map = {
                    'color': getattr(mat, 'diffuseTexture', None) or getattr(mat, 'baseTexture', None),
                    'normal': getattr(mat, 'normalTexture', None),
                    'occlusion': getattr(mat, 'occlusionTexture', None),
                }
                for map_type, tex_node in tex_map.items():
                    if tex_node:
                        spec = self._build_sampler_spec(tex_node, map_type, mat_props['diffuse'])
                        if spec:
                            sampler_specs[map_type] = spec

            # Fallback to X3D3 Appearance.texture when PhysicalMaterial textures are absent
            if 'color' not in sampler_specs and getattr(app, 'texture', None):
                spec = self._build_sampler_spec(app.texture, 'color', mat_props['diffuse'])
                if spec:
                    sampler_specs['color'] = spec

            tt = self._resolve_node(getattr(app, 'textureTransform', None))
            if isinstance(tt, x3d.TextureTransform):
                tex_transform = tt

            # LineProperties: linewidthScaleFactor thickens LineSet tubes (0 = nominal width)
            line_props = self._resolve_node(getattr(app, 'lineProperties', None))
            if isinstance(line_props, x3d.LineProperties) and getattr(line_props, 'applied', True):
                factor = getattr(line_props, 'linewidthScaleFactor', 0.0)
                mat_props['line_scale'] = float(max(factor, 1.0)) if factor else 1.0

        # LineSet colour: per-geometry Color node, else Material emissiveColor, else diffuse
        if isinstance(geom_node, x3d.LineSet):
            color_node = self._resolve_node(getattr(geom_node, 'color', None))
            line_color = None
            if isinstance(color_node, x3d.Color):
                colors = _as_array(getattr(color_node, 'color', None), 3)
                if len(colors) > 0:
                    line_color = (float(colors[0][0]), float(colors[0][1]), float(colors[0][2]))
            elif mat_props['emissive'] is not None and max(mat_props['emissive']) > 0.0:
                line_color = mat_props['emissive']
            if line_color is not None:
                mat_props['diffuse'] = line_color

        app_key = self._make_app_key(mat_props, sampler_specs)
        return app_key, mat_props, sampler_specs, tex_transform

    def _apply_texture_transform(self, uvs, tex_transform):
        if tex_transform is None or uvs is None or len(uvs) == 0:
            return uvs
        center = np.array(getattr(tex_transform, 'center', (0.0, 0.0)) or (0.0, 0.0), dtype=np.float32)
        scale = np.array(getattr(tex_transform, 'scale', (1.0, 1.0)) or (1.0, 1.0), dtype=np.float32)
        rot = float(getattr(tex_transform, 'rotation', 0.0) or 0.0)
        trans = np.array(getattr(tex_transform, 'translation', (0.0, 0.0)) or (0.0, 0.0), dtype=np.float32)

        p = np.asarray(uvs, dtype=np.float32) - center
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

    def _extract_texcoords_from_geom(self, geom):
        geo_tex_coord = getattr(geom, 'texCoord', None)
        if not geo_tex_coord:
            return None
        resolved = self._resolve_node(geo_tex_coord)
        if hasattr(x3d, 'MultiTextureCoordinate') and isinstance(resolved, x3d.MultiTextureCoordinate):
            if getattr(resolved, 'texCoord', None):
                resolved = self._resolve_node(resolved.texCoord[0])
            else:
                return None
        if isinstance(resolved, x3d.TextureCoordinate) and getattr(resolved, 'point', None):
            return np.array(resolved.point, dtype=np.float32).reshape(-1, 2)
        return None

    # --- Shape -> mesh (handles Text as a textured quad, everything else via tessellation) ---
    def _shape_to_mesh(self, shape_node, geom, skin_coord_node=None):
        """Returns (app_key, mat_props, sampler_specs, tex_transform, verts, uvs, inds, orig_indices,
        is_skin_coord) or None when the shape produces no triangles."""
        app_key, mat_props, sampler_specs, tex_transform = self._extract_shape_appearance(shape_node, geom)

        if isinstance(geom, x3d.Text):
            built = self._build_text_mesh(geom, mat_props)
            if built is None:
                return None
            verts, uvs, inds, spec = built
            sampler_specs = {'color': spec}
            mat_props['alpha_mode'] = 'blend'
            app_key = self._make_app_key(mat_props, sampler_specs)
            return app_key, mat_props, sampler_specs, None, verts, uvs, inds, list(range(len(verts))), False

        verts, uvs, inds, orig_indices, is_skin_coord = self._tessellate_geometry(
            geom,
            skin_coord_node=skin_coord_node,
            need_uvs=bool(sampler_specs),
            line_scale=mat_props.get('line_scale', 1.0),
        )
        if verts is None or inds is None or len(verts) == 0 or len(inds) == 0:
            return None
        return app_key, mat_props, sampler_specs, tex_transform, verts, uvs, inds, orig_indices, is_skin_coord

    def _build_text_mesh(self, text_node, mat_props):
        """Rasterises an X3D Text node (string, length, maxExtent, FontStyle) into an alpha-masked quad.
        Returns (verts, uvs, inds, sampler_spec) or None."""
        strings = [str(s) for s in (getattr(text_node, 'string', None) or [])]
        if not any(s.strip() for s in strings):
            return None

        font_style = self._resolve_node(getattr(text_node, 'fontStyle', None))

        def fs_attr(name, default):
            value = getattr(font_style, name, None) if font_style is not None else None
            return default if value is None else value

        size = float(fs_attr('size', 1.0))
        if size <= 0.0:
            size = 1.0
        spacing = float(fs_attr('spacing', 1.0))
        justify = fs_attr('justify', ['BEGIN'])
        justify = [justify] if isinstance(justify, str) else list(justify or ['BEGIN'])
        justify = [str(j).strip('"\' ').upper() for j in justify]
        family = fs_attr('family', ['SERIF'])
        family = [family] if isinstance(family, str) else list(family or ['SERIF'])
        # x3d.py stores the FontStyle `style` field as `style_` (plain `style` is the CSS attribute)
        style = fs_attr('style_', None) or fs_attr('style', 'PLAIN')
        left_to_right = bool(fs_attr('leftToRight', True))
        top_to_bottom = bool(fs_attr('topToBottom', True))

        lengths = [float(v) for v in _as_array(getattr(text_node, 'length', None), 1).ravel()]
        max_extent = float(getattr(text_node, 'maxExtent', 0.0) or 0.0)

        px = 64
        font = _load_font(family[0] if family else 'SERIF', style, px)
        asc_px, desc_px = _font_ascent_descent(font, px)
        unit = size / px
        asc_w, desc_w = asc_px * unit, desc_px * unit

        major = justify[0] if justify else 'BEGIN'
        minor = justify[1] if len(justify) > 1 else 'FIRST'

        def left_of(width):
            if major == 'MIDDLE':
                return -width / 2.0
            if major == 'END':
                return -width if left_to_right else 0.0
            return 0.0 if left_to_right else -width

        lines = []
        for i, text in enumerate(strings):
            natural_px = _font_text_width(font, text)
            width = natural_px * unit
            if i < len(lengths) and lengths[i] > 0.0:
                width = lengths[i]
            if max_extent > 0.0 and width > max_extent:
                width = max_extent
            baseline = (-i if top_to_bottom else i) * spacing * size
            lines.append({'text': text, 'natural_px': natural_px, 'width': width, 'baseline': baseline})

        top = max(l['baseline'] + asc_w for l in lines)
        bottom = min(l['baseline'] - desc_w for l in lines)
        if minor == 'BEGIN':
            shift = -top
        elif minor == 'MIDDLE':
            shift = -(top + bottom) / 2.0
        elif minor == 'END':
            shift = -bottom
        else:  # FIRST: first baseline sits on y = 0
            shift = 0.0
        for l in lines:
            l['baseline'] += shift
            l['left'] = left_of(l['width'])
        top += shift
        bottom += shift

        x0 = min(l['left'] for l in lines)
        x1 = max(l['left'] + l['width'] for l in lines)
        if x1 - x0 <= 1e-9 or top - bottom <= 1e-9:
            return None

        canvas_w = max(1, int(math.ceil((x1 - x0) / unit)))
        canvas_h = max(1, int(math.ceil((top - bottom) / unit)))
        canvas = Image.new('L', (canvas_w, canvas_h), 0)
        for l in lines:
            if not l['text'].strip() or l['width'] <= 0.0:
                continue
            line_w = max(1, int(math.ceil(l['natural_px'])) + 2)
            line_h = max(1, int(math.ceil(asc_px + desc_px)) + 2)
            line_img = Image.new('L', (line_w, line_h), 0)
            ImageDraw.Draw(line_img).text((0, 0), l['text'], fill=255, font=font)
            target_w = max(1, int(round(l['width'] / unit)))
            if target_w != line_w:
                line_img = line_img.resize((target_w, line_h), Image.LANCZOS)
            paste_x = int(round((l['left'] - x0) / unit))
            paste_y = int(round((top - (l['baseline'] + asc_w)) / unit))
            canvas.paste(line_img, (paste_x, paste_y), line_img)

        max_dim = 4096
        if max(canvas.size) > max_dim:
            ratio = max_dim / max(canvas.size)
            canvas = canvas.resize(
                (max(1, int(canvas.width * ratio)), max(1, int(canvas.height * ratio))), Image.LANCZOS
            )
        # X3D t=0 is the bottom edge; ANARI row 0 is v=0
        canvas = canvas.transpose(Image.FLIP_TOP_BOTTOM)
        mask = np.asarray(canvas, dtype=np.float32) / 255.0

        base_color = mat_props['diffuse'] if mat_props.get('has_material') else (1.0, 1.0, 1.0)
        rgb = srgb_to_linear(np.array(base_color[:3], dtype=np.float32))
        rgba = np.empty((mask.shape[0], mask.shape[1], 4), dtype=np.float32)
        # X3D Text has no native background field. Render the complete text quad
        # as opaque black, then antialias the glyph color over that background.
        # This avoids transparent holes and keeps the original font/layout sizing.
        rgba[..., :3] = mask[..., None] * rgb[None, None, :]
        rgba[..., 3] = 1.0
        rgba = np.ascontiguousarray(rgba, dtype=np.float32)

        spec = {
            'key': (
                'text', tuple(strings), tuple(str(f) for f in family), str(style), tuple(justify),
                round(size, 5), round(spacing, 5), left_to_right, top_to_bottom,
                tuple(lengths), round(max_extent, 5), tuple(round(float(c), 4) for c in base_color[:3]),
            ),
            'map_type': 'color',
            'rgba': rgba,
            'repeat_s': False,
            'repeat_t': False,
        }
        verts = np.array(
            [[x0, bottom, 0.0], [x1, bottom, 0.0], [x1, top, 0.0], [x0, top, 0.0]], dtype=np.float32
        )
        uvs = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], dtype=np.float32)
        inds = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.uint32)
        return verts, uvs, inds, spec

    def _tessellate_extrusion(self, geom):
        """Extrusion: crossSection swept along spine with per-point scale/orientation (X3D spine-aligned
        cross-section planes), plus begin/end caps. Returns (verts, uvs, inds, orig_indices, False) or Nones."""
        cs = _as_array(getattr(geom, 'crossSection', None), 2)
        if len(cs) < 2:
            cs = np.array([(1, 1), (1, -1), (-1, -1), (-1, 1), (1, 1)], dtype=np.float32)
        spine = _as_array(getattr(geom, 'spine', None), 3)
        if len(spine) < 2:
            spine = np.array([(0, 0, 0), (0, 1, 0)], dtype=np.float32)
        scale = _as_array(getattr(geom, 'scale', None), 2)
        if len(scale) == 0:
            scale = np.array([(1, 1)], dtype=np.float32)
        orient = _as_array(getattr(geom, 'orientation', None), 4)
        if len(orient) == 0:
            orient = np.array([(0, 0, 1, 0)], dtype=np.float32)

        n, m = len(spine), len(cs)
        spine_closed = n > 2 and np.allclose(spine[0], spine[-1], atol=1e-6)
        cs_closed = m > 2 and np.allclose(cs[0], cs[-1], atol=1e-6)
        ccw = bool(getattr(geom, 'ccw', True))

        def pick(arr, i):
            return arr[i] if i < len(arr) else arr[-1]

        # Spine-aligned cross-section plane frames
        Y = np.zeros((n, 3), dtype=np.float64)
        Z = [None] * n
        for i in range(n):
            if spine_closed and i in (0, n - 1):
                prev_p, next_p = spine[n - 2], spine[1]
            elif i == 0:
                prev_p, next_p = spine[0], spine[1]
            elif i == n - 1:
                prev_p, next_p = spine[n - 2], spine[n - 1]
            else:
                prev_p, next_p = spine[i - 1], spine[i + 1]
            Y[i] = next_p - prev_p
            if n >= 3:
                if spine_closed and i in (0, n - 1):
                    c, a, b = 0, 1, n - 2
                elif i == 0:
                    c, a, b = 1, 2, 0
                elif i == n - 1:
                    c, a, b = n - 2, n - 1, n - 3
                else:
                    c, a, b = i, i + 1, i - 1
                z = np.cross(spine[a] - spine[c], spine[b] - spine[c]).astype(np.float64)
                Z[i] = z if np.linalg.norm(z) > 1e-8 else None

        first_valid = next((i for i in range(n) if Z[i] is not None), None)
        for i in range(n):
            y_len = np.linalg.norm(Y[i])
            if y_len > 1e-8:
                Y[i] /= y_len
            else:
                Y[i] = Y[i - 1] if i > 0 else np.array([0.0, 1.0, 0.0])
        if first_valid is not None:
            for i in range(first_valid):
                Z[i] = Z[first_valid]
            for i in range(first_valid + 1, n):
                if Z[i] is None:
                    Z[i] = Z[i - 1]
        else:
            # Straight spine: rotate the default frame (Y = +Y, Z = +Z) onto the spine direction
            for i in range(n):
                axis = np.cross([0.0, 1.0, 0.0], Y[i])
                if np.linalg.norm(axis) < 1e-6:
                    Z[i] = np.array([0.0, 0.0, 1.0] if Y[i][1] > 0 else [0.0, 0.0, -1.0])
                else:
                    angle = math.acos(float(np.clip(np.dot([0.0, 1.0, 0.0], Y[i]), -1.0, 1.0)))
                    rot = get_matrix_from_quat(quat_from_axis_angle(axis, angle))[:3, :3]
                    Z[i] = rot @ np.array([0.0, 0.0, 1.0])
        Zn = np.zeros((n, 3), dtype=np.float64)
        for i in range(n):
            z = Z[i] / np.linalg.norm(Z[i])
            if i > 0 and np.dot(z, Zn[i - 1]) < 0.0:
                z = -z
            Zn[i] = z
        X = np.cross(Y, Zn)
        X_len = np.linalg.norm(X, axis=1, keepdims=True)
        X = X / np.where(X_len > 1e-8, X_len, 1.0)

        verts = np.empty((n * m, 3), dtype=np.float32)
        for i in range(n):
            sx, sz = pick(scale, i)
            ori = pick(orient, i)
            rot = get_matrix_from_quat(quat_from_axis_angle(ori[:3], ori[3]))[:3, :3]
            ring = np.zeros((m, 3), dtype=np.float64)
            ring[:, 0] = cs[:, 0] * sx
            ring[:, 2] = cs[:, 1] * sz
            q = (rot @ ring.T).T
            verts[i * m:(i + 1) * m] = (
                spine[i] + q[:, 0:1] * X[i] + q[:, 1:2] * Y[i] + q[:, 2:3] * Zn[i]
            )

        u_den = max(m - 1, 1)
        v_den = max(n - 1, 1)
        uvs = np.empty((n * m, 2), dtype=np.float32)
        for i in range(n):
            for k in range(m):
                uvs[i * m + k] = (k / u_den, i / v_den)

        tris = []
        for i in range(n - 1):
            for k in range(m - 1):
                a = i * m + k
                b = a + 1
                c = a + m
                d = c + 1
                if ccw:
                    tris.extend([(a, b, d), (a, d, c)])
                else:
                    tris.extend([(a, d, b), (a, c, d)])

        all_verts = [verts]
        all_uvs = [uvs]
        base = n * m

        poly = cs[:-1] if cs_closed else cs
        cs_min, cs_max = poly.min(axis=0), poly.max(axis=0)
        cs_span = np.where((cs_max - cs_min) > 1e-8, cs_max - cs_min, 1.0)
        cap_tris = _triangulate_polygon_2d(poly) if len(poly) >= 3 else []
        if cap_tris and not spine_closed:
            caps = []
            if bool(getattr(geom, 'beginCap', True)):
                caps.append((0, True))
            if bool(getattr(geom, 'endCap', True)):
                caps.append((n - 1, False))
            for ring_i, is_begin in caps:
                ring_pts = verts[ring_i * m: ring_i * m + len(poly)]
                all_verts.append(ring_pts)
                all_uvs.append(((poly - cs_min) / cs_span).astype(np.float32))
                for t0, t1, t2 in cap_tris:
                    flip = is_begin == ccw
                    tris.append((base + t0, base + t2, base + t1) if flip else (base + t0, base + t1, base + t2))
                base += len(poly)

        if not tris:
            return None, None, None, [], False
        out_verts = np.ascontiguousarray(np.vstack(all_verts), dtype=np.float32)
        out_uvs = np.ascontiguousarray(np.vstack(all_uvs), dtype=np.float32)
        out_inds = np.array(tris, dtype=np.uint32).reshape(-1, 3)
        return out_verts, out_uvs, out_inds, list(range(len(out_verts))), False

    # --- Background (sky / ground gradient) ---
    def _build_background_gradient(self, rows=64):
        """Returns an (rows, 1, 4) float32 gradient, row 0 = bottom of the screen."""
        bg = self.background_node
        if bg is None:
            return np.array(
                ((0.9, 0.9, 0.9, 1.0), (0.15, 0.25, 0.8, 1.0)), dtype=np.float32
            ).reshape((2, 1, 4))

        def band(colors_raw, angles_raw):
            colors = _as_array(colors_raw, 3)
            if len(colors) == 0:
                return None, None
            angles = np.concatenate(([0.0], _as_array(angles_raw, 1).ravel())).astype(np.float64)
            count = min(len(colors), len(angles))
            return colors[:count].astype(np.float64), angles[:count]

        def sample(colors, angles, angle):
            return np.array(
                [np.interp(angle, angles, colors[:, c]) for c in range(3)], dtype=np.float32
            )

        sky, sky_angles = band(getattr(bg, 'skyColor', None), getattr(bg, 'skyAngle', None))
        if sky is None:
            sky, sky_angles = np.zeros((1, 3)), np.array([0.0])
        ground, ground_angles = band(getattr(bg, 'groundColor', None), getattr(bg, 'groundAngle', None))

        theta_bottom = math.pi if ground is not None else math.pi / 2.0
        out = np.ones((rows, 1, 4), dtype=np.float32)
        for r in range(rows):
            t = r / (rows - 1)
            theta = theta_bottom * (1.0 - t)  # 0 = zenith, pi/2 = horizon, pi = nadir
            if theta <= math.pi / 2.0 or ground is None:
                out[r, 0, :3] = sample(sky, sky_angles, theta)
            else:
                out[r, 0, :3] = sample(ground, ground_angles, math.pi - theta)
        return np.ascontiguousarray(out, dtype=np.float32)

    # --- Geometry Tessellation ---
    def _tessellate_geometry(self, geom, skin_coord_node=None, need_uvs=False, line_scale=1.0):
        """Returns (verts_arr, uvs_arr_or_None, inds_arr (M, 3), orig_coord_indices, is_skin_coord)."""
        if isinstance(geom, x3d.Extrusion):
            return self._tessellate_extrusion(geom)

        if isinstance(geom, x3d.Cylinder):
            verts, uvs, inds = [], [], []
            h2, r, sides = geom.height / 2.0, geom.radius, 16
            for i in range(sides + 1):
                u = i / sides
                angle = 2 * math.pi * u
                x, z = r * math.cos(angle), r * math.sin(angle)
                verts.extend([[x, -h2, z], [x, h2, z]])
                uvs.extend([[u, 0.0], [u, 1.0]])
            for i in range(sides):
                p1, p2 = i * 2, (i + 1) * 2
                inds.extend([[p1, p2, p2 + 1], [p1, p2 + 1, p1 + 1]])
            return (
                np.array(verts, dtype=np.float32),
                np.array(uvs, dtype=np.float32),
                np.array(inds, dtype=np.uint32),
                list(range(len(verts))),
                False,
            )

        if isinstance(geom, x3d.Sphere):
            verts, uvs, inds = [], [], []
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
                    inds.extend([[p1, p2, p4], [p1, p4, p3]])
            return (
                np.array(verts, dtype=np.float32),
                np.array(uvs, dtype=np.float32),
                np.array(inds, dtype=np.uint32),
                list(range(len(verts))),
                False,
            )

        if isinstance(geom, x3d.Cone):
            verts, uvs, inds = [], [], []
            h2, r, sides = geom.height / 2.0, geom.bottomRadius, 16
            verts.append([0.0, h2, 0.0])
            uvs.append([0.5, 1.0])
            for i in range(sides + 1):
                u = i / sides
                angle = 2 * math.pi * u
                x, z = r * math.cos(angle), r * math.sin(angle)
                verts.append([x, -h2, z])
                uvs.append([u, 0.0])
            for i in range(1, sides + 1):
                inds.append([0, i + 1, i])
            return (
                np.array(verts, dtype=np.float32),
                np.array(uvs, dtype=np.float32),
                np.array(inds, dtype=np.uint32),
                list(range(len(verts))),
                False,
            )

        if isinstance(geom, x3d.Box):
            verts, uvs, inds = [], [], []
            hx, hy, hz = [s / 2.0 for s in geom.size]
            face_defs = [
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
                inds.extend([[base, base + 1, base + 2], [base, base + 2, base + 3]])
            return (
                np.array(verts, dtype=np.float32),
                np.array(uvs, dtype=np.float32),
                np.array(inds, dtype=np.uint32),
                list(range(len(verts))),
                False,
            )

        if isinstance(geom, x3d.IndexedFaceSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            if len(pts) == 0:
                return None, None, None, [], False

            is_skin_coord = self._is_skin_coord_node(geom.coord, coord_node, skin_coord_node)
            uv_pts = self._extract_texcoords_from_geom(geom)
            final_pos, final_uvs, final_inds, orig_map = unroll_indexed_face_set(
                pts,
                uv_pts,
                getattr(geom, 'coordIndex', None),
                getattr(geom, 'texCoordIndex', None),
            )
            if final_pos is None:
                return None, None, None, [], False
            if final_uvs is None and need_uvs:
                final_uvs = self._default_planar_uvs(final_pos)
            return final_pos, final_uvs, final_inds, orig_map.tolist(), is_skin_coord

        if isinstance(geom, x3d.IndexedTriangleSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            raw_idx = getattr(geom, 'index', None) or []
            n_tris = (len(raw_idx) // 3) * 3
            if len(pts) == 0 or n_tris < 3:
                return None, None, None, [], False
            is_skin_coord = self._is_skin_coord_node(geom.coord, coord_node, skin_coord_node)
            uv_pts = self._extract_texcoords_from_geom(geom)
            if uv_pts is not None and len(uv_pts) >= len(pts):
                uvs = uv_pts[:len(pts)]
            elif need_uvs:
                uvs = self._default_planar_uvs(pts)
            else:
                uvs = None
            inds = np.array(raw_idx[:n_tris], dtype=np.uint32).reshape(-1, 3)
            return pts, uvs, inds, list(range(len(pts))), is_skin_coord

        if isinstance(geom, x3d.TriangleSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            n_verts = (len(pts) // 3) * 3
            if n_verts < 3:
                return None, None, None, [], False
            is_skin_coord = self._is_skin_coord_node(geom.coord, coord_node, skin_coord_node)
            pts = pts[:n_verts]
            uv_pts = self._extract_texcoords_from_geom(geom)
            if uv_pts is not None and len(uv_pts) >= n_verts:
                uvs = uv_pts[:n_verts]
            elif need_uvs:
                uvs = self._default_planar_uvs(pts)
            else:
                uvs = None
            inds = np.arange(n_verts, dtype=np.uint32).reshape(-1, 3)
            return pts, uvs, inds, list(range(n_verts)), is_skin_coord

        if isinstance(geom, x3d.LineSet) and geom.coord is not None:
            coord_node = self._resolve_node(geom.coord)
            pts = np.array(getattr(coord_node, 'point', []) or [], dtype=np.float32).reshape(-1, 3)
            if len(pts) < 2:
                return None, None, None, [], False
            v_counts = getattr(geom, 'vertexCount', []) or [len(pts)]
            verts, uvs, inds = [], [], []
            radius, sides, idx = 0.0025 * float(line_scale), 4, 0
            for count in v_counts:
                for k in range(count - 1):
                    if idx + k + 1 >= len(pts):
                        break
                    p0, p1 = pts[idx + k], pts[idx + k + 1]
                    seg = p1 - p0
                    length = np.linalg.norm(seg)
                    if length < 1e-6:
                        continue
                    d = seg / length
                    up = (
                        np.array([0, 1, 0], dtype=np.float32)
                        if abs(d[1]) < 0.9
                        else np.array([1, 0, 0], dtype=np.float32)
                    )
                    u = np.cross(d, up)
                    u /= np.linalg.norm(u)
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
                        inds.extend([[a, b, b + 1], [a, b + 1, a + 1]])
                idx += count
            if not verts or not inds:
                return None, None, None, [], False
            return (
                np.array(verts, dtype=np.float32),
                np.array(uvs, dtype=np.float32),
                np.array(inds, dtype=np.uint32),
                list(range(len(verts))),
                False,
            )
        print("Unhandled", type(geom))

        return None, None, None, [], False

    def _is_skin_coord_node(self, raw_coord_ref, resolved_coord_node, skin_coord_node):
        if skin_coord_node is None:
            return False
        if resolved_coord_node is skin_coord_node:
            return True
        sc_def = getattr(skin_coord_node, 'DEF', None)
        if sc_def is not None:
            if getattr(raw_coord_ref, 'USE', None) == sc_def or getattr(resolved_coord_node, 'DEF', None) == sc_def:
                return True
        return False

    # --- ANARI Surface / Batch Creation ---
    def _create_anari_batch(self, batch_data):
        base_vertices = np.ascontiguousarray(np.array(batch_data['vertices'], dtype=np.float32).reshape(-1, 3))
        indices = np.ascontiguousarray(np.array(batch_data['indices'], dtype=np.uint32).reshape(-1, 3))
        if len(base_vertices) == 0 or len(indices) == 0:
            return None

        raw_uvs = batch_data.get('uvs')
        uvs = (
            np.ascontiguousarray(np.array(raw_uvs, dtype=np.float32).reshape(-1, 2))
            if raw_uvs is not None and len(raw_uvs) == len(base_vertices)
            else None
        )
        tangents = None
        if uvs is not None and batch_data.get('compute_tangents', False):
            tangents = calculate_tangents_indexed(base_vertices, uvs, indices)

        geom = self.device.newGeometry("triangle")
        vertex_array = self.device.newArray1D(base_vertices, anari.FLOAT32_VEC3)
        geom.setParameter("vertex.position", anari.ARRAY1D, vertex_array)

        uv_array = None
        if uvs is not None:
            uv_array = self.device.newArray1D(uvs, anari.FLOAT32_VEC2)
            geom.setParameter("vertex.attribute0", anari.ARRAY1D, uv_array)

        tan_array = None
        if tangents is not None and len(tangents) == len(base_vertices):
            tan_array = self.device.newArray1D(np.ascontiguousarray(tangents, dtype=np.float32), anari.FLOAT32_VEC3)
            geom.setParameter("vertex.tangent", anari.ARRAY1D, tan_array)

        index_array = self.device.newArray1D(indices, anari.UINT32_VEC3)
        geom.setParameter("primitive.index", anari.ARRAY1D, index_array)
        geom.commitParameters()

        mat_props = batch_data['mat_props']
        sampler_specs = batch_data['sampler_specs']
        samplers = {}
        sampler_refs = []
        for map_type, spec in sampler_specs.items():
            res = self._get_or_create_anari_sampler(spec)
            if res is not None:
                sampler, img_arr = res
                samplers[map_type] = sampler
                sampler_refs.append((sampler, img_arr))

        mat = self.device.newMaterial("physicallyBased")
        if 'color' in samplers:
            mat.setParameter("baseColor", anari.SAMPLER, samplers['color'])
        else:
            mat.setParameter(
                'baseColor',
                anari.FLOAT32_VEC3,
                tuple(float(c) for c in mat_props['diffuse'][:3]),
            )
        mat.setParameter('metallic', anari.FLOAT32, float(mat_props['metallic']))
        mat.setParameter('roughness', anari.FLOAT32, float(mat_props['roughness']))
        opacity = float(mat_props.get('opacity', 1.0))
        alpha_mode = mat_props.get('alpha_mode') or ('blend' if opacity < 1.0 else None)
        if opacity < 1.0:
            mat.setParameter('opacity', anari.FLOAT32, opacity)
        if alpha_mode:
            mat.setParameter('alphaMode', anari.STRING, alpha_mode)
        if 'normal' in samplers:
            mat.setParameter("normal", anari.SAMPLER, samplers['normal'])
        if 'occlusion' in samplers:
            mat.setParameter("occlusion", anari.SAMPLER, samplers['occlusion'])
        mat.commitParameters()

        surface = self.device.newSurface()
        surface.setParameter('geometry', anari.GEOMETRY, geom)
        surface.setParameter('material', anari.MATERIAL, mat)
        pick_id = self._next_pick_id
        self._next_pick_id += 1
        pick_label = batch_data.get('pick_label')
        if not pick_label and batch_data.get('mode') == 'rigid':
            joint_keys = list(dict.fromkeys(x[0] for x in batch_data.get('joint_slices', [])))
            if len(joint_keys) == 1:
                pick_label = f'HAnimJoint: {joint_keys[0]}'
            elif joint_keys:
                pick_label = 'HAnim segments: ' + ', '.join(joint_keys[:4])
                if len(joint_keys) > 4:
                    pick_label += f' (+{len(joint_keys) - 4} more)'
        if not pick_label and batch_data.get('mode') == 'skin':
            pick_label = 'HAnim skinned humanoid'
        if not pick_label:
            pick_label = f"X3D {batch_data.get('mode', 'geometry')} surface {pick_id}"
        try:
            surface.setParameter('id', anari.UINT32, int(pick_id))
            self.pick_id_to_label[pick_id] = str(pick_label)
        except Exception as exc:
            # Keep rendering on devices without KHR_FRAME_CHANNEL_OBJECT_ID.
            if pick_id == 1:
                print(f"ANARI surface picking unavailable: {exc}")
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
            'uses_master_skin': batch_data.get('uses_master_skin', False),
            'unrolled_to_orig': batch_data.get('unrolled_to_orig', None),
            'anari_geometry': geom,
            'anari_vertex_array': vertex_array,
            'anari_uv_array': uv_array,
            'anari_tan_array': tan_array,
            'anari_index_array': index_array,
            'anari_material': mat,
            'anari_samplers': sampler_refs,
            'anari_surface': surface,
        }

    # --- Static Scene Setup ---
    def _setup_static_scene(self, scene_node, skip_shape_ids=None):
        batches = {}
        skip_shape_ids = skip_shape_ids or set()
        skip_defs = {'HAnimV2Landmarks', 'AnimationSelectMenu', 'HudXform'}

        def collect_static(node, parent_transform):
            node = self._resolve_node(node)
            if node is None:
                return
            node_def = getattr(node, 'DEF', None)
            if node_def in skip_defs:
                return
            if isinstance(node, x3d.HAnimHumanoid):
                return

            local_transform = parent_transform @ self._get_transform_matrix(node)

            if isinstance(node, x3d.Shape):
                if id(node) in skip_shape_ids:
                    return
                geom = self._resolve_node(getattr(node, 'geometry', None))
                if geom is None:
                    return
                mesh = self._shape_to_mesh(node, geom, skin_coord_node=None)
                if mesh is None:
                    return
                app_key, mat_props, sampler_specs, tex_transform, verts, uvs, inds, _, _ = mesh

                has_uv = (uvs is not None and len(uvs) == len(verts))
                b_key = ('static', app_key, has_uv, id(node))
                if b_key not in batches:
                    batches[b_key] = {
                        'mode': 'static',
                        'vertices': [],
                        'uvs': [] if has_uv else None,
                        'indices': [],
                        'mat_props': mat_props,
                        'sampler_specs': sampler_specs,
                        'compute_tangents': ('normal' in sampler_specs),
                        'pick_label': getattr(node, 'DEF', None) or f'X3D Shape ({type(geom).__name__})',
                    }
                batch = batches[b_key]
                offset = len(batch['vertices'])
                verts_h = np.hstack((verts, np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (local_transform @ verts_h.T).T[:, :3]
                batch['vertices'].extend(transformed_verts.tolist())
                if has_uv and batch['uvs'] is not None:
                    uv_arr = self._apply_texture_transform(uvs, tex_transform)
                    batch['uvs'].extend(uv_arr.tolist())
                batch['indices'].extend((inds + offset).tolist())
                return

            if hasattr(x3d, 'Switch') and isinstance(node, x3d.Switch):
                choice = getattr(node, 'whichChoice', -1)
                children = getattr(node, 'children', []) or []
                if 0 <= choice < len(children):
                    collect_static(children[choice], local_transform)
                return

            for child in self._child_nodes(node):
                collect_static(child, local_transform)

        collect_static(scene_node, np.identity(4, dtype=np.float32))
        for b_data in batches.values():
            created = self._create_anari_batch(b_data)
            if created is not None:
                self.static_batches.append(created)

    # --- Per-Humanoid H-Anim Hybrid Setup (Rigid Segments + Skinned Meshes) ---
    def _setup_hanim(self, hanim_data):
        humanoid_node = hanim_data.node
        consumed_shape_ids = set()

        skeleton_list = getattr(humanoid_node, 'skeleton', []) or []
        root_candidates = [self._resolve_node(n) for n in skeleton_list]
        hanim_data.root_joint = next(
            (n for n in root_candidates if isinstance(n, x3d.HAnimJoint)),
            None,
        )
        if hanim_data.root_joint is None:
            return consumed_shape_ids

        hanim_data.skin_coord_node = self._resolve_node(getattr(humanoid_node, 'skinCoord', None))
        if hanim_data.skin_coord_node is not None and getattr(hanim_data.skin_coord_node, 'point', None):
            hanim_data.base_vertices = np.array(
                hanim_data.skin_coord_node.point, dtype=np.float32
            ).reshape(-1, 3)

        # 1. Build skeleton map for this humanoid from skeleton hierarchy AND humanoid.joints
        def ensure_joint(joint_node, parent_key=None):
            joint_node = self._resolve_node(joint_node)
            if not isinstance(joint_node, x3d.HAnimJoint):
                return None
            joint_def = getattr(joint_node, 'DEF', None)
            key = joint_def if joint_def else f"__anon_joint_{id(joint_node)}"

            if key not in hanim_data.joints:
                rot = getattr(joint_node, 'rotation', (0, 1, 0, 0)) or (0, 1, 0, 0)
                initial_rot = quat_from_axis_angle(rot[:3], rot[3])
                hanim_data.joints[key] = {
                    'node': joint_node,
                    'parent': parent_key,
                    'children': [],
                    'initial_rotation': initial_rot,
                    'current_rotation': initial_rot,
                    'current_translation': np.zeros(3, dtype=np.float32),
                    'bind_pose_matrix': np.identity(4, dtype=np.float32),
                    'inv_bind_pose_matrix': np.identity(4, dtype=np.float32),
                    'skin_coord_index': getattr(joint_node, 'skinCoordIndex', []) or [],
                    'skin_coord_weight': getattr(joint_node, 'skinCoordWeight', []) or [],
                }
                if joint_def:
                    self.joint_def_to_humanoids.setdefault(joint_def, []).append((hanim_data, key))
            elif parent_key and hanim_data.joints[key]['parent'] is None:
                hanim_data.joints[key]['parent'] = parent_key

            for child_ref in getattr(joint_node, 'children', []) or []:
                child = self._resolve_node(child_ref)
                if isinstance(child, x3d.HAnimJoint):
                    child_def = getattr(child, 'DEF', None)
                    child_key = child_def if child_def else f"__anon_joint_{id(child)}"
                    if child_key not in hanim_data.joints[key]['children']:
                        hanim_data.joints[key]['children'].append(child_key)
                    ensure_joint(child, parent_key=key)
            return key

        hanim_data.root_joint_key = ensure_joint(hanim_data.root_joint)
        for joint_ref in getattr(humanoid_node, 'joints', []) or []:
            ensure_joint(joint_ref)

        # 2. Collect rigid HAnimSegment meshes attached to this humanoid's joints
        rigid_batches = {}

        def collect_rigid_from_node(node, parent_transform, joint_key):
            node = self._resolve_node(node)
            if node is None or isinstance(node, x3d.HAnimJoint):
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                consumed_shape_ids.add(id(node))
                geom = self._resolve_node(getattr(node, 'geometry', None))
                if geom is None:
                    return
                mesh = self._shape_to_mesh(node, geom, skin_coord_node=None)
                if mesh is None:
                    return
                app_key, mat_props, sampler_specs, tex_transform, verts, uvs, inds, _, _ = mesh

                has_uv = (uvs is not None and len(uvs) == len(verts))
                b_key = ('rigid', app_key, has_uv, joint_key)
                if b_key not in rigid_batches:
                    rigid_batches[b_key] = {
                        'mode': 'rigid',
                        'vertices': [],
                        'uvs': [] if has_uv else None,
                        'indices': [],
                        'joint_slices': [],
                        'mat_props': mat_props,
                        'sampler_specs': sampler_specs,
                        'compute_tangents': ('normal' in sampler_specs),
                    }
                batch = rigid_batches[b_key]
                start = len(batch['vertices'])
                verts_h = np.hstack((verts, np.ones((len(verts), 1), dtype=np.float32)))
                transformed_verts = (local_transform @ verts_h.T).T[:, :3]
                batch['vertices'].extend(transformed_verts.tolist())
                if has_uv and batch['uvs'] is not None:
                    uv_arr = self._apply_texture_transform(uvs, tex_transform)
                    batch['uvs'].extend(uv_arr.tolist())
                batch['indices'].extend((inds + start).tolist())
                end = len(batch['vertices'])
                if (
                    batch['joint_slices']
                    and batch['joint_slices'][-1][0] == joint_key
                    and batch['joint_slices'][-1][2] == start
                ):
                    prev_j, prev_s, _ = batch['joint_slices'][-1]
                    batch['joint_slices'][-1] = (prev_j, prev_s, end)
                else:
                    batch['joint_slices'].append((joint_key, start, end))
                return

            for child in self._child_nodes(node):
                collect_rigid_from_node(child, local_transform, joint_key)

        for joint_key, joint_info in hanim_data.joints.items():
            for child_ref in getattr(joint_info['node'], 'children', []) or []:
                child = self._resolve_node(child_ref)
                if isinstance(child, x3d.HAnimSegment):
                    collect_rigid_from_node(child, np.identity(4, dtype=np.float32), joint_key)

        # 3. Collect normalized skin weights per original skinCoord vertex index
        skin_weights_by_coord = {}
        for j_key, j_info in hanim_data.joints.items():
            for c_idx, weight in zip(j_info['skin_coord_index'], j_info['skin_coord_weight']):
                if weight > 0:
                    skin_weights_by_coord.setdefault(int(c_idx), []).append((j_key, float(weight)))
        for c_idx, pairs in skin_weights_by_coord.items():
            total_w = sum(w for _, w in pairs)
            if total_w > 1e-6:
                skin_weights_by_coord[c_idx] = [(jk, w / total_w) for jk, w in pairs]

        if hanim_data.base_vertices is not None:
            n_master = len(hanim_data.base_vertices)
            master_lists = {}
            master_unweighted = []
            for c_idx in range(n_master):
                pairs = skin_weights_by_coord.get(c_idx)
                if not pairs:
                    master_unweighted.append(c_idx)
                else:
                    for j_key, w in pairs:
                        entry = master_lists.setdefault(j_key, ([], []))
                        entry[0].append(c_idx)
                        entry[1].append(w)
            hanim_data.master_joint_influences = {
                jk: (np.array(v_list, dtype=np.int32), np.array(w_list, dtype=np.float32))
                for jk, (v_list, w_list) in master_lists.items()
            }
            hanim_data.master_unweighted_indices = np.array(master_unweighted, dtype=np.int32)

        # 4. Collect skinned Shapes from BOTH humanoid.skin AND any scene Shape referencing this humanoid's skinCoord
        skin_batches_list = []

        def add_skin_shape(shape_node, local_transform):
            shape_node = self._resolve_node(shape_node)
            if not isinstance(shape_node, x3d.Shape) or id(shape_node) in consumed_shape_ids:
                return
            consumed_shape_ids.add(id(shape_node))
            geom = self._resolve_node(getattr(shape_node, 'geometry', None))
            if geom is None:
                return

            mesh = self._shape_to_mesh(shape_node, geom, skin_coord_node=hanim_data.skin_coord_node)
            if mesh is None:
                return
            (app_key, mat_props, sampler_specs, tex_transform, verts, uvs, inds,
             orig_coord_indices, is_skin_coord) = mesh

            is_identity_xform = np.allclose(local_transform, np.identity(4, dtype=np.float32), atol=1e-5)
            verts_h = np.hstack((verts, np.ones((len(verts), 1), dtype=np.float32)))
            transformed_verts = verts if is_identity_xform else (local_transform @ verts_h.T).T[:, :3]
            if uvs is not None and len(uvs) == len(verts):
                uvs = self._apply_texture_transform(uvs, tex_transform)
            else:
                uvs = None

            uses_master_skin = (
                is_skin_coord
                and is_identity_xform
                and hanim_data.base_vertices is not None
                and len(orig_coord_indices) == len(transformed_verts)
            )

            joint_influences = {}
            unweighted_indices = np.empty(0, dtype=np.int32)
            unrolled_to_orig = None

            if uses_master_skin:
                unrolled_to_orig = np.array(orig_coord_indices, dtype=np.int32)
            else:
                effective_orig = (
                    orig_coord_indices
                    if (is_skin_coord or hanim_data.skin_coord_node is None) and orig_coord_indices
                    else [-1] * len(transformed_verts)
                )
                ji_lists = {}
                unweighted = []
                for v_idx, orig_idx in enumerate(effective_orig):
                    pairs = skin_weights_by_coord.get(orig_idx) if orig_idx >= 0 else None
                    if not pairs:
                        unweighted.append(v_idx)
                    else:
                        for j_key, w in pairs:
                            entry = ji_lists.setdefault(j_key, ([], []))
                            entry[0].append(v_idx)
                            entry[1].append(w)
                joint_influences = {
                    jk: (np.array(v_list, dtype=np.int32), np.array(w_list, dtype=np.float32))
                    for jk, (v_list, w_list) in ji_lists.items()
                }
                unweighted_indices = np.array(unweighted, dtype=np.int32)

            skin_batches_list.append({
                'mode': 'skin',
                'vertices': transformed_verts,
                'uvs': uvs,
                'indices': inds,
                'mat_props': mat_props,
                'sampler_specs': sampler_specs,
                'compute_tangents': (uvs is not None),
                'uses_master_skin': uses_master_skin,
                'unrolled_to_orig': unrolled_to_orig,
                'joint_influences': joint_influences,
                'unweighted_indices': unweighted_indices,
            })

        def collect_skin_from_node(node, parent_transform):
            node = self._resolve_node(node)
            if node is None:
                return
            local_transform = parent_transform @ self._get_transform_matrix(node)
            if isinstance(node, x3d.Shape):
                add_skin_shape(node, local_transform)
                return
            for child in self._child_nodes(node):
                collect_skin_from_node(child, local_transform)

        for skin_node in getattr(humanoid_node, 'skin', []) or []:
            collect_skin_from_node(skin_node, np.identity(4, dtype=np.float32))

        if hanim_data.skin_coord_node is not None:
            for candidate in list(self.def_map.values()):
                if isinstance(candidate, x3d.Shape) and id(candidate) not in consumed_shape_ids:
                    geom = self._resolve_node(getattr(candidate, 'geometry', None))
                    if geom is not None and getattr(geom, 'coord', None) is not None:
                        geom_coord = self._resolve_node(geom.coord)
                        if self._is_skin_coord_node(geom.coord, geom_coord, hanim_data.skin_coord_node):
                            add_skin_shape(candidate, np.identity(4, dtype=np.float32))

        # 5. Calculate bind poses & inverse bind pose matrices for this humanoid
        def calculate_bind_poses(joint_key, parent_bind_matrix):
            joint_info = hanim_data.joints[joint_key]
            parent_key = joint_info['parent']
            parent_center = np.zeros(3, dtype=np.float32)
            if parent_key:
                parent_center = np.array(
                    getattr(hanim_data.joints[parent_key]['node'], 'center', (0, 0, 0)) or (0, 0, 0),
                    dtype=np.float32,
                )
            joint_center = np.array(
                getattr(joint_info['node'], 'center', (0, 0, 0)) or (0, 0, 0),
                dtype=np.float32,
            )
            local_translation_mat = np.identity(4, dtype=np.float32)
            local_translation_mat[:3, 3] = joint_center - parent_center
            rotation_mat = get_matrix_from_quat(joint_info['initial_rotation'])
            bind_matrix = parent_bind_matrix @ local_translation_mat @ rotation_mat
            joint_info['bind_pose_matrix'] = bind_matrix
            joint_info['inv_bind_pose_matrix'] = np.linalg.inv(bind_matrix)
            for child_key in joint_info['children']:
                calculate_bind_poses(child_key, bind_matrix)

        calculate_bind_poses(hanim_data.root_joint_key, np.identity(4, dtype=np.float32))

        for b_data in list(rigid_batches.values()) + skin_batches_list:
            created = self._create_anari_batch(b_data)
            if created is not None:
                hanim_data.render_batches.append(created)

        return consumed_shape_ids

    # --- Animation & ROUTE Execution ---
    def _trigger_menu_touch(self, touch_def):
        actions = self.touch_routes.get(touch_def)
        if not actions:
            return
        now = time.time()

        if self.intro_animation_active:
            self.intro_animation_active = False
            self.character_animation_start_time = now
            self.ax.set_title("Drag to orbit, Scroll to zoom")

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

    def _animate_scene(self, current_time, root_rotation_angle=math.pi):
        if not self.humanoids:
            return

        active_timers = [
            (name, state) for name, state in self.timer_states.items() if state['active']
        ]

        # Apply active TimeSensor -> Interpolator -> HAnimJoint updates across all humanoids
        if active_timers and not self.intro_animation_active:
            for h_data in self.humanoids:
                for joint_info in h_data.joints.values():
                    joint_info['current_rotation'] = joint_info['initial_rotation']
                    joint_info['current_translation'] = np.zeros(3, dtype=np.float32)

            for timer_def, state in active_timers:
                timer_node = state['node']
                interval = getattr(timer_node, 'cycleInterval', 1.0) or 1.0
                elapsed = max(0.0, current_time - state['start_time'])
                is_loop = bool(getattr(timer_node, 'loop', False) or state.get('force_loop', False))
                if not is_loop and elapsed >= interval:
                    state['active'] = False
                    fraction = 1.0
                else:
                    fraction = (elapsed % interval) / interval

                for interp_def in self.timer_routes.get(timer_def, []):
                    for to_field, joint_def in self.interp_routes.get(interp_def, []):
                        targets = self.joint_def_to_humanoids.get(joint_def)
                        if not targets:
                            continue
                        if to_field in ('set_rotation', 'rotation') and interp_def in self.interpolators:
                            interp = self.interpolators[interp_def]
                            if interp.quaternionValue:
                                anim_rot = self._get_interpolated_value(interp, fraction)
                                for h_data, j_key in targets:
                                    init_rot = h_data.joints[j_key]['initial_rotation']
                                    h_data.joints[j_key]['current_rotation'] = (
                                        self._multiply_quaternions(init_rot, anim_rot)
                                    )
                        elif to_field in ('set_translation', 'translation') and interp_def in self.pos_interpolators:
                            interp = self.pos_interpolators[interp_def]
                            if len(interp.vectorValue) > 0:
                                anim_trans = self._get_interpolated_vector(interp, fraction)
                                for h_data, j_key in targets:
                                    h_data.joints[j_key]['current_translation'] = anim_trans

        scene_root_rot = get_matrix_from_quat(quat_from_axis_angle([0, 1, 0], root_rotation_angle))

        # Deform each humanoid independently using its own skeleton, world transform, and batches
        for h_data in self.humanoids:
            if h_data.root_joint_key is None or not h_data.render_batches:
                continue

            joint_skin_matrices = {}

            def update_transforms(joint_key, parent_world_matrix):
                joint_info = h_data.joints[joint_key]
                parent_key = joint_info['parent']
                parent_center = np.zeros(3, dtype=np.float32)
                if parent_key:
                    parent_center = np.array(
                        getattr(h_data.joints[parent_key]['node'], 'center', (0, 0, 0)) or (0, 0, 0),
                        dtype=np.float32,
                    )

                joint_center = np.array(
                    getattr(joint_info['node'], 'center', (0, 0, 0)) or (0, 0, 0),
                    dtype=np.float32,
                )
                local_translation_mat = np.identity(4, dtype=np.float32)
                local_translation_mat[:3, 3] = (joint_center - parent_center) + joint_info['current_translation']
                rotation_mat = get_matrix_from_quat(joint_info['current_rotation'])
                world_matrix = parent_world_matrix @ local_translation_mat @ rotation_mat

                joint_skin_matrices[joint_key] = world_matrix @ joint_info['inv_bind_pose_matrix']

                for child_key in joint_info['children']:
                    update_transforms(child_key, world_matrix)

            humanoid_root_transform = scene_root_rot @ h_data.world_transform
            update_transforms(h_data.root_joint_key, humanoid_root_transform)

            deformed_master = None
            if h_data.base_vertices is not None and any(
                b.get('uses_master_skin', False) for b in h_data.render_batches
            ):
                master_base = h_data.base_vertices
                master_h = np.hstack((master_base, np.ones((len(master_base), 1), dtype=np.float32)))
                deformed_master = np.zeros_like(master_base)
                u_idx = h_data.master_unweighted_indices
                if len(u_idx) > 0:
                    deformed_master[u_idx] = (humanoid_root_transform @ master_h[u_idx].T).T[:, :3]
                for joint_key, (v_idx, weights) in h_data.master_joint_influences.items():
                    if joint_key in joint_skin_matrices:
                        m = joint_skin_matrices[joint_key]
                        transformed = (m @ master_h[v_idx].T).T[:, :3]
                        np.add.at(deformed_master, v_idx, transformed * weights[:, None])

            for batch in h_data.render_batches:
                mode = batch['mode']
                if mode == 'rigid':
                    deformed_vertices = np.copy(batch['base_vertices'])
                    for joint_key, start, end in batch['joint_slices']:
                        if end > start and joint_key in joint_skin_matrices:
                            m = joint_skin_matrices[joint_key]
                            verts_h = np.hstack(
                                (batch['base_vertices'][start:end], np.ones((end - start, 1), dtype=np.float32))
                            )
                            deformed_vertices[start:end] = (m @ verts_h.T).T[:, :3]
                elif mode == 'skin':
                    if batch.get('uses_master_skin', False) and deformed_master is not None:
                        deformed_vertices = deformed_master[batch['unrolled_to_orig']]
                    else:
                        deformed_vertices = np.zeros_like(batch['base_vertices'])
                        u_idx = batch['unweighted_indices']
                        if len(u_idx) > 0:
                            verts_h = np.hstack(
                                (batch['base_vertices'][u_idx], np.ones((len(u_idx), 1), dtype=np.float32))
                            )
                            deformed_vertices[u_idx] = (humanoid_root_transform @ verts_h.T).T[:, :3]
                        for joint_key, (v_idx, weights) in batch['joint_influences'].items():
                            if joint_key in joint_skin_matrices:
                                m = joint_skin_matrices[joint_key]
                                verts_h = np.hstack(
                                    (batch['base_vertices'][v_idx], np.ones((len(v_idx), 1), dtype=np.float32))
                                )
                                transformed = (m @ verts_h.T).T[:, :3]
                                np.add.at(deformed_vertices, v_idx, transformed * weights[:, None])
                else:
                    continue

                deformed_vertices = np.ascontiguousarray(deformed_vertices, dtype=np.float32)
                batch['anari_vertex_array'] = self.device.newArray1D(deformed_vertices, anari.FLOAT32_VEC3)
                batch['anari_geometry'].setParameter("vertex.position", anari.ARRAY1D, batch['anari_vertex_array'])
                batch['anari_geometry'].commitParameters()

    def _get_interpolated_value(self, interpolator, fraction):
        keys = interpolator.key
        values = interpolator.quaternionValue
        n = min(len(keys), len(values))
        if n == 0:
            return np.array([0, 0, 0, 1], dtype=np.float32)
        if fraction <= keys[0]:
            return values[0]
        if fraction >= keys[n - 1]:
            return values[n - 1]

        for i in range(n - 1):
            if keys[i] <= fraction < keys[i + 1]:
                span = keys[i + 1] - keys[i]
                t = (fraction - keys[i]) / span if span > 1e-8 else 0.0
                q1, q2 = values[i], values[i + 1]
                dot = float(np.dot(q1, q2))
                if dot < 0.0:
                    q2, dot = -q2, -dot
                if dot > 0.9995:
                    result = q1 + t * (q2 - q1)
                else:
                    theta_0 = np.arccos(np.clip(dot, -1.0, 1.0))
                    sin_theta_0 = np.sin(theta_0)
                    if sin_theta_0 > 1e-6:
                        s0 = np.sin((1 - t) * theta_0) / sin_theta_0
                        s1 = np.sin(t * theta_0) / sin_theta_0
                        result = (s0 * q1) + (s1 * q2)
                    else:
                        result = q1 + t * (q2 - q1)
                norm = np.linalg.norm(result)
                return result / norm if norm > 1e-6 else q1
        return values[n - 1]

    def _get_interpolated_vector(self, interpolator, fraction):
        keys = interpolator.key
        values = interpolator.vectorValue
        n = min(len(keys), len(values))
        if n == 0:
            return np.zeros(3, dtype=np.float32)
        if fraction <= keys[0]:
            return values[0]
        if fraction >= keys[n - 1]:
            return values[n - 1]

        for i in range(n - 1):
            if keys[i] <= fraction < keys[i + 1]:
                span = keys[i + 1] - keys[i]
                t = (fraction - keys[i]) / span if span > 1e-8 else 0.0
                return (1.0 - t) * values[i] + t * values[i + 1]
        return values[n - 1]

    # --- Display, UI Menu & Event Loop ---
    def _setup_display(self):
        has_menu = len(self.menu_items) > 0
        render_w_frac = 0.82 if has_menu else 1.0
        render_h_frac = 0.94
        render_w = max(1, int(round(self.width * render_w_frac)))
        render_h = max(1, int(round(self.height * render_h_frac)))

        self.cam_state = CameraState(self.initial_camera_pos, self.initial_camera_at)
        self.camera = self.device.newCamera("perspective")
        self.camera.setParameter('aspect', anari.FLOAT32, float(render_w / render_h))
        self.camera.setParameter('fovy', anari.FLOAT32, float(math.radians(60.0)))
        self._update_camera()

        self.renderer = self.device.newRenderer("default")
        bg_values = self._build_background_gradient()
        self.bg_gradient = self._create_array2d(bg_values, anari.FLOAT32_VEC4, 1, bg_values.shape[0])
        self.renderer.setParameter('background', anari.ARRAY2D, self.bg_gradient)
        self.renderer.setParameter('ambientRadiance', anari.FLOAT32, 0.4)
        self.renderer.commitParameters()

        self.frame = self.device.newFrame()
        self.frame.setParameter('size', anari.UINT32_VEC2, (render_w, render_h))
        self.frame.setParameter('channel.color', anari.DATA_TYPE, anari.UFIXED8_RGBA_SRGB)
        try:
            self.frame.setParameter('channel.objectId', anari.DATA_TYPE, anari.UINT32)
            self._object_id_channel_enabled = True
        except Exception as exc:
            print(f"ANARI object-ID frame channel unavailable; picking disabled: {exc}")
        self.frame.setParameter('world', anari.WORLD, self.world)
        self.frame.setParameter('camera', anari.CAMERA, self.camera)
        self.frame.setParameter('renderer', anari.RENDERER, self.renderer)
        self.frame.commitParameters()

        self.fig = plt.figure(figsize=(self.width / 100, self.height / 100))
        self.ax = self.fig.add_axes([0.0, 0.0, render_w_frac, render_h_frac])
        self.image_display = self.ax.imshow(np.zeros((render_h, render_w, 4), dtype=np.uint8))

        self.intro_duration = 4.0
        self.intro_animation_active = bool(len(self.humanoids) > 0)
        self.character_animation_start_time = self.start_time

        if self.intro_animation_active:
            self.ax.set_title("Performing character intro... (press Space or select animation to skip)")
        else:
            self.ax.set_title("Drag to orbit, Scroll to zoom")

        self.ax.invert_yaxis()
        self.ax.axis('off')

        self.menu_buttons = []
        self.menu_button_map = {}
        if has_menu:
            self.fig.text(
                0.91, 0.96, "Animations",
                ha='center', va='center', fontsize=10, fontweight='bold',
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
        self._ani = FuncAnimation(
            self.fig, self._update_frame, cache_frame_data=False, interval=16, blit=False
        )
        try:
            plt.show()
        finally:
            self.close()

    def close(self):
        if getattr(self, '_ani', None) is not None:
            try:
                if self._ani.event_source is not None:
                    self._ani.event_source.stop()
            except Exception:
                pass
            self._ani = None

        if getattr(self, 'fig', None) is not None:
            try:
                if plt.fignum_exists(self.fig.number):
                    plt.close(self.fig)
            except Exception:
                pass
            self.fig = None

        self.ax = None
        self.image_display = None
        self.menu_buttons = []
        self.menu_button_map = {}
        self.static_batches = []
        self.humanoids = []
        self.joint_def_to_humanoids = {}
        self.texture_cache = {}
        self.sampler_cache = {}
        self.frame = None
        self.camera = None
        self.renderer = None
        self.bg_gradient = None
        self.world = None
        self.surface_array = None
        self.light_array = None
        self.surfaces = []
        self.lights = []

        # Collect child ANARI handles before releasing device & library
        gc.collect()
        self.device = None
        self.library = None
        gc.collect()

    def _update_frame(self, frame_num):
        current_time = time.time()
        time_since_start = current_time - self.start_time

        if self.intro_animation_active:
            if time_since_start < self.intro_duration:
                progress = time_since_start / self.intro_duration
                root_rotation_angle = progress * math.pi
            else:
                self.intro_animation_active = False
                self.character_animation_start_time = current_time
                for state in self.timer_states.values():
                    if state['active']:
                        state['start_time'] = current_time
                root_rotation_angle = math.pi
                self.ax.set_title("Drag to orbit, Scroll to zoom")
        else:
            root_rotation_angle = math.pi

        self._animate_scene(current_time, root_rotation_angle)
        self._update_camera()
        self.frame.renderFrame()
        self.frame.frameReady(anari.WAIT)
        color_data = self.frame.channelAsNdarray('channel.color')
        if color_data is not None and color_data.size:
            self.image_display.set_data(color_data)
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
        self.camera.setParameter('position', anari.FLOAT32_VEC3, tuple(float(v) for v in pos))
        self.camera.setParameter('direction', anari.FLOAT32_VEC3, tuple(float(v) for v in direction))
        self.camera.setParameter('up', anari.FLOAT32_VEC3, (0.0, 1.0, 0.0))
        self.camera.commitParameters()

    def _setup_interaction_handlers(self):
        self.fig.canvas.mpl_connect('button_press_event', self._on_press)
        self.fig.canvas.mpl_connect('button_release_event', self._on_release)
        self.fig.canvas.mpl_connect('motion_notify_event', self._on_motion)
        self.fig.canvas.mpl_connect('scroll_event', self._on_scroll)
        self.fig.canvas.mpl_connect('key_press_event', self._on_key_press)

    def _on_key_press(self, event):
        if event.key == ' ' and self.intro_animation_active:
            now = time.time()
            self.intro_animation_active = False
            self.character_animation_start_time = now
            for state in self.timer_states.values():
                if state['active']:
                    state['start_time'] = now
            self.ax.set_title("Drag to orbit, Scroll to zoom")

    def _on_press(self, event):
        if event.inaxes != self.ax:
            return
        self.last_mouse_pos = (event.x, event.y)
        self.press_mouse_pos = (event.x, event.y)
        self.cam_state.is_dragging = True

    def _on_release(self, event):
        was_dragging = self.cam_state.is_dragging
        self.cam_state.is_dragging = False
        if (was_dragging and event.inaxes == self.ax and event.button == 1
                and hasattr(self, 'press_mouse_pos')):
            dx = event.x - self.press_mouse_pos[0]
            dy = event.y - self.press_mouse_pos[1]
            # A short click selects; a mouse gesture remains camera navigation.
            if dx * dx + dy * dy <= 36:
                self._pick_at_event(event)

    def _pick_at_event(self, event):
        '''Read ANARI object-ID channel at the clicked pixel and report its X3D surface.'''
        if not self._object_id_channel_enabled or event.xdata is None or event.ydata is None:
            return
        h, w = self.image_display.get_array().shape[:2]
        x = int(np.clip(round(event.xdata), 0, w - 1))
        # ANARI frame channels use a lower-left origin; the displayed axes are
        # inverted to match that convention, so ydata already indexes bottom-up.
        y = int(np.clip(round(event.ydata), 0, h - 1))
        try:
            ids = self.frame.channelAsNdarray('channel.objectId')
            if ids is None or not np.size(ids):
                return
            object_id = int(np.asarray(ids).reshape(h, w)[y, x])
        except Exception as exc:
            self.ax.set_title(f'Picking read failed: {exc}')
            self.fig.canvas.draw_idle()
            return
        label = self.pick_id_to_label.get(object_id)
        if label:
            self.selected_pick_label = label
            self.ax.set_title(f'Selected: {label}  |  Drag to orbit, scroll to zoom')
        else:
            self.selected_pick_label = None
            self.ax.set_title('No selectable surface at this location  |  Drag to orbit, scroll to zoom')
        self.fig.canvas.draw_idle()

    def _on_motion(self, event):
        if not self.nav_enabled:
            return
        if not self.cam_state.is_dragging or event.inaxes != self.ax:
            return
        dx, dy = event.x - self.last_mouse_pos[0], event.y - self.last_mouse_pos[1]
        self.last_mouse_pos = (event.x, event.y)
        self.cam_state.azimuth -= dx * 0.01
        self.cam_state.elevation = np.clip(
            self.cam_state.elevation + dy * 0.01, -np.pi / 2 + 0.01, np.pi / 2 - 0.01
        )

    def _on_scroll(self, event):
        if not self.nav_enabled or event.inaxes != self.ax:
            return
        step = 0.9 ** float(np.clip(self.nav_speed, 0.25, 4.0))
        self.cam_state.radius = max(
            0.2, self.cam_state.radius * (step if event.button == 'up' else 1.0 / step)
        )


# --- Scene Selection & Loading Helpers ---
PRESET_SCENE_MODULES = [
    "conan_23_Aug2025",
    "eric5",
    "JoeSkinTexcoordDisplacerKickUpdate2",
    "JinHumanoidMinus1",
    "JoeDemo5JoeSkin5a",
    "JinLOA4Animated",
    "walking_man_gemini3",
    "JinScaledV2L1LOA4Markers11eJoe2Demo5SkinNoSkin3",
    "JinHumanoidMinus2",
]


def load_scene_from_target(target):
    """Loads X3D0 and scene_dir from either a .py file path or a Python module name."""
    if os.path.isfile(target):
        abs_path = os.path.abspath(target)
        scene_dir = os.path.dirname(abs_path)
        if scene_dir not in sys.path:
            sys.path.insert(0, scene_dir)
        mod_name = os.path.splitext(os.path.basename(abs_path))[0]
        spec = importlib.util.spec_from_file_location(mod_name, abs_path)
        if spec is None or spec.loader is None:
            raise ImportError(f"Unable to load module spec from '{abs_path}'.")
        scene_module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(scene_module)
        return scene_module.X3D0, scene_dir, mod_name

    mod_name = target[:-3] if target.endswith(".py") else target
    scene_module = importlib.import_module(mod_name)
    scene_dir = (
        os.path.dirname(os.path.abspath(scene_module.__file__))
        if getattr(scene_module, '__file__', None)
        else os.getcwd()
    )
    return scene_module.X3D0, scene_dir, mod_name


def select_scene_via_dialog():
    selected_target = None
    root = tk.Tk()
    root.title("Select X3D Scene")
    window_width = 430
    window_height = 500
    screen_width = root.winfo_screenwidth()
    screen_height = root.winfo_screenheight()
    center_x = int(screen_width / 2 - window_width / 2)
    center_y = int(screen_height / 2 - window_height / 2)
    root.geometry(f'{window_width}x{window_height}+{center_x}+{center_y}')

    label = tk.Label(root, text="Please choose an X3D Python scene to render:")
    label.pack(pady=10)

    def launch_target(target):
        nonlocal selected_target
        selected_target = target
        root.destroy()

    def quit_app():
        nonlocal selected_target
        selected_target = None
        root.destroy()

    def browse_file():
        path = filedialog.askopenfilename(
            parent=root,
            title="Select X3D Python Scene (.py)",
            filetypes=[("Python X3D files", "*.py"), ("All files", "*.*")],
        )
        if path:
            launch_target(path)

    for name in PRESET_SCENE_MODULES:
        btn = tk.Button(root, text=name, command=lambda n=name: launch_target(n))
        btn.pack(pady=3, padx=20, fill='x')

    tk.Frame(root, height=2, bd=1, relief=tk.SUNKEN).pack(fill='x', padx=15, pady=8)

    browse_btn = tk.Button(root, text="Browse .py Scene File...", command=browse_file)
    browse_btn.pack(pady=4, padx=20, fill='x')

    quit_btn = tk.Button(root, text="Quit", command=quit_app)
    quit_btn.pack(pady=(8, 10), padx=20, fill='x')

    root.protocol("WM_DELETE_WINDOW", quit_app)
    root.lift()
    root.focus_force()
    root.mainloop()
    return selected_target


def show_error_dialog(title, message):
    print(f"\n--- {title.upper()} ---\n{message}")
    try:
        err_root = tk.Tk()
        err_root.withdraw()
        messagebox.showerror(title, message, parent=err_root)
        err_root.destroy()
    except Exception:
        pass


if __name__ == "__main__":
    initial_target = sys.argv[1] if len(sys.argv) > 1 else None

    while True:
        chosen_target = initial_target if initial_target else select_scene_via_dialog()
        initial_target = None

        if not chosen_target:
            print("Exiting.")
            sys.exit(0)

        try:
            print(f"Loading scene from '{chosen_target}'...")
            scene_to_render, scene_dir, loaded_name = load_scene_from_target(chosen_target)
            print(f"Rendering scene '{loaded_name}' (assets dir: {scene_dir})...")
            renderer = InteractiveAnariRenderer(scene_to_render, width=1024, height=768, scene_dir=scene_dir)
            renderer.run()
        except ImportError as exc:
            show_error_dialog(
                "Import Error",
                f"Could not import the scene '{chosen_target}':\n{exc}\n\n"
                "Ensure the .py scene file exists in the current directory or use Browse.",
            )
        except AttributeError:
            show_error_dialog(
                "Scene Error",
                f"The scene '{chosen_target}' was loaded, but does not contain an object named 'X3D0'.",
            )
        except Exception as exc:
            show_error_dialog(
                "Render Error",
                f"Failed while rendering '{chosen_target}':\n{exc}",
            )

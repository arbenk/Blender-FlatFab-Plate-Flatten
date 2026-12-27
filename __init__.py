import bpy
import math
import os
import html
import re
import json
import uuid
from mathutils import Vector, Matrix
from bpy.props import (
    BoolProperty,
    EnumProperty,
    FloatProperty,
    IntProperty,
    CollectionProperty,
    PointerProperty,
    StringProperty,
)
from bpy.types import Operator, Panel, PropertyGroup
from bpy_extras.io_utils import ExportHelper, ImportHelper


# -----------------------------------------------------------------------------
# Constants / tags / units
# -----------------------------------------------------------------------------

ADDON_VERSION = (3, 0, 11)
GENERATED_TAG = "flatfab_generated"
SOURCE_TAG = "flatfab_source_object"
WIDTH_TAG = "flatfab_width_mm"
HEIGHT_TAG = "flatfab_height_mm"
SHEET_TAG = "flatfab_sheet_preview"
SHEET_OBJECT_NAME = "FLATFAB_SHEET_PREVIEW"
LOCK_TAG = "flatfab_lock_group"
PROJECTION_X_TAG = "flatfab_projection_x"
PROJECTION_Y_TAG = "flatfab_projection_y"
PROJECTION_VERSION_TAG = "flatfab_projection_version"
UV_MAP_NAME = "FlatFab_Layout"
LOCK_NAME_RE = re.compile(r"(?:^|[_\-.])(lock[0-9A-Za-z]+)(?=$|[_\-.])", re.IGNORECASE)



def mm_to_bu(scene, mm):
    """Millimeters -> Blender world units using Scene Unit Scale."""
    scale_length = scene.unit_settings.scale_length or 1.0
    return (mm / 1000.0) / scale_length


def bu_to_mm(scene, value):
    """Blender world units -> millimeters using Scene Unit Scale."""
    scale_length = scene.unit_settings.scale_length or 1.0
    return value * scale_length * 1000.0


def mm_to_pt(mm):
    return mm * 72.0 / 25.4


def clean_name(name):
    """Filename-safe-ish name while preserving Unicode where the OS supports it."""
    forbidden = '<>:"/\\|?*\0'
    result = "".join("_" if ch in forbidden else ch for ch in name).strip()
    return result or "flatfab_layout"


# -----------------------------------------------------------------------------
# Geometry analysis / flattening
# -----------------------------------------------------------------------------


def polygon_world_data(mesh, matrix_world):
    world_verts = [matrix_world @ v.co for v in mesh.vertices]
    face_data = []

    for poly in mesh.polygons:
        pts = [world_verts[i] for i in poly.vertices]
        if len(pts) < 3:
            continue

        area_vec = Vector((0.0, 0.0, 0.0))
        for i, p in enumerate(pts):
            q = pts[(i + 1) % len(pts)]
            area_vec += p.cross(q)
        area_vec *= 0.5

        area = area_vec.length
        if area <= 1.0e-12:
            continue

        face_data.append(
            {
                "poly": poly,
                "verts": pts,
                "normal": area_vec.normalized(),
                "area": area,
            }
        )

    return world_verts, face_data


def find_dominant_axis(face_data, angle_tol_deg):
    """Cluster face normals ignoring sign and return the largest-area direction."""
    cos_tol = math.cos(math.radians(angle_tol_deg))
    clusters = []

    for fd in sorted(face_data, key=lambda item: item["area"], reverse=True):
        n = fd["normal"]
        area = fd["area"]
        matched = None

        for cluster in clusters:
            if abs(n.dot(cluster["axis"])) >= cos_tol:
                matched = cluster
                break

        if matched is None:
            clusters.append(
                {
                    "axis": n.copy(),
                    "sum_vec": n * area,
                    "area": area,
                }
            )
            continue

        aligned = n if n.dot(matched["axis"]) >= 0.0 else -n
        matched["sum_vec"] += aligned * area
        matched["area"] += area
        if matched["sum_vec"].length > 1.0e-12:
            matched["axis"] = matched["sum_vec"].normalized()

    if not clusters:
        return None

    return max(clusters, key=lambda c: c["area"])["axis"].normalized()


def axis_from_mode(obj, face_data, mode, angle_tol_deg):
    if mode == "AUTO":
        return find_dominant_axis(face_data, angle_tol_deg)

    local_axis = {
        "LOCAL_X": Vector((1.0, 0.0, 0.0)),
        "LOCAL_Y": Vector((0.0, 1.0, 0.0)),
        "LOCAL_Z": Vector((0.0, 0.0, 1.0)),
    }[mode]

    normal_matrix = obj.matrix_world.to_3x3().inverted_safe().transposed()
    axis = normal_matrix @ local_axis
    if axis.length <= 1.0e-12:
        return None
    return axis.normalized()


def choose_surface_faces(face_data, world_verts, axis, angle_tol_deg, plane_tol):
    """Pick the more complete of the two extreme plate faces."""
    cos_tol = math.cos(math.radians(angle_tol_deg))
    projections = [co.dot(axis) for co in world_verts]
    if not projections:
        return []

    min_d = min(projections)
    max_d = max(projections)
    side_min = []
    side_max = []

    for fd in face_data:
        if abs(fd["normal"].dot(axis)) < cos_tol:
            continue

        ds = [p.dot(axis) for p in fd["verts"]]
        if max(abs(d - min_d) for d in ds) <= plane_tol:
            side_min.append(fd)
        if max(abs(d - max_d) for d in ds) <= plane_tol:
            side_max.append(fd)

    area_min = sum(fd["area"] for fd in side_min)
    area_max = sum(fd["area"] for fd in side_max)
    return side_max if area_max >= area_min else side_min


def make_in_plane_basis(obj, axis):
    """Use object local axes where possible so flattened orientation is stable."""
    mw3 = obj.matrix_world.to_3x3()
    candidates = [
        mw3 @ Vector((1.0, 0.0, 0.0)),
        mw3 @ Vector((0.0, 1.0, 0.0)),
        mw3 @ Vector((0.0, 0.0, 1.0)),
    ]

    best = None
    best_len = -1.0
    for candidate in candidates:
        projected = candidate - axis * candidate.dot(axis)
        length = projected.length
        if length > best_len:
            best = projected
            best_len = length

    if best is None or best.length < 1.0e-10:
        helper = Vector((1.0, 0.0, 0.0))
        if abs(axis.dot(helper)) > 0.9:
            helper = Vector((0.0, 1.0, 0.0))
        best = helper - axis * helper.dot(axis)

    u = best.normalized()
    v = axis.cross(u).normalized()
    return u, v


def boundary_edges_from_faces(surface_faces):
    """Remove coplanar internal edges and keep outer/hole/slot boundaries."""
    edge_counts = {}

    for fd in surface_faces:
        vertices = list(fd["poly"].vertices)
        count = len(vertices)
        for i in range(count):
            a = vertices[i]
            b = vertices[(i + 1) % count]
            key = (a, b) if a < b else (b, a)
            edge_counts[key] = edge_counts.get(key, 0) + 1

    return [edge for edge, count in edge_counts.items() if count == 1]


def normalize_2d(coords):
    min_x = min(p.x for p in coords)
    min_y = min(p.y for p in coords)
    return [Vector((p.x - min_x, p.y - min_y, 0.0)) for p in coords]


def rotate_long_side_horizontal(coords):
    width = max(p.x for p in coords) - min(p.x for p in coords)
    height = max(p.y for p in coords) - min(p.y for p in coords)

    if height <= width:
        return coords

    rotated = [Vector((p.y, -p.x, 0.0)) for p in coords]
    return normalize_2d(rotated)


def mesh_for_object(obj, depsgraph, use_modifiers):
    """Return (mesh, matrix_world, should_remove_mesh)."""
    if use_modifiers:
        eval_obj = obj.evaluated_get(depsgraph)
        mesh = bpy.data.meshes.new_from_object(eval_obj, depsgraph=depsgraph)
        return mesh, eval_obj.matrix_world.copy(), True

    return obj.data, obj.matrix_world.copy(), False


def build_flat_projection_geometry(obj, depsgraph, scene, settings):
    """Build the exact local 2D geometry and affine source->flat projection used by flattening."""
    mesh, matrix_world, remove_mesh = mesh_for_object(
        obj, depsgraph, settings.use_modifiers
    )

    try:
        world_verts, face_data = polygon_world_data(mesh, matrix_world)
        if not face_data:
            raise RuntimeError("没有可用的面")

        axis = axis_from_mode(
            obj,
            face_data,
            settings.projection_mode,
            settings.angle_tolerance,
        )
        if axis is None:
            raise RuntimeError("无法识别板件主平面")

        surface_faces = choose_surface_faces(
            face_data,
            world_verts,
            axis,
            settings.angle_tolerance,
            mm_to_bu(scene, settings.plane_tolerance_mm),
        )
        if not surface_faces:
            raise RuntimeError(
                "找不到完整板面；可提高‘平面距离容差’，或改用 Local X/Y/Z 投影"
            )

        boundary_edges = boundary_edges_from_faces(surface_faces)
        if not boundary_edges:
            raise RuntimeError("没有检测到可用边界")

        u, v = make_in_plane_basis(obj, axis)
        used_indices = sorted({idx for edge in boundary_edges for idx in edge})
        index_map = {old: new for new, old in enumerate(used_indices)}

        raw_u = {old_i: world_verts[old_i].dot(u) for old_i in used_indices}
        raw_v = {old_i: world_verts[old_i].dot(v) for old_i in used_indices}
        min_u = min(raw_u.values())
        min_v = min(raw_v.values())
        max_u = max(raw_u.values())
        max_v = max(raw_v.values())
        width_before = max_u - min_u
        height_before = max_v - min_v
        rotate_90 = obj.get("ff_stock_rotate",True) and settings.long_side_horizontal and height_before > width_before

        coords = []
        for old_i in used_indices:
            x = raw_u[old_i] - min_u
            y = raw_v[old_i] - min_v
            if rotate_90:
                coords.append(Vector((y, width_before - x, 0.0)))
            else:
                coords.append(Vector((x, y, 0.0)))

        edges = [(index_map[a], index_map[b]) for a, b in boundary_edges]

        # Store an affine mapping from the source object's local vertex coordinates
        # directly into the generated flat object's local XY. This makes later UV
        # updates independent of source-object transforms and exactly follows the
        # same orientation chosen when the flat outline was created.
        local_u = matrix_world.to_3x3().transposed() @ u
        local_v = matrix_world.to_3x3().transposed() @ v
        offset_u = matrix_world.translation.dot(u) - min_u
        offset_v = matrix_world.translation.dot(v) - min_v

        if rotate_90:
            row_x = (local_v.x, local_v.y, local_v.z, offset_v)
            row_y = (-local_u.x, -local_u.y, -local_u.z, width_before - offset_u)
        else:
            row_x = (local_u.x, local_u.y, local_u.z, offset_u)
            row_y = (local_v.x, local_v.y, local_v.z, offset_v)

        width = max(p.x for p in coords) - min(p.x for p in coords)
        height = max(p.y for p in coords) - min(p.y for p in coords)
        return {
            "coords": coords,
            "edges": edges,
            "row_x": row_x,
            "row_y": row_y,
            "width": width,
            "height": height,
        }
    finally:
        if remove_mesh:
            bpy.data.meshes.remove(mesh)


def store_projection_metadata(flat_obj, projection):
    flat_obj[PROJECTION_X_TAG] = list(projection["row_x"])
    flat_obj[PROJECTION_Y_TAG] = list(projection["row_y"])
    flat_obj[PROJECTION_VERSION_TAG] = 1


def projection_rows_from_flat(flat_obj):
    try:
        row_x = tuple(float(v) for v in flat_obj[PROJECTION_X_TAG])
        row_y = tuple(float(v) for v in flat_obj[PROJECTION_Y_TAG])
    except Exception:
        return None
    if len(row_x) != 4 or len(row_y) != 4:
        return None
    return row_x, row_y


def flatten_object(obj, depsgraph, target_collection, scene, settings):
    projection = build_flat_projection_geometry(obj, depsgraph, scene, settings)
    coords = projection["coords"]
    edges = projection["edges"]

    mesh_name = f"{settings.prefix}{obj.name}_MESH"
    object_name = f"{settings.prefix}{obj.name}"
    new_mesh = bpy.data.meshes.new(mesh_name)
    new_mesh.from_pydata(coords, edges, [])
    # Collapse coincident vertices left by intersecting Boolean cutters.
    import bmesh
    bm = bmesh.new()
    try:
        bm.from_mesh(new_mesh)
        bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=mm_to_bu(scene, 0.0001))
        bm.to_mesh(new_mesh)
    finally:
        bm.free()
    new_mesh.update()

    new_obj = bpy.data.objects.new(object_name, new_mesh)
    target_collection.objects.link(new_obj)

    new_obj[GENERATED_TAG] = True
    new_obj[SOURCE_TAG] = obj.name
    new_obj["ff_original"] = obj
    new_obj["ff_bound"] = True
    new_obj["ff_outline"] = _mesh_stamp(new_mesh)
    new_obj["ff_state"] = _cut_state(obj, scene, settings)
    new_obj[WIDTH_TAG] = round(bu_to_mm(scene, projection["width"]), 4)
    new_obj[HEIGHT_TAG] = round(bu_to_mm(scene, projection["height"]), 4)
    new_obj["flatfab_version"] = ".".join(map(str, ADDON_VERSION))
    store_projection_metadata(new_obj, projection)
    new_obj.display_type = "WIRE"

    return new_obj, projection["width"], projection["height"]


# -----------------------------------------------------------------------------
# Parametric plate joints
# -----------------------------------------------------------------------------

JOINT_HELPER_TAG = "flatfab_joint_helper"
JOINT_ID_TAG = "flatfab_joint_id"
JOINT_TARGET_TAG = "flatfab_joint_target"
JOINT_OPERATION_TAG = "flatfab_joint_operation"
JOINT_HELPER_COLLECTION = "FLATFAB_JOINT_HELPERS"
JOINT_MOD_PREFIX = "FFJ_"


def _cross2(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _poly_area2(poly):
    total = 0.0
    for i, p in enumerate(poly):
        q = poly[(i + 1) % len(poly)]
        total += p[0] * q[1] - q[0] * p[1]
    return total * 0.5


def _point_in_poly2(point, poly):
    x, y = point
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)):
            denom = (yj - yi) if abs(yj - yi) > 1.0e-15 else 1.0e-15
            x_hit = (xj - xi) * (y - yi) / denom + xi
            if x < x_hit:
                inside = not inside
        j = i
    return inside


def _boundary_loops(boundary_edges):
    adjacency = {}
    unused = set()
    for a, b in boundary_edges:
        key = (a, b) if a < b else (b, a)
        unused.add(key)
        adjacency.setdefault(a, []).append(b)
        adjacency.setdefault(b, []).append(a)

    loops = []
    while unused:
        a, b = next(iter(unused))
        start = a
        prev = None
        cur = a
        loop = [cur]
        while True:
            candidates = []
            for nb in adjacency.get(cur, []):
                key = (cur, nb) if cur < nb else (nb, cur)
                if key in unused:
                    candidates.append(nb)
            if not candidates:
                break
            if prev is not None and len(candidates) > 1 and prev in candidates:
                candidates.remove(prev)
            nxt = candidates[0]
            key = (cur, nxt) if cur < nxt else (nxt, cur)
            unused.remove(key)
            prev, cur = cur, nxt
            if cur == start:
                break
            loop.append(cur)
        if len(loop) >= 3:
            loops.append(loop)
    return loops


def _solidify_info(obj, axis):
    for mod in obj.modifiers:
        if mod.type != "SOLIDIFY" or not mod.show_viewport:
            continue
        try:
            local_n = (obj.matrix_world.to_3x3().transposed() @ axis).normalized()
            scale = (obj.matrix_world.to_3x3() @ local_n).length
            signed_thickness = float(mod.thickness) * scale
            return abs(signed_thickness), signed_thickness * float(mod.offset) * 0.5
        except Exception:
            continue
    return None


def joint_plate_frame(obj, scene, settings):
    """Stable manufacturing frame from the source mesh, before FlatFab booleans.

    Keeps *all* planar boundary loops.  The largest loop is still used as the
    primary outside boundary for edge-contact discovery, while all loops are
    retained for even/odd polygon clipping (concave outlines, holes and
    disjoint islands).
    """
    if obj.type != "MESH" or not obj.data.vertices or not obj.data.polygons:
        raise RuntimeError(f"{obj.name} 不是可识别的板材 Mesh")

    world_verts, face_data = polygon_world_data(obj.data, obj.matrix_world)
    axis = axis_from_mode(obj, face_data, settings.projection_mode, settings.angle_tolerance)
    if axis is None:
        raise RuntimeError(f"{obj.name} 无法识别板材法线")

    projections = [p.dot(axis) for p in world_verts]
    pmin, pmax = min(projections), max(projections)
    surface_faces = choose_surface_faces(
        face_data,
        world_verts,
        axis,
        settings.angle_tolerance,
        mm_to_bu(scene, settings.plane_tolerance_mm),
    )
    if not surface_faces:
        surface_faces = [fd for fd in face_data if abs(fd["normal"].dot(axis)) > 0.9]
    boundary = boundary_edges_from_faces(surface_faces)
    if not boundary:
        raise RuntimeError(f"{obj.name} 找不到板材外边界")

    u, v = make_in_plane_basis(obj, axis)
    loops = _boundary_loops(boundary)
    if not loops:
        raise RuntimeError(f"{obj.name} 找不到闭合板材边界")

    loop_worlds = []
    loop_polys = []
    loop_areas = []
    for indices in loops:
        pts_world = [world_verts[i].copy() for i in indices]
        pts_2d = [(p.dot(u), p.dot(v)) for p in pts_world]
        if len(pts_2d) < 3:
            continue
        loop_worlds.append(pts_world)
        loop_polys.append(pts_2d)
        loop_areas.append(abs(_poly_area2(pts_2d)))

    if not loop_polys:
        raise RuntimeError(f"{obj.name} 找不到有效板材边界")

    outer_index = max(range(len(loop_polys)), key=lambda i: loop_areas[i])
    outer_world = loop_worlds[outer_index]
    outer_2d = loop_polys[outer_index]
    centroid = sum(outer_world, Vector((0.0, 0.0, 0.0))) / len(outer_world)

    base_d = sum(p.dot(axis) for p in outer_world) / len(outer_world)
    solidify = _solidify_info(obj, axis)
    if solidify is not None and (pmax - pmin) <= mm_to_bu(scene, 0.01):
        thickness, center_shift = solidify
        center_d = base_d + center_shift
    else:
        thickness = max(0.0, pmax - pmin)
        center_d = (pmin + pmax) * 0.5

    if thickness <= mm_to_bu(scene, 0.001):
        raise RuntimeError(f"{obj.name} 没有可识别板厚；请先添加/启用实体化修改器")

    return {
        "obj": obj,
        "n": axis.normalized(),
        "u": u.normalized(),
        "v": v.normalized(),
        "outer_world": outer_world,
        "outer_2d": outer_2d,
        "loops_world": loop_worlds,
        "loops_2d": loop_polys,
        "loop_areas": loop_areas,
        "outer_index": outer_index,
        "area_2d": max(loop_areas) if loop_areas else 0.0,
        "centroid": centroid,
        "center_d": center_d,
        "thickness": thickness,
        "surface_ds": (center_d - thickness * 0.5, center_d + thickness * 0.5),
    }

def _project_point_to_frame_2d(frame, point):
    return (point.dot(frame["u"]), point.dot(frame["v"]))


def _project_point_to_plane(point, normal, d):
    return point + normal * (d - point.dot(normal))

def _frame_contains_2d(frame, point):
    """Even/odd containment across every boundary loop.

    This is intentionally loop-orientation independent, so it works for holes,
    concave outlines and multiple disconnected planar islands produced by the
    source mesh.
    """
    loops = frame.get("loops_2d") or [frame["outer_2d"]]
    inside = False
    for poly in loops:
        if len(poly) >= 3 and _point_in_poly2(point, poly):
            inside = not inside
    return inside


def _distance_point_segment2(point, a, b):
    px, py = point
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1.0e-20:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / denom
    t = max(0.0, min(1.0, t))
    qx, qy = ax + dx * t, ay + dy * t
    return math.hypot(px - qx, py - qy)


def _frame_boundary_clearance_2d(frame, point):
    loops = frame.get("loops_2d") or [frame["outer_2d"]]
    best = None
    for poly in loops:
        for i, a in enumerate(poly):
            b = poly[(i + 1) % len(poly)]
            d = _distance_point_segment2(point, a, b)
            if best is None or d < best:
                best = d
    return best if best is not None else 0.0


def _merge_intervals(intervals, eps=1.0e-8):
    if not intervals:
        return []
    items = sorted((min(a, b), max(a, b)) for a, b in intervals if abs(b - a) > eps)
    if not items:
        return []
    merged = [list(items[0])]
    for lo, hi in items[1:]:
        if lo <= merged[-1][1] + eps:
            merged[-1][1] = max(merged[-1][1], hi)
        else:
            merged.append([lo, hi])
    return [(a, b) for a, b in merged]


def _line_plane_intersection(n1, d1, n2, d2):
    direction = n1.cross(n2)
    denom = direction.length_squared
    if denom <= 1.0e-16:
        return None, None
    point = (d1 * n2.cross(direction) + d2 * direction.cross(n1)) / denom
    return point, direction.normalized()


def _line_segments_inside_frame(frame, point, direction, include_boundary=False):
    """Clip an infinite 3D line against a planar plate using all polygon loops.

    The return value can contain multiple disjoint intervals.  Midpoint
    even/odd testing removes hole intervals and preserves concave/disconnected
    regions without any external geometry dependency.
    """
    p = _project_point_to_frame_2d(frame, point)
    d = (direction.dot(frame["u"]), direction.dot(frame["v"]))
    dlen2 = d[0] * d[0] + d[1] * d[1]
    if dlen2 <= 1.0e-16:
        return []

    loops = frame.get("loops_2d") or [frame["outer_2d"]]
    hits = []
    for poly in loops:
        for i, a in enumerate(poly):
            b = poly[(i + 1) % len(poly)]
            e = (b[0] - a[0], b[1] - a[1])
            den = _cross2(d, e)
            ap = (a[0] - p[0], a[1] - p[1])
            if abs(den) <= 1.0e-12:
                continue
            t = _cross2(ap, e) / den
            edge_t = _cross2(ap, d) / den
            if -1.0e-8 <= edge_t <= 1.0 + 1.0e-8:
                hits.append(t)

    if len(hits) < 2:
        return []
    hits.sort()
    unique = []
    for value in hits:
        if not unique or abs(value - unique[-1]) > 1.0e-7:
            unique.append(value)

    segments = []
    for a, b in zip(unique, unique[1:]):
        if b - a <= 1.0e-8:
            continue
        mid = (a + b) * 0.5
        test = (p[0] + d[0] * mid, p[1] + d[1] * mid)
        on_boundary = include_boundary and _frame_boundary_clearance_2d(frame, test) <= 1.0e-7
        if _frame_contains_2d(frame, test) or on_boundary:
            segments.append((a, b))
    return _merge_intervals(segments)

def _common_line_segments(frame_a, frame_b):
    """Return every disjoint overlap interval of the two plate center planes."""
    point, direction = _line_plane_intersection(
        frame_a["n"], frame_a["center_d"], frame_b["n"], frame_b["center_d"]
    )
    if point is None:
        return None
    seg_a = _line_segments_inside_frame(frame_a, point, direction)
    seg_b = _line_segments_inside_frame(frame_b, point, direction)
    overlaps = []
    for a0, a1 in seg_a:
        for b0, b1 in seg_b:
            lo, hi = max(a0, b0), min(a1, b1)
            if hi - lo > 1.0e-8:
                overlaps.append((lo, hi))
    overlaps = _merge_intervals(overlaps)
    if not overlaps:
        return None
    return {
        "origin": point,
        "direction": direction,
        "overlaps": overlaps,
        "segments_a": seg_a,
        "segments_b": seg_b,
    }


def _common_line_segment(frame_a, frame_b):
    """Compatibility wrapper returning the longest common interval."""
    common = _common_line_segments(frame_a, frame_b)
    if common is None:
        return None
    lo, hi = max(common["overlaps"], key=lambda pair: pair[1] - pair[0])
    result = dict(common)
    result.update({
        "start_t": lo,
        "end_t": hi,
        "start": common["origin"] + common["direction"] * lo,
        "end": common["origin"] + common["direction"] * hi,
    })
    return result


def _mapped_line_intervals(frame, point, direction, common_origin, common_direction):
    """Clip a parallel line and express its intervals on the common-line axis."""
    mapped = []
    for lo, hi in _line_segments_inside_frame(frame, point, direction):
        p0 = point + direction * lo
        p1 = point + direction * hi
        t0 = (p0 - common_origin).dot(common_direction)
        t1 = (p1 - common_origin).dot(common_direction)
        mapped.append((min(t0, t1), max(t0, t1)))
    return _merge_intervals(mapped)


def _solid_surface_extent(source_frame, receiver_frame, common, lo, hi):
    """Use the longer intersection across the receiver's two solid surfaces.

    A penetrating plate tilted inside its own plane can intersect the top and
    bottom of a thick receiver at different endpoint positions.  A cutter
    based only on the receiver center plane then leaves a triangular corner.
    Intersect the source center plane with both real receiver surfaces, clip
    against both outlines, and return their full shared t extent.
    """
    origin = common["origin"]
    axis = common["direction"].normalized()
    candidates = [(lo, hi)]
    eps = 1.0e-7
    for surface_d in receiver_frame["surface_ds"]:
        point, direction = _line_plane_intersection(
            source_frame["n"], source_frame["center_d"],
            receiver_frame["n"], surface_d,
        )
        if point is None:
            continue
        src = _mapped_line_intervals(source_frame, point, direction, origin, axis)
        dst = _mapped_line_intervals(receiver_frame, point, direction, origin, axis)
        for a0, a1 in src:
            for b0, b1 in dst:
                x0, x1 = max(a0, b0), min(a1, b1)
                if x1 - x0 <= eps:
                    continue
                # Keep the surface interval belonging to this center overlap;
                # do not bridge holes or unrelated disconnected islands.
                if x1 >= lo - eps and x0 <= hi + eps:
                    candidates.append((x0, x1))
    return min(a for a, _b in candidates), max(b for _a, b in candidates)

def _edge_face_contact(frame_a, frame_b, scene, settings, allow_boundary=False):
    """Find an edge of A that lies on an actual solid surface of B.

    Contact length is clipped against B's full polygon set rather than a BBox
    projection.  This fixes face-sheet + Solidify workflows and naturally
    supports concave receivers and holes.
    """
    n_a, n_b = frame_a["n"], frame_b["n"]
    dot = abs(n_a.dot(n_b))
    max_dot = math.sin(math.radians(settings.joint_angle_tolerance_deg))
    if dot > max_dot:
        raise RuntimeError("边插要求两块板材板面近似垂直")

    expected_line = n_a.cross(n_b)
    if expected_line.length <= 1.0e-10:
        raise RuntimeError("两块板材没有稳定交线")
    expected_line.normalize()
    tol = mm_to_bu(scene, settings.joint_detect_tolerance_mm)
    best = None
    outer = frame_a["outer_world"]

    for i, p in enumerate(outer):
        q = outer[(i + 1) % len(outer)]
        edge = q - p
        length = edge.length
        if length <= 1.0e-10:
            continue
        ed = edge / length
        parallel = abs(ed.dot(expected_line))
        if parallel < math.cos(math.radians(settings.joint_angle_tolerance_deg)):
            continue

        for surface_d in frame_b["surface_ds"]:
            dp = abs(p.dot(n_b) - surface_d)
            dq = abs(q.dot(n_b) - surface_d)
            dist = max(dp, dq)
            if dist > max(tol * 2.0, 1.0e-7):
                continue

            # Clip the projected A edge against B's face polygon(s).  t is in
            # Blender units because ed is normalized.
            projected_p = _project_point_to_plane(p, n_b, frame_b["center_d"])
            # An edge coincident with the receiver outline is a valid open
            # edge-insert when enabled: the DIFFERENCE helper then straddles
            # the outline and creates a slot open to the sheet boundary.
            clipped = _line_segments_inside_frame(
                frame_b, projected_p, ed, include_boundary=allow_boundary
            )
            for c0, c1 in clipped:
                lo, hi = max(0.0, c0), min(length, c1)
                if hi - lo <= 1.0e-8:
                    continue
                start = p + ed * lo
                end = p + ed * hi
                mid = (start + end) * 0.5
                mid2 = _project_point_to_frame_2d(
                    frame_b, _project_point_to_plane(mid, n_b, frame_b["center_d"])
                )
                clearance = _frame_boundary_clearance_2d(frame_b, mid2)
                inward_sign = 1.0 if frame_b["center_d"] >= surface_d else -1.0
                candidate = {
                    "score": (dist, -clearance, -(hi - lo)),
                    "distance": dist,
                    "clearance": clearance,
                    "start": start,
                    "end": end,
                    "direction": ed,
                    "into_b": n_b * inward_sign,
                    "surface_d": surface_d,
                }
                if best is None or candidate["score"] < best["score"]:
                    best = candidate

    if best is None or best["distance"] > tol:
        distance_mm = bu_to_mm(scene, best["distance"]) if best else None
        suffix = f"（最近 {distance_mm:.3f} mm）" if distance_mm is not None else ""
        raise RuntimeError(f"找不到边贴面关系，请把其中一块板的实体边贴到另一块板的实体表面{suffix}")
    return best


def _try_edge_face_contact(frame_a, frame_b, scene, settings, allow_boundary=False):
    try:
        return _edge_face_contact(frame_a, frame_b, scene, settings, allow_boundary)
    except Exception:
        return None


def _resolve_edge_insert_roles(obj_a, obj_b, frame_a, frame_b, scene, settings, allow_boundary=False):
    """Automatically decide edge/tooth plate versus face/slot plate."""
    ab = _try_edge_face_contact(frame_a, frame_b, scene, settings, allow_boundary)
    ba = _try_edge_face_contact(frame_b, frame_a, scene, settings, allow_boundary)
    if ab is None and ba is None:
        raise RuntimeError("自动识别失败：没有找到‘板边 → 另一板面’的贴合关系")
    if ab is not None and ba is None:
        return obj_a, obj_b, frame_a, frame_b, ab
    if ba is not None and ab is None:
        return obj_b, obj_a, frame_b, frame_a, ba

    # At a true T-joint the receiver-face contact is normally farther from the
    # receiver boundary.  Edge-edge corner contacts have near-zero clearance
    # in both directions and are better handled by 边连接.
    key_ab = (ab["distance"], -ab["clearance"], -(ab["end"] - ab["start"]).length)
    key_ba = (ba["distance"], -ba["clearance"], -(ba["end"] - ba["start"]).length)
    chosen = (obj_a, obj_b, frame_a, frame_b, ab) if key_ab <= key_ba else (obj_b, obj_a, frame_b, frame_a, ba)
    other = ba if chosen[0] is obj_a else ab
    if (not allow_boundary
            and chosen[4]["clearance"] <= mm_to_bu(scene, settings.joint_detect_tolerance_mm) * 0.25
            and other["clearance"] <= mm_to_bu(scene, settings.joint_detect_tolerance_mm) * 0.25):
        raise RuntimeError("检测结果更像边-边贴合；边插只处理‘边插面’，请改用边连接或调整装配位置")
    return chosen

def _coplanar_edge_contact(frame_a, frame_b, scene, settings):
    normal_dot = abs(frame_a["n"].dot(frame_b["n"]))
    if normal_dot < math.cos(math.radians(settings.joint_angle_tolerance_deg)):
        raise RuntimeError("边连接要求 A/B 板面共面或近似共面")
    center_b = _project_point_to_plane(frame_b["centroid"], frame_b["n"], frame_b["center_d"])
    plane_gap = abs(center_b.dot(frame_a["n"]) - frame_a["center_d"])
    tol = mm_to_bu(scene, settings.joint_detect_tolerance_mm)
    if plane_gap > tol:
        raise RuntimeError(f"A/B 中心板面不共面，距离约 {bu_to_mm(scene, plane_gap):.3f} mm")

    best = None
    pa = frame_a["outer_world"]
    pb = frame_b["outer_world"]
    for i, a0 in enumerate(pa):
        a1 = pa[(i + 1) % len(pa)]
        da = a1 - a0
        if da.length <= 1.0e-10:
            continue
        d = da.normalized()
        for j, b0 in enumerate(pb):
            b1 = pb[(j + 1) % len(pb)]
            db = b1 - b0
            if db.length <= 1.0e-10:
                continue
            if abs(d.dot(db.normalized())) < math.cos(math.radians(settings.joint_angle_tolerance_deg)):
                continue
            at = sorted((a0.dot(d), a1.dot(d)))
            bt = sorted((b0.dot(d), b1.dot(d)))
            lo, hi = max(at[0], bt[0]), min(at[1], bt[1])
            if hi - lo <= 1.0e-8:
                continue
            amid = a0 + d * (((lo + hi) * 0.5) - a0.dot(d))
            bmid = b0 + d * (((lo + hi) * 0.5) - b0.dot(d))
            lateral = bmid - amid
            lateral -= d * lateral.dot(d)
            gap = lateral.length
            if best is None or gap < best["gap"]:
                baseline_mid = (amid + bmid) * 0.5
                start = baseline_mid + d * (lo - baseline_mid.dot(d))
                end = baseline_mid + d * (hi - baseline_mid.dot(d))
                toward_b = frame_b["centroid"] - frame_a["centroid"]
                toward_b -= d * toward_b.dot(d)
                toward_b -= frame_a["n"] * toward_b.dot(frame_a["n"])
                if toward_b.length <= 1.0e-10:
                    toward_b = lateral
                if toward_b.length <= 1.0e-10:
                    toward_b = frame_a["n"].cross(d)
                best = {
                    "gap": gap,
                    "start": start,
                    "end": end,
                    "direction": d if (end - start).dot(d) >= 0 else -d,
                    "out_a": toward_b.normalized(),
                }
    if best is None or best["gap"] > tol:
        gap_mm = bu_to_mm(scene, best["gap"]) if best else None
        suffix = f"（最近边距 {gap_mm:.3f} mm）" if gap_mm is not None else ""
        raise RuntimeError(f"找不到 A/B 共面的贴合边{suffix}")
    return best


def _perpendicular_edge_contact(frame_a, frame_b, scene, settings):
    """Find the longest coincident boundary interval of two perpendicular plates."""
    dot = abs(frame_a["n"].dot(frame_b["n"]))
    if dot > math.sin(math.radians(settings.joint_angle_tolerance_deg)):
        raise RuntimeError("h 扣插要求两块板材板面近似垂直")

    tol = mm_to_bu(scene, settings.joint_detect_tolerance_mm)
    parallel_limit = math.cos(math.radians(settings.joint_angle_tolerance_deg))
    best = None
    for i, a0 in enumerate(frame_a["outer_world"]):
        a1 = frame_a["outer_world"][(i + 1) % len(frame_a["outer_world"])]
        da = a1 - a0
        if da.length <= 1.0e-10:
            continue
        d = da.normalized()
        for j, b0 in enumerate(frame_b["outer_world"]):
            b1 = frame_b["outer_world"][(j + 1) % len(frame_b["outer_world"])]
            db = b1 - b0
            if db.length <= 1.0e-10 or abs(d.dot(db.normalized())) < parallel_limit:
                continue

            # Match the actual thickness intervals, not just the source
            # faces. A solid mesh may expose the opposite face of a corner.
            gaps=[]
            for edge,other in ((a0,frame_b),(b0,frame_a)):
                gaps.append(max(0.0,abs(edge.dot(other["n"])-other["center_d"])-other["thickness"]/2))
            gap=max(gaps)
            if gap > tol:
                continue
            at = sorted((a0.dot(d), a1.dot(d)))
            bt = sorted((b0.dot(d), b1.dot(d)))
            lo, hi = max(at[0], bt[0]), min(at[1], bt[1])
            if hi - lo <= 1.0e-8:
                continue
            line_mid = (a0 + b0) * 0.5
            start = line_mid + d * (lo - line_mid.dot(d))
            end = line_mid + d * (hi - line_mid.dot(d))
            score = (round(bu_to_mm(scene,gap),4), -(hi - lo))
            if best is None or score < best["score"]:
                best = {"score": score, "gap": gap, "start": start, "end": end, "edge_a":a0, "edge_b":b0,
                        "direction": d if (end - start).dot(d) >= 0.0 else -d}

    if best is None:
        raise RuntimeError("h 扣插：找不到两块垂直板材的贴合公共边")

    d = best["direction"].normalized()
    mid = (best["start"] + best["end"]) * 0.5
    # Solidify moves the mid-plane away from the contact edge. Keep the
    # extrusion vector entirely in the panel plane before normalizing it.
    out_a = mid - frame_a["centroid"]
    out_a -= frame_a["n"] * out_a.dot(frame_a["n"])
    out_a -= d * out_a.dot(d)
    out_b = mid - frame_b["centroid"]
    out_b -= frame_b["n"] * out_b.dot(frame_b["n"])
    out_b -= d * out_b.dot(d)
    if out_a.length <= 1.0e-10:
        out_a = frame_a["n"].cross(d)
    if out_b.length <= 1.0e-10:
        out_b = frame_b["n"].cross(d)
    best["out_a"] = out_a.normalized()
    best["out_b"] = out_b.normalized()
    return best


def _tooth_intervals(length, params, scene):
    mode = params.get("tooth_mode", "AVERAGE")
    if length <= 1.0e-10:
        return []
    if mode == "AVERAGE":
        if params.get("average_input", "COUNT") == "WIDTH":
            wanted = mm_to_bu(scene, max(0.001, float(params.get("tooth_width_mm", 20.0))))
            n = max(1, int(round(max(1.0, (length / wanted - 1.0) * 0.5))))
        else:
            n = max(1, int(params.get("tooth_count", 4)))
        segment = length / (2 * n + 1)
        return [(segment * (2 * i + 1), segment * (2 * i + 2)) for i in range(n)]

    if mode == "POINT":
        n = max(1, int(params.get("tooth_count", 2)))
        width = mm_to_bu(scene, max(0.001, float(params.get("tooth_width_mm", 50.0))))
        if n == 1:
            if width > length + 1.0e-9:
                raise RuntimeError(
                    f"单个点齿宽度不能超过贴合边长度；当前最多约 {bu_to_mm(scene, length):.2f} mm"
                )
            start = (length - width) * 0.5
            return [(start, start + width)]

        edge_distance = mm_to_bu(
            scene, max(0.0, float(params.get("point_edge_distance_mm", 50.0)))
        )
        internal_free = length - edge_distance * 2.0 - n * width
        gap = internal_free / (n - 1)
        if gap < -1.0e-9:
            max_width = max(0.0, (length - edge_distance * 2.0) / n)
            raise RuntimeError(
                f"点齿与边缘距离超出贴合边；当前齿宽最多约 {bu_to_mm(scene, max_width):.2f} mm，"
                "也可以减小边缘距离"
            )
        if width > gap + 1.0e-9:
            max_width = max(0.0, (length - edge_distance * 2.0) / (2 * n - 1))
            raise RuntimeError(
                f"点齿宽度不能超过齿间的内部均匀间隙；当前最多约 {bu_to_mm(scene, max_width):.2f} mm"
            )
        result = []
        cursor = edge_distance
        for _i in range(n):
            result.append((cursor, cursor + width))
            cursor += width + gap
        return result

    cursor = 0.0
    result = []
    for marker in params.get("markers", []):
        cursor += mm_to_bu(scene, max(0.0, float(marker.get("gap_mm", 0.0))))
        width = mm_to_bu(scene, max(0.001, float(marker.get("width_mm", 1.0))))
        if cursor + width > length + 1.0e-8:
            raise RuntimeError("标记齿超出贴合边长度，请缩短间距/宽度")
        result.append((cursor, cursor + width))
        cursor += width
    if not result:
        raise RuntimeError("标记齿模式至少需要一个标记")
    return result


def _joint_helper_collection(scene):
    collection = bpy.data.collections.get(JOINT_HELPER_COLLECTION)
    if collection is None:
        collection = bpy.data.collections.new(JOINT_HELPER_COLLECTION)
    if collection not in scene.collection.children_recursive:
        scene.collection.children.link(collection)
    return collection


def _make_helper_mesh(scene, joint_id, target, operation, name, verts, faces):
    collection = _joint_helper_collection(scene)
    mesh = bpy.data.meshes.new(name + "_MESH")
    mesh.from_pydata([tuple(v) for v in verts], [], faces)
    # Boolean operands must be valid closed meshes.  Blender 5.2's Exact
    # solver may merely imprint edges (without changing volume) when an
    # operand has inverted winding, so helpers are constructed outward below
    # and validated here before they enter the modifier stack.
    mesh.validate(verbose=False, clean_customdata=True)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    obj[JOINT_HELPER_TAG] = True
    obj[JOINT_ID_TAG] = joint_id
    # Geometry is constructed in world coordinates. Preserve it at bind time.
    obj.parent = target
    obj.matrix_parent_inverse = target.matrix_world.inverted()
    obj["ff_bound"] = _bound_state(obj)
    obj[JOINT_TARGET_TAG] = target.name
    obj[JOINT_OPERATION_TAG] = operation
    obj.display_type = "WIRE"
    obj.hide_render = True
    obj.hide_select = True
    try:
        obj.hide_set(True)
    except Exception:
        pass
    return obj


def _fit_allowance(scene, params):
    return mm_to_bu(scene, params.get("fit_mm", params.get("tolerance_mm", 0.2)))


def _slot_radius(scene, params):
    return mm_to_bu(scene, params.get("radius_mm", 1.5)) if params.get("round_slots") else 0.0


def _round_corners(poly, radius):
    # Convex rectangular and dovetail cutters. Adjacent arcs can share an endpoint.
    result = []
    for i, point in enumerate(poly):
        u, v = poly[i-1] - point, poly[(i+1) % len(poly)] - point
        limit = min(u.length, v.length) * 0.5
        u.normalize()
        v.normalize()
        half = u.angle(v) * 0.5
        tangent = min(limit, radius / math.tan(half))
        center = point + (u + v).normalized() * (tangent / math.cos(half))
        start = point + u * tangent - center
        end = point + v * tangent - center
        for j in range(9):
            pos = center + start.normalized().slerp(end.normalized(), j / 8) * start.length
            if not result or (pos - result[-1]).length > limit * 1e-5:
                result.append(pos)
    if (result[-1] - result[0]).length <= limit * 1e-5:
        result.pop()
    return result


def _make_box_helper(scene, joint_id, target, operation, name, center, ax, ay, az, dims, radius=0.0):
    ax, ay, az = ax.normalized(), ay.normalized(), az.normalized()
    if min(float(d) for d in dims) <= 1.0e-10:
        raise RuntimeError(f"连接辅助体尺寸无效：{name}")
    # The face indices below assume a right-handed frame.  Box dimensions are
    # symmetric about every axis, so az's sign carries no geometry; always
    # derive it from ax x ay.  Preserving an opposite az created a left-handed
    # frame with right-handed face winding and inverted every helper face.
    if abs(ax.dot(ay)) > 1.0e-5:
        raise RuntimeError(f"连接辅助体轴向不正交：{name}")
    frame_z = ax.cross(ay)
    if frame_z.length <= 1.0e-10:
        raise RuntimeError(f"连接辅助体轴向退化：{name}")
    frame_z.normalize()
    if radius:
        x, y = ax * (dims[0] / 2), ay * (dims[1] / 2)
        poly = [center-x-y, center+x-y, center+x+y, center-x+y]
        return _make_prism_helper(scene, joint_id, target, operation, name,
                                  poly, frame_z, dims[2], radius)
    az = frame_z
    hx, hy, hz = dims[0] * 0.5, dims[1] * 0.5, dims[2] * 0.5
    verts = []
    for sx, sy, sz in ((-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)):
        verts.append(center + ax * (sx * hx) + ay * (sy * hy) + az * (sz * hz))
    # Outward winding for the index layout above.  1.7.0 used the exact
    # reverse of every face, which broke DIFFERENCE booleans in Blender 5.2.
    faces = [(3,2,1,0),(5,6,7,4),(1,5,4,0),(2,6,5,1),(3,7,6,2),(7,3,0,4)]
    return _make_helper_mesh(scene, joint_id, target, operation, name, verts, faces)


def _make_prism_helper(scene, joint_id, target, operation, name, polygon, normal, thickness, radius=0.0):
    verts, faces = _prism_geometry(name, polygon, normal, thickness, radius)
    return _make_helper_mesh(scene, joint_id, target, operation, name, verts, faces)


def _prism_geometry(name, polygon, normal, thickness, radius=0.0):
    if len(polygon) < 3 or thickness <= 1.0e-10:
        raise RuntimeError(f"连接棱柱尺寸无效：{name}")
    normal = normal.normalized()
    # Normalize polygon winding so the cap/side convention below is outward
    # regardless of plate normal, selection order, or contact direction.
    polygon = list(polygon)
    if radius:
        polygon = _round_corners(polygon, radius)
    poly_n = Vector((0.0, 0.0, 0.0))
    origin = polygon[0]
    for i in range(1, len(polygon) - 1):
        poly_n += (polygon[i] - origin).cross(polygon[i + 1] - origin)
    if poly_n.length <= 1.0e-12:
        raise RuntimeError(f"连接棱柱轮廓退化：{name}")
    if poly_n.dot(normal) < 0.0:
        polygon.reverse()
    n = normal * (thickness * 0.5)
    verts = [p - n for p in polygon] + [p + n for p in polygon]
    count = len(polygon)
    faces = [tuple(range(count - 1, -1, -1)), tuple(range(count, count * 2))]
    for i in range(count):
        j = (i + 1) % count
        faces.append((i, j, count + j, count + i))
    return verts, faces


def _add_joint_boolean(target, helper, joint_id, operation, label):
    mod = target.modifiers.new(name=f"{JOINT_MOD_PREFIX}{joint_id[:8]}_{label}", type="BOOLEAN")
    mod.operation = operation
    if hasattr(mod, "solver"):
        mod.solver = "EXACT"
    mod.object = helper
    try:
        mod[JOINT_ID_TAG] = joint_id
    except Exception:
        pass
    _bevel_last(target)
    return mod


def clear_joint_geometry(joint_id):
    removed_mods = 0
    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        for mod in list(obj.modifiers):
            tagged = False
            try:
                tagged = str(mod.get(JOINT_ID_TAG, "")) == joint_id
            except Exception:
                tagged = False
            if tagged or (mod.name.startswith(JOINT_MOD_PREFIX + joint_id[:8] + "_")):
                obj.modifiers.remove(mod)
                removed_mods += 1
    removed_helpers = 0
    for obj in list(bpy.data.objects):
        if obj.get(JOINT_HELPER_TAG, False) and str(obj.get(JOINT_ID_TAG, "")) == joint_id:
            mesh = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            if mesh.users == 0:
                bpy.data.meshes.remove(mesh)
            removed_helpers += 1
    return removed_mods, removed_helpers


def _joint_epsilon(scene):
    return max(mm_to_bu(scene, 0.02), 1.0e-7)


def _key_joint(scene,settings,r,q,a,b,fa,fb):
    c = _coplanar_edge_contact(fa,fb,scene,settings)
    # The shared outline lies on a face, while the key spans the board thickness.
    mid = _project_point_to_plane((c["start"]+c["end"])/2,fa["n"],fa["center_d"])
    d,k = c["direction"].normalized(),c["out_a"].normalized()
    w,h,g = [mm_to_bu(scene,q[x]) for x in ("pin_width","pin_depth","pin_gap")]
    t = fa["thickness"]
    if abs(t-fb["thickness"])>_joint_epsilon(scene) or w*1.6+2*g>=(c["end"]-c["start"]).length:
        raise RuntimeError("插销要求等厚板，且端宽须小于公共边")
    def profile(gap):
        x,y,z = w/2+gap,h+gap,w*.8+gap
        return [mid+d*u+k*v for u,v in [(-z,-y),(z,-y),(x,0),(z,y),(-z,y),(-x,0)]]
    for obj,fr,sign in [(a,fa,-1),(b,fb,1)]:
        for pt in profile(g):
            if (pt-mid).dot(k)*sign>0 and not _frame_contains_2d(fr,(pt.dot(fr["u"]),pt.dot(fr["v"]))):
                raise RuntimeError("插销深度超过板面")
        section = [_project_point_to_plane(pt,fr["n"],fr["center_d"]) for pt in profile(g)]
        tool = _make_prism_helper(scene,r.joint_id,obj,"DIFFERENCE","FF_Key",section,fr["n"],fr["thickness"]+4*_joint_epsilon(scene))
        _add_joint_boolean(obj,tool,r.joint_id,"DIFFERENCE","KEY")
    r.extra_geometry = _prism_geometry("插销",profile(0),fa["n"],t)
    return 2,"独立双燕尾插销"


def _rail_joint(scene,settings,r,q,a,b,fa,fb):
    a,b,fa,fb,c = _resolve_edge_insert_roles(a,b,fa,fb,scene,settings,True)
    r.object_a,r.object_b = a.name,b.name
    d,k,n = c["direction"].normalized(),c["into_b"].normalized(),fa["n"]
    mid = _project_point_to_plane((c["start"]+c["end"])/2,n,fa["center_d"])
    slot = _project_point_to_plane(mid,fb["n"],fb["center_d"])
    eps = _joint_epsilon(scene)
    t,h = fa["thickness"],fb["thickness"]
    w,g = mm_to_bu(scene,q["rail_width"]),mm_to_bu(scene,q["pin_gap"])
    locking = r.joint_type in EXTRA_MODES
    travel = 0 if locking else mm_to_bu(scene,q["rail_travel"])
    depth = h+mm_to_bu(scene,q["extension_mm"])
    if locking:
        stock,height,length,tip = [mm_to_bu(scene,q[x]) for x in
            ("lock_stock","lock_height","lock_length","lock_tip")]
        depth = h+height+2*g+tip
        if stock+2*g>=w or length<=t+2*g:
            raise RuntimeError("锁孔须窄于插舌，锁片须伸出插舌两侧")
    span = w+travel+2*g
    if depth<=eps or span>=(c["end"]-c["start"]).length:
        raise RuntimeError("请检查伸出量、插舌宽及行程，槽长须小于接触边")
    for i in (-1,1):
        for j in (-1,1):
            pt = slot+d*(i*span/2)+n*(j*(t/2+g))
            if not _frame_contains_2d(fb,(pt.dot(fb["u"]),pt.dot(fb["v"]))):
                raise RuntimeError("滑槽超出接收板")
    def cut(obj,label,pos,dims,op="DIFFERENCE"):
        tool = _make_box_helper(scene,r.joint_id,obj,op,"FF_"+label,pos,d,n,k,dims)
        _add_joint_boolean(obj,tool,r.joint_id,op,label)
    cut(a,"Tongue",mid+k*((depth-eps)/2),(w,t,depth+eps),"UNION")
    cut(b,"Track",slot,(span,t+2*g,h+4*eps))
    if locking:
        cut(a,"Mortise",mid+k*(h+height/2+g),(stock+2*g,t+4*eps,height+2*g))
        half = length/2
        if r.joint_type=="LATCH":
            shoulder = -(half+t/2+g)/2
            rise = mm_to_bu(scene,q["lock_head"])
            outline = [(-half,0),(half,0),(half,height),(shoulder,height),
                       (shoulder,height+rise),(-half,height+rise)]
        else:
            slope = mm_to_bu(scene,q["lock_taper"])/length
            high = height+slope*(half-t/2)
            low = height-slope*(half+t/2)
            if low<=eps:
                raise RuntimeError("楔形高差过大")
            outline = [(-half,0),(half,0),(half,low),(-half,high)]
        poly = [mid+n*x+k*(h+g+y) for x,y in outline]
        r.extra_geometry = _prism_geometry("锁片",poly,d,stock)
        return 3,"带头可拆销" if r.joint_type=="LATCH" else "锁紧插舌与独立锁片"
    return 2,"直线滑轨"


def _generate_edge_insert(scene, settings, record, params, a, b, fa, fb):
    allow_boundary = bool(params.get(
        "allow_boundary_insert", getattr(settings, "joint_allow_boundary_insert", True)
    ))
    tooth_obj, slot_obj, tooth_frame, slot_frame, contact = _resolve_edge_insert_roles(
        a, b, fa, fb, scene, settings, allow_boundary
    )
    # Persist resolved roles so later regeneration no longer depends on which
    # object happened to be active when the record was created.
    record.object_a = tooth_obj.name
    record.object_b = slot_obj.name
    record.name = f"EDGE_INSERT:{tooth_obj.name}→{slot_obj.name}"

    direction = contact["direction"].normalized()
    start, end = contact["start"], contact["end"]
    length = (end - start).length
    intervals = _tooth_intervals(length, params, scene)
    tol = mm_to_bu(scene, float(params.get("tolerance_mm", 0.2)))
    width_only = bool(params.get("tolerance_width_only", False))
    eps = _joint_epsilon(scene)
    created = 0

    for i, (s0, s1) in enumerate(intervals, 1):
        w = s1 - s0
        center_line = start + direction * ((s0 + s1) * 0.5)
        into_slot = contact["into_b"].normalized()
        center_tooth = _project_point_to_plane(center_line, tooth_frame["n"], tooth_frame["center_d"])
        tab_depth = slot_frame["thickness"] + mm_to_bu(scene, params.get("extension_mm", 0.0))
        if tab_depth <= eps:
            raise RuntimeError("插齿内缩过多，剩余齿深必须大于加工余量")
        chamfer = mm_to_bu(scene, params.get("lead_mm", 0.0))
        name = f"FFJ_{record.joint_id[:8]}_TAB_{i:02d}"
        if chamfer:
            if chamfer >= min(w/2, tab_depth):
                raise RuntimeError(f"第 {i} 齿的导入倒角必须小于半齿宽及齿深")
            # Only the two corners at the free end change. Keep the original
            # root, engagement depth and receiver slot dimensions.
            h = w/2
            outline = [(-h,-eps), (h,-eps), (h,tab_depth-chamfer),
                       (h-chamfer,tab_depth), (chamfer-h,tab_depth), (-h,tab_depth-chamfer)]
            poly = [center_tooth + direction*x + into_slot*y for x,y in outline]
            tab = _make_prism_helper(scene, record.joint_id, tooth_obj, "UNION", name,
                                     poly, tooth_frame["n"], tooth_frame["thickness"])
        else:
            tab_center = center_tooth + into_slot * (tab_depth * 0.5 - eps * 0.5)
            tab = _make_box_helper(
                scene, record.joint_id, tooth_obj, "UNION", name,
                tab_center, direction, tooth_frame["n"], into_slot,
                (w, tooth_frame["thickness"], tab_depth + eps),
            )
        _add_joint_boolean(tooth_obj, tab, record.joint_id, "UNION", f"TAB_{i:02d}")

        slot_center = _project_point_to_plane(center_tooth, slot_frame["n"], slot_frame["center_d"])
        mate_thickness = tooth_frame["thickness"] + (0.0 if width_only else _fit_allowance(scene, params) * 2.0)
        slot = _make_box_helper(
            scene, record.joint_id, slot_obj, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_SLOT_{i:02d}",
            slot_center, direction, tooth_frame["n"], into_slot,
            (w + tol * 2.0, mate_thickness, slot_frame["thickness"] + eps * 4.0), _slot_radius(scene, params),
        )
        _add_joint_boolean(slot_obj, slot, record.joint_id, "DIFFERENCE", f"SLOT_{i:02d}")
        created += 2
    return created, f"边插 {len(intervals)} 齿 / 自动：{tooth_obj.name} 插齿 → {slot_obj.name} 插槽 / 贴合 {bu_to_mm(scene, length):.2f} mm"

def _find_containing_interval(intervals, lo, hi, eps=1.0e-8):
    for a, b in intervals:
        if a <= lo + eps and b >= hi - eps:
            return (a, b)
    return None


def _generate_cross(scene, settings, record, params, a, b, fa, fb):
    common = _common_line_segments(fa, fb)
    if common is None:
        raise RuntimeError("十字插：两块板材中心面没有有效重叠区间")
    d = common["direction"].normalized()
    sin_angle = fa["n"].cross(fb["n"]).length
    if sin_angle <= math.sin(math.radians(2.0)):
        raise RuntimeError("十字插要求两块板材明显交叉，不能近似平行")

    tol = mm_to_bu(scene, float(params.get("tolerance_mm", 0.2)))
    width_only = bool(params.get("tolerance_width_only", False))
    reverse = bool(params.get("cross_reverse", False))
    eps = _joint_epsilon(scene)
    created = 0

    q_a = fa["n"].cross(d).normalized()
    q_b = fb["n"].cross(d).normalized()
    strip_a = fb["thickness"] / sin_angle + (0.0 if width_only else _fit_allowance(scene, params) * 2.0)
    strip_b = fa["thickness"] / sin_angle + (0.0 if width_only else _fit_allowance(scene, params) * 2.0)

    for idx, (lo, hi) in enumerate(common["overlaps"], 1):
        if hi - lo <= eps:
            continue
        mid = lo + (hi - lo) * params.get("cross_ratio", 50.0) / 100.0
        halves = [(lo, mid), (mid, hi)]
        extent_for_a = _solid_surface_extent(fb, fa, common, lo, hi)
        extent_for_b = _solid_surface_extent(fa, fb, common, lo, hi)
        # Two complementary sections. Reverse
        # swaps ownership; there is intentionally no user segment count.
        for half_index, (t0, t1) in enumerate(halves):
            cut_a = (half_index == 0) ^ reverse
            extent = extent_for_a if cut_a else extent_for_b
            if half_index == 0:
                t0 = min(t0, extent[0])
            else:
                t1 = max(t1, extent[1])
            center = common["origin"] + d * ((t0 + t1) * 0.5)
            half_len = max(eps, t1 - t0)
            if cut_a:
                helper = _make_box_helper(
                    scene, record.joint_id, a, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_CROSS_A_{idx:02d}_{half_index}",
                    center, d, q_a, fa["n"],
                    (half_len + tol * 2.0, strip_a, fa["thickness"] + eps * 4.0), _slot_radius(scene, params),
                )
                _add_joint_boolean(a, helper, record.joint_id, "DIFFERENCE", f"CROSS_A_{idx:02d}_{half_index}")
            else:
                helper = _make_box_helper(
                    scene, record.joint_id, b, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_CROSS_B_{idx:02d}_{half_index}",
                    center, d, q_b, fb["n"],
                    (half_len + tol * 2.0, strip_b, fb["thickness"] + eps * 4.0), _slot_radius(scene, params),
                )
                _add_joint_boolean(b, helper, record.joint_id, "DIFFERENCE", f"CROSS_B_{idx:02d}_{half_index}")
            created += 1

        # If one plate's valid line interval is contained inside the other's,
        # it needs an entry slit through the containing plate.  Choose a side
        # from reverse, falling back to the only side with available material.
        sa = _find_containing_interval(common["segments_a"], lo, hi)
        sb = _find_containing_interval(common["segments_b"], lo, hi)
        if sa and sb:
            len_a, len_b = sa[1] - sa[0], sb[1] - sb[0]
            mover = receiver = None
            mover_frame = receiver_frame = None
            receiver_seg = None
            strip = None
            q_receiver = None
            # Entry relief is only valid when the common overlap is the *full*
            # interval of the moving plate and is contained inside the other
            # plate.  This prevents a concave outline/hole from accidentally
            # opening a long slit across unrelated overlap intervals.
            a_is_inner = abs(sa[0] - lo) <= eps and abs(sa[1] - hi) <= eps and len_a + eps < len_b
            b_is_inner = abs(sb[0] - lo) <= eps and abs(sb[1] - hi) <= eps and len_b + eps < len_a
            if a_is_inner:
                mover, receiver = a, b
                mover_frame, receiver_frame = fa, fb
                receiver_seg, strip, q_receiver = sb, strip_b, q_b
            elif b_is_inner:
                mover, receiver = b, a
                mover_frame, receiver_frame = fb, fa
                receiver_seg, strip, q_receiver = sa, strip_a, q_a

            if mover is not None:
                left = (receiver_seg[0], lo)
                right = (hi, receiver_seg[1])
                preferred = right if reverse else left
                fallback = left if reverse else right
                r0, r1 = preferred if preferred[1] - preferred[0] > eps else fallback
                if r1 - r0 > eps:
                    center = common["origin"] + d * ((r0 + r1) * 0.5)
                    helper = _make_box_helper(
                        scene, record.joint_id, receiver, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_ENTRY_{idx:02d}",
                        center, d, q_receiver, receiver_frame["n"],
                        ((r1 - r0) + tol * 2.0 + eps, strip, receiver_frame["thickness"] + eps * 4.0), _slot_radius(scene, params),
                    )
                    _add_joint_boolean(receiver, helper, record.joint_id, "DIFFERENCE", f"ENTRY_{idx:02d}")
                    created += 1

    angle = math.degrees(math.asin(max(0.0, min(1.0, sin_angle))))
    total = sum(hi - lo for lo, hi in common["overlaps"])
    return created, f"十字插 {len(common['overlaps'])} 个重叠区间 / 分割 {params.get('cross_ratio', 50):g}% / 交角 {angle:.2f}° / 总重叠 {bu_to_mm(scene, total):.2f} mm"

def _dovetail_polygon(base_center, direction, outward, width, depth, ratio):
    d = direction.normalized()
    o = outward.normalized()
    base_half = width * 0.5
    tip_half = width * (1.0 + ratio) * 0.5
    return [
        base_center - d * base_half,
        base_center + d * base_half,
        base_center + o * depth + d * tip_half,
        base_center + o * depth - d * tip_half,
    ]


def _generate_edge_connect(scene, settings, record, params, a, b, fa, fb):
    contact = _coplanar_edge_contact(fa, fb, scene, settings)
    d = contact["direction"].normalized()
    start, end = contact["start"], contact["end"]
    length = (end - start).length
    n = max(1, int(params.get("tooth_count", 4)))
    segment = length / (2 * n + 1)
    depth = mm_to_bu(scene, max(0.001, float(params.get("edge_depth_mm", 10.0))))
    tol = mm_to_bu(scene, float(params.get("tolerance_mm", 0.2)))
    width_only = bool(params.get("tolerance_width_only", False))
    wedge = bool(params.get("edge_wedge", False))
    ratio = max(0.0, min(0.45, float(params.get("edge_wedge_ratio", 0.20)))) if wedge else 0.0
    eps = _joint_epsilon(scene)
    out_a = contact["out_a"].normalized()
    created = 0

    for i in range(2 * n + 1):
        s0, s1 = segment * i, segment * (i + 1)
        center = start + d * ((s0 + s1) * 0.5)
        width = s1 - s0
        owner_a = (i % 2 == 0)
        if owner_a:
            owner, receiver = a, b
            fo, fr = fa, fb
            outward = out_a
            label = f"EDGE_A_{i:02d}"
        else:
            owner, receiver = b, a
            fo, fr = fb, fa
            outward = -out_a
            label = f"EDGE_B_{i:02d}"

        # Match plate thickness exactly to avoid separate projected cap loops.
        # Tab starts a tiny amount inside its owner so UNION has real volume
        # overlap rather than only a coplanar touching face.
        tab_base = center - outward * eps
        tab_poly = _dovetail_polygon(tab_base, d, outward, width, depth + eps * 2.0, ratio)
        tab_poly = [_project_point_to_plane(p, fo["n"], fo["center_d"]) for p in tab_poly]
        tab = _make_prism_helper(
            scene, record.joint_id, owner, "UNION", f"FFJ_{record.joint_id[:8]}_{label}_TAB",
            tab_poly, fo["n"], fo["thickness"],
        )
        _add_joint_boolean(owner, tab, record.joint_id, "UNION", label + "_TAB")

        # The cutter deliberately crosses the seam and enters the receiver.
        # This fixes the previous failure where B could merely touch the cutter
        # at a coplanar boundary and therefore remain uncut with Exact Boolean.
        cutter_width = width + tol * 2.0
        cutter_depth = depth + (0.0 if width_only else _fit_allowance(scene, params)) + eps * 4.0
        if cutter_depth <= eps * 4:
            raise RuntimeError("槽深余量过小")
        cutter_base = center - outward * (eps * 2.0)
        cut_poly = _dovetail_polygon(cutter_base, d, outward, cutter_width, cutter_depth, ratio)
        cut_poly = [_project_point_to_plane(p, fr["n"], fr["center_d"]) for p in cut_poly]
        cutter = _make_prism_helper(
            scene, record.joint_id, receiver, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_{label}_SLOT",
            cut_poly, fr["n"], fr["thickness"] + eps * 4.0, _slot_radius(scene, params),
        )
        _add_joint_boolean(receiver, cutter, record.joint_id, "DIFFERENCE", label + "_SLOT")
        created += 2

    return created, f"边连接 {2*n+1} 段锯齿 / A、B 双向齿槽 / 深度 {bu_to_mm(scene, depth):.2f} mm" + (" / 楔形" if wedge else "")


def _h_clasp_polygon(junction, direction, outward, root_length, tongue_length, width, tongue_sign, chamfer, eps):
    """L-shaped clasp whose inner tongue end is anchored at `junction`.

    Both mating outlines receive the same junction.  Reversing the sign puts
    the root and tongue on opposite sides of that point, so unequal root and
    tongue lengths still align without shifting or overlapping after assembly.
    """
    d = direction.normalized() * (1.0 if tongue_sign >= 0.0 else -1.0)
    o = outward.normalized()
    center = junction - d * (root_length * 0.5)
    root_start = center - d * (root_length * 0.5)
    root_end = center + d * (root_length * 0.5)
    tongue_end = root_end + d * tongue_length
    inner = width * 0.5
    chamfer = max(0.0, min(chamfer, root_length * 0.5, tongue_length * 0.5, inner * 0.5))
    if chamfer <= 1.0e-10:
        return [
            root_start - o * eps,
            root_end - o * eps,
            root_end + o * inner,
            tongue_end + o * inner,
            tongue_end + o * width,
            root_start + o * width,
        ]
    result = [
        root_start - o * eps,
        root_end - o * eps,
        root_end + o * inner,
        tongue_end - d * chamfer + o * inner,
        tongue_end + o * (inner + chamfer),
        tongue_end + o * (width - chamfer),
        tongue_end - d * chamfer + o * width,
        root_start + d * chamfer + o * width,
        root_start + o * (width - chamfer),
    ]


    # At the maximum chamfer the two tip vertices coincide.
    return [pt for i,pt in enumerate(result) if (pt-result[i-1]).length>1e-9]



def _generate_h_clasp(scene, settings, record, params, a, b, fa, fb):
    contact = _perpendicular_edge_contact(fa, fb, scene, settings)
    d = contact["direction"].normalized()
    start, end = contact["start"].copy(), contact["end"]
    available = (end - start).length
    count = max(1, int(params.get("h_count", 2)))
    tongue = mm_to_bu(scene, max(0.001, float(params.get("h_tongue_length_mm", 10.0))))
    total = mm_to_bu(scene, max(0.001, float(params.get("h_total_length_mm", 30.0))))
    if total <= tongue + 1.0e-10:
        raise RuntimeError("h 扣插：总长度必须大于插舌长度")
    root = total - tongue
    footprint_half = max(root, tongue)
    required = footprint_half * 2.0 * count
    if required > available + 1.0e-8:
        raise RuntimeError(
            f"h 扣插：{count} 个扣件按共同内端中心排布至少需要 {bu_to_mm(scene, required):.2f} mm 公共边，"
            f"当前只有 {bu_to_mm(scene, available):.2f} mm"
        )

    gap = (available - required) / (count + 1)
    reverse = bool(params.get("h_reverse", False))
    chamfer = mm_to_bu(scene, max(0.0, float(params.get("h_chamfer_mm", 1.0))))
    eps = _joint_epsilon(scene)
    created = 0
    if abs(fa["n"].dot(fb["n"]))>1e-5 or abs(d.dot(fb["n"]))>1e-5:
        raise RuntimeError("H 扣插需要直角贴合，请将板面调至 90°")
    # Seat both root lines at the near face of the opposite plate.
    # Cut back the part of an inward solidification occupying the joint.
    mid=(start+end)/2
    for obj,frame,other,key in ((a,fa,fb,"a"),(b,fb,fa,"b")):
        out=contact["out_"+key]
        edge=contact["edge_"+key]
        dot=out.dot(other["n"])
        if abs(dot)<.99999:
            raise RuntimeError("H 扣插公共边方向无效")
        shift=(other["center_d"]-edge.dot(other["n"]))/dot-other["thickness"]/2
        if shift>eps:
            raise RuntimeError(f"{obj.name} 与对面板有间隙，请先贴合")
        origin=edge+out*shift
        junction_axis=origin.dot(out)
        start+=out*(junction_axis-start.dot(out))
        if shift < -eps*.01:
            center=_project_point_to_plane(mid,frame["n"],frame["center_d"])
            center+=out*(junction_axis-center.dot(out)+(eps-shift)/2)
            cutter=_make_box_helper(scene,record.joint_id,obj,"DIFFERENCE","FF_H_Seat",
                                    center,d,out,frame["n"],(available+2*eps,eps-shift,frame["thickness"]+4*eps))
            _add_joint_boolean(obj,cutter,record.joint_id,"DIFFERENCE","H_SEAT")
            created+=1
    for i in range(count):
        junction_t = gap * (i + 1) + footprint_half * (2 * i + 1)
        junction = start + d * junction_t
        sign_a = -1.0 if reverse else 1.0
        sign_b = -sign_a
        for obj, frame, outward, sign, suffix, other_frame in (
            (a, fa, contact["out_a"], sign_a, "A", fb),
            (b, fb, contact["out_b"], sign_b, "B", fa),
        ):
            # Each clasp reaches twice the mating plate thickness, as required.
            clasp_width = other_frame["thickness"] * 2.0
            poly = _h_clasp_polygon(junction, d, outward, root, tongue, clasp_width, sign, chamfer, eps)
            poly = [_project_point_to_plane(p, frame["n"], frame["center_d"]) for p in poly]
            label = f"H_{suffix}_{i + 1:02d}"
            helper = _make_prism_helper(
                scene, record.joint_id, obj, "UNION", f"FFJ_{record.joint_id[:8]}_{label}",
                poly, frame["n"], frame["thickness"],
            )
            _add_joint_boolean(obj, helper, record.joint_id, "UNION", label)
            created += 1

    direction_text = "已翻转" if reverse else "默认方向"
    record.name = f"H_CLASP:{a.name}↔{b.name}"
    return created, (
        f"h 扣插 {count} 组 / 插舌 {bu_to_mm(scene, tongue):.2f} mm / "
        f"总长 {bu_to_mm(scene, total):.2f} mm / 倒角 {bu_to_mm(scene, chamfer):.2f} mm / {direction_text}"
    )

def _through_role_score(frame, common):
    """Heuristic: a local/narrow plate is usually the penetrating member."""
    total_support = sum(b - a for a, b in _merge_intervals(frame.get("_through_segments", [])))
    return (total_support, frame.get("area_2d", 0.0))


def _generate_through(scene, settings, record, params, a, b, fa, fb):
    common = _common_line_segments(fa, fb)
    if common is None:
        raise RuntimeError("贯穿：两块板材中心面没有有效重叠区间")
    d = common["direction"].normalized()
    sin_angle = fa["n"].cross(fb["n"]).length
    if sin_angle <= math.sin(math.radians(2.0)):
        raise RuntimeError("贯穿要求两块板材非平行")

    # Static geometry can be symmetric, so use the plate with the shorter line
    # support (then smaller face) as the default penetrator.  A dedicated
    # reverse switch remains available for intentionally opposite assembly.
    fa["_through_segments"] = common["segments_a"]
    fb["_through_segments"] = common["segments_b"]
    score_a = (*_through_role_score(fa, common), a.name.casefold(), a.name)
    score_b = (*_through_role_score(fb, common), b.name.casefold(), b.name)
    penetrator, receiver, fp, fr = (a, b, fa, fb) if score_a <= score_b else (b, a, fb, fa)
    if bool(params.get("through_reverse", False)):
        penetrator, receiver, fp, fr = receiver, penetrator, fr, fp

    # Recompute clipping in resolved role order, because the stored segment
    # lists and projection directions now need to match penetrator/receiver.
    common = _common_line_segments(fp, fr)
    if common is None:
        raise RuntimeError("贯穿：自动角色判定后没有有效投影区间")
    d = common["direction"].normalized()
    sin_angle = fp["n"].cross(fr["n"]).length

    tol = mm_to_bu(scene, float(params.get("tolerance_mm", 0.2)))
    width_only = bool(params.get("tolerance_width_only", False))
    eps = _joint_epsilon(scene)
    q_receiver = fr["n"].cross(d).normalized()
    projected_thickness = fp["thickness"] / sin_angle + (0.0 if width_only else _fit_allowance(scene, params) * 2.0)
    created = 0

    for i, (lo, hi) in enumerate(common["overlaps"], 1):
        cut_lo, cut_hi = _solid_surface_extent(fp, fr, common, lo, hi)
        length = cut_hi - cut_lo
        if length <= eps:
            continue
        center = common["origin"] + d * ((cut_lo + cut_hi) * 0.5)
        helper = _make_box_helper(
            scene, record.joint_id, receiver, "DIFFERENCE", f"FFJ_{record.joint_id[:8]}_THROUGH_{i:02d}",
            center, d, q_receiver, fr["n"],
            (length + tol * 2.0, projected_thickness, fr["thickness"] + eps * 4.0), _slot_radius(scene, params),
        )
        _add_joint_boolean(receiver, helper, record.joint_id, "DIFFERENCE", f"THROUGH_{i:02d}")
        created += 1

    if not created:
        raise RuntimeError("贯穿：polygon clipping 后没有可生成的有效槽")
    record.object_a = penetrator.name
    record.object_b = receiver.name
    record.name = f"THROUGH:{penetrator.name}→{receiver.name}"
    total = sum(hi - lo for lo, hi in common["overlaps"])
    return created, f"贯穿 {len(common['overlaps'])} 个独立槽 / 自动：{penetrator.name} → {receiver.name} / 总长 {bu_to_mm(scene, total):.2f} mm / 槽宽 {bu_to_mm(scene, projected_thickness):.2f} mm"

def joint_params_from_settings(settings):
    return {
        "detect_tolerance_mm": settings.joint_detect_tolerance_mm,
        "angle_tolerance_deg": settings.joint_angle_tolerance_deg,
        "round_slots": settings.joint_round_slots,
        "radius_mm": settings.joint_radius_mm,
        "lead_mm": settings.joint_lead_mm,
        "pin_width": settings.pin_width,
        "pin_depth": settings.pin_depth,
        "pin_gap": settings.pin_gap,
        "rail_width": settings.rail_width,
        "rail_travel": settings.rail_travel,
        "lock_stock": settings.lock_stock,
        "lock_height": settings.lock_height,
        "lock_length": settings.lock_length,
        "lock_taper": settings.lock_taper,
        "lock_tip": settings.lock_tip,
        "lock_head": settings.lock_head,
        "extension_mm": settings.joint_extension_mm,
        "tolerance_mm": settings.joint_tolerance_mm,
        "fit_mm": settings.joint_fit_mm,
        "tolerance_width_only": settings.joint_tolerance_width_only,
        "allow_boundary_insert": getattr(settings, "joint_allow_boundary_insert", True),
        "tooth_mode": settings.joint_tooth_mode,
        "average_input": settings.joint_average_input,
        "tooth_count": settings.joint_tooth_count,
        "tooth_width_mm": settings.joint_tooth_width_mm,
        "point_edge_distance_mm": settings.joint_point_edge_distance_mm,
        "cross_ratio": settings.joint_cross_ratio,
        "cross_reverse": settings.joint_cross_reverse,
        "through_reverse": settings.joint_through_reverse,
        "edge_depth_mm": settings.joint_edge_depth_mm,
        "edge_wedge": settings.joint_edge_wedge,
        "edge_wedge_ratio": settings.joint_edge_wedge_ratio,
        "h_tongue_length_mm": settings.joint_h_tongue_length_mm,
        "h_total_length_mm": settings.joint_h_total_length_mm,
        "h_count": settings.joint_h_count,
        "h_reverse": settings.joint_h_reverse,
        "h_chamfer_mm": settings.joint_h_chamfer_mm,
        "markers": [
            {"gap_mm": item.gap_mm, "width_mm": item.width_mm}
            for item in settings.joint_markers
        ],
    }

def _ends(record):
    if record.joint_state or record.plate_a or record.plate_b:
        return record.plate_a, record.plate_b
    return bpy.data.objects.get(record.object_a), bpy.data.objects.get(record.object_b)


def _names(record):
    return tuple(o.name if o else "（已删除）" for o in _ends(record))


def _source(flat):
    if flat.get("ff_bound"):
        return flat.get("ff_original")
    return bpy.data.objects.get(flat.get(SOURCE_TAG, ""))


def _source_name(flat):
    obj = _source(flat)
    return obj.name if obj else flat.get(SOURCE_TAG, flat.name)


def _mesh_stamp(mesh):
    import hashlib
    from array import array
    digest = hashlib.sha256()
    for seq, field, size, kind in ((mesh.vertices, "co", 3, "f"), (mesh.edges, "vertices", 2, "i"),
                                    (mesh.loops, "vertex_index", 1, "i"), (mesh.polygons, "loop_total", 1, "i")):
        data = array(kind, [0]) * (len(seq) * size)
        seq.foreach_get(field, data)
        digest.update(data)
    return digest.hexdigest()


def _plate_state(obj):
    solid = [(m.show_viewport, m.thickness, m.offset) for m in obj.modifiers if m.type == "SOLIDIFY"]
    return [_mesh_stamp(obj.data), solid, [round(v, 5) for v in obj.matrix_world.to_scale()]]


def _joint_state(a, b, scene):
    relative = a.matrix_world.inverted() @ b.matrix_world
    return json.dumps([scene.unit_settings.scale_length, _plate_state(a), _plate_state(b),
                       [c for row in relative for c in row]])


def _joint_matches(record, a, b, scene):
    saved = json.loads(record.joint_state)
    live = json.loads(_joint_state(a, b, scene))
    # Compare relative transforms with a physical tolerance for float32 drift.
    if saved[:3] != live[:3]:
        return False
    for i, (old, new) in enumerate(zip(saved[3], live[3])):
        tolerance = mm_to_bu(scene, 0.001) if i % 4 == 3 else 1e-5
        if abs(old - new) > tolerance:
            return False
    return True


def _bound_state(obj):
    # Measure in parent coordinates so rigid assembly movement stays valid.
    local = obj.matrix_parent_inverse @ obj.matrix_basis
    return json.dumps([_mesh_stamp(obj.data), [round(x,6) for row in local for x in row]])


def _valid_operand(mod):
    obj = mod.object
    return (obj and obj.type=="MESH" and mod.show_viewport and mod.solver=="EXACT"
            and mod.operation==obj.get(JOINT_OPERATION_TAG)
            and obj.get("ff_bound")==_bound_state(obj))



def _require_current_joint(scene, r):
    a, b = _ends(r)
    if not a or not b or not r.joint_state or a.name not in scene.objects or b.name not in scene.objects:
        raise RuntimeError(f"{r.name} 请检查板件并重算连接")
    if r.joint_type in EXTRA_MODES and (not r.insert or r.insert.name not in scene.objects or
            r.insert.get("ff_accessory")!=r.joint_id or r.insert.parent!=a):
        raise RuntimeError("缺少连接配件，请重算连接")
    if r.joint_type in EXTRA_MODES and r.insert.get("ff_bound")!=_bound_state(r.insert):
        raise RuntimeError(f"{r.insert.name} 配件几何或位置已变，请重算连接")
    if r.joint_type=="KEY" and r.key_geometry_version<1:
        raise RuntimeError("旧版独立插销请先同步工程，以校正槽深和插销位置")
    if r.joint_type=="H_CLASP" and r.h_geometry_version<1:
        raise RuntimeError("旧版 H 扣插请先同步工程，以校正实体化方向")
    if not _joint_matches(r, a, b, scene):
        raise RuntimeError(f"{r.name} 板形、板厚或相对位置已变，请重算连接")
    count = sum(1 for o in (a, b) for m in o.modifiers
                if m.show_viewport and m.type == "BOOLEAN" and m.object
                and m.object.parent == o and m.object.get(JOINT_ID_TAG) == r.joint_id and _valid_operand(m))
    if count != r.helper_count or not count:
        raise RuntimeError(f"{r.name} 缺少布尔几何，请重算连接")


def _check_connections(scene, objects, check_outline=True):
    targets = set(objects) - {None}
    if check_outline:
        for obj in targets:
            if not _holes_ready(scene,obj) or (obj.get("ff_hole_id") and not scene.flatfab_settings.use_modifiers):
                raise RuntimeError(f"{obj.name} 请启用含修改器并同步孔组")
            if obj.get(OUTLINE_RADIUS) and not scene.flatfab_settings.use_modifiers:
                raise RuntimeError("轮廓圆角需要启用「含修改器」")
            if not _outline_ready(obj, scene):
                raise RuntimeError(f"{obj.name} 轮廓圆角已过期，请同步工程")
    for r in scene.flatfab_joints:
        a, b = _ends(r)
        if a not in targets and b not in targets and r.insert not in targets:
            continue
        _require_current_joint(scene, r)
        if not scene.flatfab_settings.use_modifiers:
            raise RuntimeError("展平带连接的板件请开启「含修改器」")


def _external_geometry(obj, settings):
    if not settings.use_modifiers:
        return None
    # Built-in FlatFab operands have their own binding checks. For arbitrary
    # modifier stacks the evaluated mesh also captures referenced objects.
    external = obj.data.shape_keys or any(
        mod.show_viewport and mod.name!=BEVEL_NAME and mod.type!="SOLIDIFY" and
        not (mod.type=="BOOLEAN" and mod.object and mod.object.get(JOINT_HELPER_TAG))
        for mod in obj.modifiers)
    if not external:
        return None
    bevel = obj.modifiers.get(BEVEL_NAME)
    hide = bevel and bevel.type=="BEVEL" and bevel.show_viewport
    try:
        if hide:
            bevel.show_viewport=False
        graph=bpy.context.evaluated_depsgraph_get()
        return _mesh_stamp(obj.evaluated_get(graph).data)
    finally:
        if hide:
            bevel.show_viewport=True
            bpy.context.view_layer.update()



def _cut_state(obj, scene, settings):
    state=[scene.unit_settings.scale_length, _plate_state(obj), settings.use_modifiers,
                       settings.projection_mode, bool(obj.get("ff_stock_rotate",True) and settings.long_side_horizontal),
                       settings.angle_tolerance, settings.plane_tolerance_mm,
                       [(m.type, m.show_viewport, m.object.get(JOINT_ID_TAG) if m.type == "BOOLEAN" and m.object else None)
                        for m in obj.modifiers if m.name != BEVEL_NAME]]
    evaluated=_external_geometry(obj,settings)
    if evaluated:
        state.append(evaluated)
    return json.dumps(state)


def _check_lines(scene, objects):
    outlines = []
    for flat in objects:
        degree = [0] * len(flat.data.vertices)
        for edge in flat.data.edges:
            for i in edge.vertices:
                degree[i] += 1
        if any(n != 2 for n in degree):
            raise RuntimeError(f"{flat.name} 存在开口或分叉")
        chains = edge_chains_from_mesh(flat, scene)
        if not chains:
            raise RuntimeError(f"{flat.name} 缺少刀线")
        outlines.append((flat.name, chains))
    _validate_outlines(outlines)


def _validate_outlines(outlines):
    seen = set()
    segments = []
    for label, chains in outlines:
        for chain in chains:
            if len(chain) < 4 or chain[0] != chain[-1]:
                raise RuntimeError(f"{label} 刀线未闭合")
            for a, b in zip(chain, chain[1:]):
                edge = tuple(sorted(tuple(round(c, 4) for c in pt) for pt in (a, b)))
                if edge[0] == edge[1] or edge in seen:
                    raise RuntimeError(f"{label} 存在零长或重复刀线")
                seen.add(edge)
                segments.append((*edge, label))

    # Sweep in X and reject interior crossings or partial collinear overlaps.
    active = []
    def orient(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    for a, b, name in sorted(segments):
        active = [item for item in active if item[1][0] >= a[0]]
        lo, hi = sorted((a[1], b[1]))
        for c, d, other in active:
            if hi < min(c[1], d[1]) or lo > max(c[1], d[1]):
                continue
            u, v = orient(a,b,c), orient(a,b,d)
            w, z = orient(c,d,a), orient(c,d,b)
            if max(abs(u),abs(v),abs(w),abs(z)) < 1e-10:
                hit = max(a,c) < min(b,d)
            else:
                hit = u*v < 0 and w*z < 0
            if hit:
                raise RuntimeError(f"{name} 与 {other} 刀线交叉或重叠，请检查排版")
        active.append((a,b,name))

    # A piece inside a hole is valid. A piece fully inside solid material
    # has no edge intersections, so also test even/odd containment.
    for name, chains in outlines:
        for other, loops in outlines:
            if name == other:
                continue
            for chain in chains:
                if sum(_point_in_poly2(chain[0], loop) for loop in loops) % 2:
                    raise RuntimeError(f"{name} 与 {other} 排版重叠，请调整位置")


def _thin_web(chains,limit):
    # Compare opposing segments only. Adjacent facets along an arc are
    # not material bridges. The midpoint must lie in the retained material.
    edges=[]
    for i,c in enumerate(chains):
        for j,(a,b) in enumerate(zip(c,c[1:])):
            edges.append((min(a[0],b[0]),max(a[0],b[0]),i,j,a,b))
    active=[]
    for left,right,i,j,a,b in sorted(edges):
        active=[e for e in active if e[0]+limit>=left]
        u=Vector(b)-Vector(a)
        for _,k,l,c,d in active:
            if i==k and abs(j-l) in (1,len(chains[i])-2):
                continue
            if max(a[1],b[1])+limit<min(c[1],d[1]) or max(c[1],d[1])+limit<min(a[1],b[1]):
                continue
            v=Vector(d)-Vector(c)
            cosine=u.normalized().dot(v.normalized())
            if (i==k and cosine>-.7) or abs(cosine)<.7:
                continue
            for x,y,z in [(a,c,d),(b,c,d),(c,a,b),(d,a,b)]:
                vec=Vector(z)-Vector(y)
                if not vec.length_squared:
                    continue
                t=(Vector(x)-Vector(y)).dot(vec)/vec.length_squared
                if not -.0001<=t<=1.0001:
                    continue
                pt=Vector(y)+vec*t
                dist=(pt-Vector(x)).length
                if .0001<dist<limit-.0001:
                    mid=tuple((pt+Vector(x))*.5)
                    if sum(_point_in_poly2(mid,c[:-1]) for c in chains)%2:
                        return dist
        active.append((right,i,j,a,b))
    return None


def _width_mm(chain):
    best=float("inf")
    for a,b in zip(chain,chain[1:]):
        edge=Vector(b)-Vector(a)
        axis=Vector((-edge.y,edge.x)).normalized()
        offsets=[axis.dot(Vector(p)) for p in chain[:-1]]
        best=min(best,max(offsets)-min(offsets))
    return best


def _limits(p,chains):
    if p.min_hole:
        for depth,c in zip(_contour_depths(chains),chains):
            if depth%2 and _width_mm(c)<p.min_hole-.0001:
                return f"孔宽 {_width_mm(c):.3f} mm 低于限制"
    if p.min_web:
        width=_thin_web(chains,p.min_web)
        if width:
            return f"局部留料仅 {width:.3f} mm"
    return ""



def _check_output(scene, flats):
    sources = [_source(flat) for flat in flats]
    if len(set(sources))!=len(sources):
        raise RuntimeError("同一源板件对应多个展平件，请移除重复件或复制原板后重新展平")
    _check_connections(scene, sources)
    for flat, obj in zip(flats, sources):
        if not obj or obj.name not in scene.objects:
            raise RuntimeError(f"{flat.name} 找不到源板件")
        mat = flat.matrix_world.to_3x3()
        if any(abs(mat.col[i].length-1)>.00001 or abs(mat[2][i])>.00001 for i in (0,1)) or abs(mat.col[0].dot(mat.col[1]))>.00001:
            raise RuntimeError(f"{flat.name} 已缩放、倾斜或剪切，请恢复 1:1 平面排版")
        if not _allowed(flat,"mirror") and mat[0][0]*mat[1][1]-mat[0][1]*mat[1][0]<0:
            raise RuntimeError(f"{flat.name} 材料禁止镜像")
        if not _allowed(flat,"rotate") and abs(mat[1][0])>1e-5:
            raise RuntimeError(f"{flat.name} 不符合纹理方向")
        if flat.get("ff_outline") != _mesh_stamp(flat.data):
            raise RuntimeError(f"{flat.name} 轮廓已修改或为旧版，请原位更新")
        if flat.get("ff_state") != _cut_state(obj, scene, scene.flatfab_settings):
            raise RuntimeError(f"{obj.name} 刀线已过期，请更新展平")
        problem=_limits(scene.flatfab_settings,edge_chains_from_mesh(flat,scene))
        if problem:
            raise RuntimeError(f"{flat.name} {problem}")
    _check_lines(scene, flats)


def _upsert(context, a, b, kind, params_json):
    records = context.scene.flatfab_joints
    matches = [i for i, r in enumerate(records)
               if r.joint_type == kind and set(_names(r)) == {a.name, b.name}]
    record = records[matches[0]] if matches else records.add()
    if not matches:
        record.object_a, record.object_b = a.name, b.name
        record.joint_type = kind
        record.name = f"{kind}:{a.name}↔{b.name}"
    try:
        count, detail = generate_joint_record(context, record, params_json)
    except Exception:
        if not matches:
            records.remove(len(records)-1)
        raise
    for i in reversed(matches[1:]):
        clear_joint_geometry(records[i].joint_id)
        records.remove(i)
    return bool(matches), count, detail


def _stage_joint(context, record, params_json=None):
    from types import SimpleNamespace
    a, b = _ends(record)
    if not a or not b or a.name not in context.scene.objects or b.name not in context.scene.objects:
        raise RuntimeError("连接的板件已删除")
    staged = SimpleNamespace(joint_id=uuid.uuid4().hex, joint_type=record.joint_type,
                             object_a=a.name, object_b=b.name,
                             name=record.name, params_json=params_json or record.params_json)
    try:
        context.view_layer.update()
        result = _build_joint(context, staged)
        staged.helper_count = result[0]
        staged.plate_a = bpy.data.objects[staged.object_a]
        staged.plate_b = bpy.data.objects[staged.object_b]
        staged.joint_state = _joint_state(staged.plate_a, staged.plate_b, context.scene)
    except Exception:
        clear_joint_geometry(staged.joint_id)
        raise
    return staged, result


EXTRA_MODES = {"LATCH","WEDGE","KEY",}


def _drop_insert(r):
    if r.insert and r.insert.get("ff_accessory")==r.joint_id:
        _remove_flat(r.insert)


def _carry_insert_data(old,mesh):
    # The same design keeps vertex and loop order on dimensional edits.
    for material in old.materials:
        mesh.materials.append(material)
    if (len(mesh.polygons)!=len(old.polygons) or len(mesh.loops)!=len(old.loops)
            or any(a.vertex_index!=b.vertex_index for a,b in zip(old.loops,mesh.loops))):
        return
    for a,b in zip(old.polygons,mesh.polygons):
        b.material_index=a.material_index
    from array import array
    for layer in old.uv_layers:
        dest=mesh.uv_layers.new(name=layer.name)
        values=array("f",[0])*(2*len(old.loops))
        layer.uv.foreach_get("vector",values)
        dest.uv.foreach_set("vector",values)
        if layer.active_render:
            dest.active_render=True
    if old.uv_layers:
        mesh.uv_layers.active_index=old.uv_layers.active_index



def _update_insert(r,staged):
    verts,faces = vars(staged).pop("extra_geometry")
    mesh = bpy.data.meshes.new("FlatFab 配件")
    mesh.from_pydata(verts,[],faces)
    mesh.update()
    obj = r.insert
    if not obj or obj.get("ff_accessory")!=r.joint_id:
        obj = bpy.data.objects.new("FF_"+staged.joint_type,mesh)
        bpy.context.scene.collection.objects.link(obj)
        r.insert = obj
    else:
        old = obj.data
        _carry_insert_data(old,mesh)
        obj.data = mesh
        if not old.users:
            bpy.data.meshes.remove(old)
    obj["ff_accessory"] = staged.joint_id
    obj.parent = staged.plate_a
    obj.matrix_parent_inverse = obj.parent.matrix_world.inverted()
    obj.matrix_basis = Matrix.Identity(4)
    obj["ff_bound"] = _bound_state(obj)



def _commit_joint(record, staged):
    if staged.joint_type=="KEY":
        record.key_geometry_version=1
    if staged.joint_type=="H_CLASP":
        record.h_geometry_version=1
    if staged.joint_type in EXTRA_MODES:
        _update_insert(record,staged)
    if record.joint_id:
        clear_joint_geometry(record.joint_id)
    for key, value in vars(staged).items():
        setattr(record, key, value)


def generate_joint_record(context, record, params_json=None):
    staged, result = _stage_joint(context, record, params_json)
    _commit_joint(record, staged)
    return result


def _build_joint(context, record):
    scene = context.scene
    settings = scene.flatfab_settings
    a = bpy.data.objects.get(record.object_a)
    b = bpy.data.objects.get(record.object_b)
    if a is None or b is None:
        raise RuntimeError("连接记录中的 A/B 物体已不存在")
    if a.type != "MESH" or b.type != "MESH":
        raise RuntimeError("A/B 必须都是 Mesh")

    params = json.loads(record.params_json or "{}")
    fa = joint_plate_frame(a, scene, settings)
    fb = joint_plate_frame(b, scene, settings)

    if record.joint_type == "EDGE_INSERT":
        count, detail = _generate_edge_insert(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "CROSS":
        count, detail = _generate_cross(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "EDGE_CONNECT":
        count, detail = _generate_edge_connect(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "H_CLASP":
        count, detail = _generate_h_clasp(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "KEY":
        count, detail = _key_joint(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "SLIDE":
        count, detail = _rail_joint(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "WEDGE":
        count, detail = _rail_joint(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "LATCH":
        count, detail = _rail_joint(scene, settings, record, params, a, b, fa, fb)
    elif record.joint_type == "THROUGH":
        count, detail = _generate_through(scene, settings, record, params, a, b, fa, fb)
    else:
        raise RuntimeError("未知连接类型")

    record.status = detail
    return count, detail


def _find_joint_record(scene, joint_id):
    for item in scene.flatfab_joints:
        if item.joint_id == joint_id:
            return item
    return None


def _joint_record_index(scene, joint_id):
    for index, item in enumerate(scene.flatfab_joints):
        if item.joint_id == joint_id:
            return index
    return -1


def _square_row_width_from_sizes(sizes, gap):
    if not sizes:
        return 0.0
    max_w = max(w for w, h in sizes)
    area = sum(max(0.0, w) * max(0.0, h) for w, h in sizes)
    padded = area + gap * sum(w + h for w, h in sizes) + gap * gap * len(sizes)
    return max(max_w, math.sqrt(max(padded, 0.0)))


def write_layout_uv_world_object(helper_obj, source_obj, flat_obj, rows, scene, page):
    """Give UNION helper geometry the same atlas projection as its source plate."""
    if helper_obj.type != "MESH" or not helper_obj.data.loops:
        return
    if helper_obj.data.users>1:
        helper_obj.data=helper_obj.data.copy()
    mesh = helper_obj.data
    uv_layer = mesh.uv_layers.get(UV_MAP_NAME) or mesh.uv_layers.new(name=UV_MAP_NAME)
    if uv_layer is None:
        raise RuntimeError(f"{helper_obj.name} 无法创建辅助体 UV")
    modern_uv = getattr(uv_layer, "uv", None)
    legacy_uv = getattr(uv_layer, "data", None)
    inv_source = source_obj.matrix_world.inverted_safe()
    width, height = page["width"], page["height"]
    ox, oy = page["offset_x"], page["offset_y"]
    layout_matrix = _layout_matrix(flat_obj)
    for loop in mesh.loops:
        world_co = helper_obj.matrix_world @ mesh.vertices[loop.vertex_index].co
        local_co = inv_source @ world_co
        flat_local = project_source_local_to_flat(rows, local_co)
        world_flat = layout_matrix @ flat_local
        u = (bu_to_mm(scene, world_flat.x) + ox) / width
        v = (bu_to_mm(scene, world_flat.y) + oy) / height
        if modern_uv is not None:
            modern_uv[loop.index].vector = (u, v)
        elif legacy_uv is not None:
            legacy_uv[loop.index].uv = (u, v)
    mesh.update()


def update_union_helper_uvs(source_obj, flat_obj, rows, scene, page):
    count = 0
    for helper in bpy.data.objects:
        if not helper.get(JOINT_HELPER_TAG, False):
            continue
        if helper.parent != source_obj and (helper.parent or helper.get(JOINT_TARGET_TAG) != source_obj.name):
            continue
        if str(helper.get(JOINT_OPERATION_TAG, "")) != "UNION":
            continue
        write_layout_uv_world_object(helper, source_obj, flat_obj, rows, scene, page)
        count += 1
    return count


# -----------------------------------------------------------------------------
# Layout helpers
# -----------------------------------------------------------------------------


def get_or_create_collection(scene, name):
    collection = bpy.data.collections.get(name)
    if collection is None:
        collection = bpy.data.collections.new(name)
        scene.collection.children.link(collection)
    return collection


def generated_objects(collection):
    return [
        obj
        for obj in collection.objects
        if obj.get(GENERATED_TAG, False) and not obj.get(SHEET_TAG, False)
    ]


def _remove_flat(obj):
    mesh = obj.data
    bpy.data.objects.remove(obj, do_unlink=True)
    if not mesh.users:
        bpy.data.meshes.remove(mesh)


def clear_generated(collection):
    objects = list(generated_objects(collection))
    for obj in objects:
        bpy.data.objects.remove(obj, do_unlink=True)
    return len(objects)


def remove_sheet_preview(collection):
    previews = [obj for obj in collection.objects if obj.get(SHEET_TAG, False)]
    for obj in previews:
        _remove_flat(obj)
    return len(previews)


def object_nominal_size_bu(scene, obj):
    width_mm = float(obj.get(WIDTH_TAG, bu_to_mm(scene, obj.dimensions.x)))
    height_mm = float(obj.get(HEIGHT_TAG, bu_to_mm(scene, obj.dimensions.y)))
    return mm_to_bu(scene, width_mm), mm_to_bu(scene, height_mm)


def object_world_xy_bounds_bu(obj):
    """Current evaluated transform bounds in world XY, in Blender units."""
    if obj.type != "MESH" or not obj.data.vertices:
        x, y = obj.matrix_world.translation.x, obj.matrix_world.translation.y
        return (x, y, x, y)
    mw = obj.matrix_world
    pts = [mw @ v.co for v in obj.data.vertices]
    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def combined_world_xy_bounds_bu(objects):
    bounds = [object_world_xy_bounds_bu(obj) for obj in objects]
    return (
        min(b[0] for b in bounds),
        min(b[1] for b in bounds),
        max(b[2] for b in bounds),
        max(b[3] for b in bounds),
    )


def normalize_lock_name(value):
    value = str(value or "").strip()
    if not value:
        return ""
    if not value.lower().startswith("lock"):
        value = "lock" + value
    return value.casefold()


def detected_lock_group(obj, use_name_groups=True):
    """Custom property wins; otherwise recognize tokens such as _lock1."""
    manual = normalize_lock_name(obj.get(LOCK_TAG, ""))
    if manual:
        return manual
    if use_name_groups:
        match = LOCK_NAME_RE.search(obj.name)
        if match:
            return normalize_lock_name(match.group(1))
        source = _source_name(obj)
        match = LOCK_NAME_RE.search(source)
        if match:
            return normalize_lock_name(match.group(1))
    return ""


def build_layout_units(objects, use_lock_groups=True, use_name_groups=True):
    """Build movable packing units. Locked members retain relative transforms."""
    groups = {}
    order = []
    for obj in objects:
        lock = detected_lock_group(obj, use_name_groups) if use_lock_groups else ""
        key = ("LOCK", lock) if lock else ("OBJECT", obj.name, obj.as_pointer())
        if key not in groups:
            groups[key] = {"key": key, "lock": lock, "members": []}
            order.append(key)
        groups[key]["members"].append(obj)

    units = []
    for key in order:
        unit = groups[key]
        bounds = combined_world_xy_bounds_bu(unit["members"])
        unit["bounds"] = bounds
        unit["width"] = bounds[2] - bounds[0]
        unit["height"] = bounds[3] - bounds[1]
        unit["name"] = unit["lock"] or unit["members"][0].name
        units.append(unit)
    return units


def sort_layout_units(units, sort_mode):
    if sort_mode == "NAME":
        return sorted(units, key=lambda unit: unit["name"].casefold())
    if sort_mode == "AREA_DESC":
        return sorted(units, key=lambda unit: unit["width"] * unit["height"], reverse=True)
    if sort_mode == "LONG_DESC":
        return sorted(units, key=lambda unit: max(unit["width"], unit["height"]), reverse=True)
    return list(units)


def translate_object_world_xy(obj, dx, dy):
    mw = obj.matrix_world.copy()
    mw.translation += Vector((dx, dy, 0.0))
    obj.matrix_world = mw


def translate_unit(unit, dx, dy):
    for obj in unit["members"]:
        translate_object_world_xy(obj, dx, dy)
    b = unit["bounds"]
    unit["bounds"] = (b[0] + dx, b[1] + dy, b[2] + dx, b[3] + dy)


def _multi(p):
    return p.use_sheet_size and p.multi_sheet


STOCK_MARKS = ("stock_color","stock_rotate","stock_mirror","stock_price","cut_price","engrave_price","kerf_mm")


def _clear_stock(obj):
    for key in ("flatfab_stock", *("ff_"+field for field in STOCK_MARKS)):
        if key in obj:
            del obj[key]


def _assign_stock(obj,p):
    obj["flatfab_stock"] = p.stock_name.strip()
    for field in STOCK_MARKS:
        obj["ff_"+field] = getattr(p,field)


def _allowed(flat,key):
    obj = _source(flat)
    return not obj or bool(obj.get("ff_stock_"+key,True))


def _kerf(p,flat):
    obj = _source(flat)
    return obj.get("ff_kerf_mm",p.kerf_mm) if p.stock_kerf and obj else p.kerf_mm



def _stock_key(scene, flat):
    obj = _source(flat)
    if not obj:
        raise RuntimeError(f"{flat.name} 缺少源板件")
    material = obj.get("flatfab_stock") or (obj.active_material.name if obj.active_material else "未指定")
    if obj.get("ff_stock_color"):
        material += " · "+obj["ff_stock_color"]
    frame = joint_plate_frame(obj, scene, scene.flatfab_settings)
    return material, round(bu_to_mm(scene, frame["thickness"]), 3)


def _pitch(p):
    return p.sheet_width_mm + 20.0


def _sheet_index(p, bbox):
    x0, y0, x1, y1 = bbox
    index = math.floor(((x0+x1)*0.5) / _pitch(p))
    left = index*_pitch(p)
    tol = 0.002
    if index < 0 or x0 < left-tol or x1 > left+p.sheet_width_mm+tol or y0 < -tol or y1 > p.sheet_height_mm+tol:
        raise RuntimeError("零件越出单张板材范围，请调整位置或重新排版")
    if _multi(p) and p.reuse_offcut and index==0 and (x1>p.offcut_w+tol or y1>p.offcut_h+tol):
        raise RuntimeError("首张零件越出余料范围")
    return index


def _pages(scene, objects, data):
    p = scene.flatfab_settings
    pages = {}
    for obj, part in zip(objects, data):
        points = [pt for chain in part["chains"] for pt in chain]
        x,y = zip(*points)
        bbox = min(x), min(y), max(x), max(y)
        index = _sheet_index(p, bbox)
        key = _stock_key(scene, obj)
        if _multi(p) and p.reuse_offcut and index==0:
            name=p.stock_name.strip()+(" · "+p.stock_color if p.stock_color else "")
            if key!=(name,round(p.solidify_thickness_mm,3)):
                raise RuntimeError("首张余料与当前材料、颜色或实测厚度不符")
        page = pages.setdefault(index, {"stock":key, "parts":[], "objects":[]})
        if key != page["stock"]:
            raise RuntimeError(f"第 {index+1} 张存在不同材料或板厚，请重新排版")
        page["parts"].append(part)
        page["objects"].append(obj)
    return pages


def _net_area(part):
    depths = _contour_depths(part["chains"])
    return sum((-1 if d % 2 else 1)*abs(_poly_area2(c[:-1]))
               for d,c in zip(depths,part["chains"]))


def _sheet_report(scene, objects):
    p = scene.flatfab_settings
    if not objects or not p.use_sheet_size:
        raise RuntimeError("请先按板材尺寸排版")
    _check_output(scene, objects)
    _manufacturing_data(scene,objects)
    pages = _pages(scene, objects, export_object_data(scene,objects))
    if not _multi(p) and set(pages) != {0}:
        raise RuntimeError("超出单张板材，请启用多张排版")
    for index,page in pages.items():
        gross=p.offcut_w*p.offcut_h if _multi(p) and p.reuse_offcut and index==0 else p.sheet_width_mm*p.sheet_height_mm
        page["area"] = sum(_net_area(d) for d in page["parts"])
        page["rate"] = page["area"]/gross*100
    return pages


PART_CODE = "flatfab_part_code"


def _number_parts(objects, prefix):
    prefix = prefix.strip() or "P"
    if len(prefix) > 16 or not all(c.isalnum() or c in "-_" for c in prefix):
        raise RuntimeError("前缀请用 1–16 个字母、汉字、数字、横线或下划线")
    sources = {_source(o) for o in objects}
    if None in sources or len(sources) != len(objects):
        raise RuntimeError("请先修复缺失或重复的源板件")
    if any(o.library for o in sources):
        raise RuntimeError("请先将链接的板件本地化")
    used = {str(o.get(PART_CODE)) for o in bpy.data.objects if o not in sources and o.get(PART_CODE)}
    pending = []
    for obj in sorted(sources, key=lambda o:o.name.casefold()):
        code = obj.get(PART_CODE,"")
        if re.fullmatch(re.escape(prefix)+r"[0-9]{3,}",code) and code not in used:
            used.add(code)
        else:
            pending.append(obj)
    counter = 1
    for obj in pending:
        while f"{prefix}{counter:03d}" in used:
            counter += 1
        obj[PART_CODE] = f"{prefix}{counter:03d}"
        used.add(obj[PART_CODE])
    return len(pending)


class FLATFAB_OT_number(Operator):
    bl_idname = "flatfab.number"
    bl_label = "自动编号"
    bl_options = {"UNDO"}
    bl_description = "为所有展平件的源板件分配唯一编号，保留同前缀的有效编号，不修改物体名"

    def execute(self,context):
        p = context.scene.flatfab_settings
        col = bpy.data.collections.get(p.output_collection)
        objects = generated_objects(col) if col else []
        if not objects:
            self.report({"WARNING"}, "请先展平")
            return {"CANCELLED"}
        try:
            count = _number_parts(objects,p.number_prefix)
        except RuntimeError as exc:
            self.report({"WARNING"}, str(exc))
            return {"CANCELLED"}
        joints=context.scene.flatfab_joints
        index=max((r.pair_number for r in joints),default=0)
        for r in joints:
            if not r.pair_number:
                index+=1
                r.pair_number=index
        context.scene.flatfab_last_result = " / ".join(f"{_source(o)[PART_CODE]} {_source(o).name}" for o in objects)
        self.report({"INFO"}, f"{len(objects)} 件，更新 {count} 个编号")
        return {"FINISHED"}


def _pairs(scene,source):
    for i,r in enumerate(scene.flatfab_joints,1):
        a,b=_ends(r)
        if not source or source not in (a,b,r.insert) or not a or not b:
            continue
        names=[o.get(PART_CODE) or o.name for o in (a,b,r.insert) if o]
        uid=f"J{r.pair_number:03d}" if r.pair_number else f"R{i:03d}"
        pairing=" ↔ ".join(names)
        if r.joint_type=="EDGE_INSERT":
            slots=sorted(m.name.rsplit("_",1)[-1] for m in a.modifiers if m.type=="BOOLEAN" and
                         m.object and m.object.get(JOINT_ID_TAG)==r.joint_id and "_TAB_" in m.name)
            if slots:
                pairing+=" ["+", ".join(f"齿{x}↔槽{x}" for x in slots)+"]"
        yield uid,pairing,r.joint_type


def _aux_lines(scene,flat):
    obj=_source(flat)
    if not obj:
        return []
    lines=[]
    for layer,coords in json.loads(obj.get("ff_lines","{}")).values():
        pts=[]
        for x,y in coords:
            pt=_layout_matrix(flat) @ Vector((mm_to_bu(scene,x),mm_to_bu(scene,y),0))
            pts.append((bu_to_mm(scene,pt.x),bu_to_mm(scene,pt.y)))
        lines.append((layer,pts))
    return lines


class FLATFAB_OT_line(Operator):
    bl_idname="flatfab.line"
    bl_label="加工标记线"
    bl_description="按线号管理当前展平件的标记线。写入后随展平件移动，仅 SVG 和 DXF 支持"
    bl_options={"UNDO"}
    action: EnumProperty(items=[("SAVE","记录",""),("LOAD","载入",""),("REMOVE","删除","")])

    def execute(self,context):
        p=context.scene.flatfab_settings
        obj=context.view_layer.objects.active
        if not obj or not obj.get(GENERATED_TAG) or not _source(obj):
            self.report({"WARNING"},"请激活一件展平件")
            return {"CANCELLED"}
        source=_source(obj)
        lines=json.loads(source.get("ff_lines","{}"))
        key=str(p.aux_index)
        if self.action!="SAVE" and key not in lines:
            self.report({"WARNING"},"没有该线号")
            return {"CANCELLED"}
        if self.action=="LOAD":
            p.aux_layer,((p.aux_x,p.aux_y),(p.aux_u,p.aux_v))=lines[key]
            return {"FINISHED"}
        if self.action=="REMOVE":
            del lines[key]
        else:
            coords=[(p.aux_x,p.aux_y),(p.aux_u,p.aux_v)]
            if p.aux_layer=="SHEET" or math.dist(*coords)<.001:
                self.report({"WARNING"},"请选择非边框图层并输入有效线段")
                return {"CANCELLED"}
            lines[key]=(p.aux_layer,coords)
        source["ff_lines"]=json.dumps(lines)
        return {"FINISHED"}



def _part_label(part,settings):
    result=_plain_label(part,settings)
    if settings.joint_labels and part.get("pairs"):
        result+=" "+" ".join(part["pairs"])
    return result


def _plain_label(part, settings):
    code = part.get("code","")
    if not code or settings.label_mode == "NAME":
        return part["source"]
    return code if settings.label_mode == "CODE" else code+" "+part["source"]



def _csv_text(value):
    value = str(value).replace(chr(10)," ").replace(chr(13)," ")
    return "'"+value if value.lstrip().startswith(("=","+","-","@")) else value


def _bill(scene, objects):
    import csv
    import io
    if not objects:
        raise RuntimeError("没有可导出的零件")
    p = scene.flatfab_settings
    _check_output(scene, objects)
    paths = _manufacturing_data(scene, objects)
    nominal = export_object_data(scene,objects)
    output = io.StringIO(newline="")
    writer = csv.writer(output)
    writer.writerow(["板张","编号","源板件","材料","厚度_mm","展开宽_mm","展开高_mm","数量",
                     "净面积_mm²","刀路长_mm","内孔数","连接数","配对编号","刻线_mm","估算费用","补偿全宽_mm"])
    groups={}
    rows = []
    for obj,part,path in zip(objects,nominal,paths):
        source = _source(obj)
        stock, thickness = _stock_key(scene,obj)
        length = sum(math.dist(a,b) for chain in path["chains"] for a,b in zip(chain,chain[1:]))
        holes = sum(d%2 for d in _contour_depths(part["chains"]))
        pairs=list(_pairs(scene,source))
        connections=len(pairs)
        pair_text=" / ".join(f"{k} {names} ({mode})" for k,names,mode in pairs)
        engraved=sum(math.dist(*pts) for kind,pts in part["aux"] if kind in {"SCORE","ENGRAVE"})
        cost=(_net_area(part)*source.get("ff_stock_price",p.stock_price)/1e6+
              length*source.get("ff_cut_price",p.cut_price)/1000+
              engraved*source.get("ff_engrave_price",p.engrave_price)/1000)
        kerf=round(_kerf(p,obj),4) if p.use_kerf else 0
        sheet = _sheet_index(p,part["bbox"])+1 if p.use_sheet_size else ""
        rows.append([sheet,_csv_text(part["code"]),_csv_text(source.name),_csv_text(stock),thickness,
                     round(float(obj[WIDTH_TAG]),3),round(float(obj[HEIGHT_TAG]),3),1,
                     round(_net_area(part),3),round(length,3),holes,connections,_csv_text(pair_text),
                     round(engraved,3),round(cost,5),kerf])
        if p.bill_group:
            key=(sheet,stock,thickness,_mesh_stamp(obj.data),kerf,source.get("ff_lines"),source.get("ff_marks"),
                 obj.matrix_world.to_3x3().determinant()<0)
            item=rows.pop()
            if key not in groups:
                groups[key]=item
            else:
                group=groups[key]
                for col in (1,2,12):
                    group[col]=" / ".join(filter(None,[group[col],item[col]]))
                for col in (7,8,9,10,11,13,14):
                    group[col]=round(group[col]+item[col],5)
    rows.extend(groups.values())
    writer.writerows(sorted(rows))
    return output.getvalue().encode("utf-8-sig")


def _export_targets(context):
    p = context.scene.flatfab_settings
    col = bpy.data.collections.get(p.output_collection)
    items = generated_objects(col) if col else []
    if p.export_scope == "SELECTED":
        selected = set(context.selected_objects)
        items = [o for o in items if o in selected or _source(o) in selected]
    return items


class FLATFAB_OT_bom(Operator,ExportHelper):
    bl_idname = "flatfab.bom"
    bl_label = "导出材料清单"
    filename_ext = ".csv"
    filter_glob: StringProperty(default="*.csv",options={"HIDDEN"})

    def execute(self,context):
        try:
            context.view_layer.update()
            objects = _export_targets(context)
            content = _bill(context.scene,objects)
            with open(bpy.path.ensure_ext(self.filepath,".csv"),"wb") as out:
                out.write(content)
        except Exception as exc:
            self.report({"ERROR"},str(exc)[:240])
            return {"CANCELLED"}
        self.report({"INFO"}, f"已导出 {len(objects)} 件材料清单")
        return {"FINISHED"}



class FLATFAB_OT_batch_export(Operator,ExportHelper):
    bl_idname = "flatfab.batch_export"
    bl_label = "分张导出 ZIP"
    bl_description = "按当前格式逐张导出，每张使用原材料宽高和独立原点，附 CSV 清单"
    filename_ext = ".zip"
    filter_glob: StringProperty(default="*.zip",options={"HIDDEN"})

    def execute(self,context):
        import tempfile
        import zipfile
        from pathlib import Path
        scene = context.scene
        p = scene.flatfab_settings
        try:
            context.view_layer.update()
            objects = _export_targets(context)
            _sheet_report(scene,objects)
            pages = _pages(scene,objects,_manufacturing_data(scene,objects))
            fmt = p.export_format
            if fmt=="PDF" and any(part["aux"] for item in pages.values() for part in item["parts"]):
                raise RuntimeError("独立标记线请使用 SVG 或 DXF 分张输出")
            export = {"SVG":export_svg,"DXF":export_dxf,"PDF":export_pdf}[fmt]
            target = Path(bpy.path.ensure_ext(self.filepath,".zip"))
            with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
                archive = Path(tmp)/"job.zip"
                with zipfile.ZipFile(archive,"w",compression=zipfile.ZIP_DEFLATED) as job:
                    job.writestr("BOM.csv",_bill(scene,objects))
                    for index, item in sorted(pages.items()):
                        material,thick = item["stock"]
                        stock = clean_name(material).strip(" .")[:48] or "stock"
                        name = f"S{index+1:03d}_{stock}_{thick:g}mm.{fmt.lower()}"
                        remnant=_multi(p) and p.reuse_offcut and index==0
                        page = {"width":p.offcut_w if remnant else p.sheet_width_mm,"height":p.offcut_h if remnant else p.sheet_height_mm,
                                "offset_x":-index*_pitch(p),"offset_y":0.0,"overflow":False}
                        file = Path(tmp)/name
                        export(str(file),p,item["parts"],page)
                        job.write(file,name)
                os.replace(archive,target)
        except Exception as exc:
            self.report({"ERROR"},str(exc)[:240])
            return {"CANCELLED"}
        scene.flatfab_last_result = f"已导出 {len(pages)} 张 {fmt} 及 BOM，共 {len(objects)} 件"
        self.report({"INFO"},scene.flatfab_last_result)
        return {"FINISHED"}



class FLATFAB_OT_utilization(Operator):
    bl_idname = "flatfab.utilization"
    bl_label = "计算材料利用率"
    bl_description = "按当前排版统计零件净面积，扣除孔洞，不包含切缝补偿"

    def execute(self,context):
        scene = context.scene
        p = scene.flatfab_settings
        collection = bpy.data.collections.get(p.output_collection)
        context.view_layer.update()
        try:
            pages = _sheet_report(scene, generated_objects(collection) if collection else [])
        except Exception as exc:
            p.usage_report = ""
            self.report({"WARNING"}, str(exc))
            return {"CANCELLED"}
        avg = sum(v["rate"] for v in pages.values())/len(pages)
        total = sum(v["area"] for v in pages.values())/1e6
        header = f"{len(pages)} 张 · {avg:.1f}% · {total:.4f} m²"
        lines = [header]
        for i,page in sorted(pages.items()):
            name,thick = page["stock"]
            lines.append(f"{i+1:02}  {name} {thick:g}mm  ·  {len(page['parts'])} 件  ·  {page['rate']:.1f}%")
        p.usage_report = json.dumps(lines,ensure_ascii=False)
        scene.flatfab_last_result = " / ".join(lines)
        self.report({"INFO"}, header)
        return {"FINISHED"}



def _nest_profile(unit, scene, fixed, turn, height):
    """Nominal, closed profiles in sheet-local millimetres."""
    factor = bu_to_mm(scene,1)
    profiles = []
    for obj in unit["members"]:
        if fixed:
            x0,y0 = unit["bounds"][:2]
            chains = [[(x-x0*factor,y-y0*factor) for x,y in c] for c in edge_chains_from_mesh(obj,scene)]
        else:
            chains = []
            for loop in _boundary_loops([tuple(e.vertices) for e in obj.data.edges]):
                points = [obj.data.vertices[i].co*factor for i in loop+[loop[0]]]
                chains.append([(height-v.y,v.x) if turn else (v.x,v.y) for v in points])
        profiles.append((obj.name,chains))
    return profiles


def _shift_profiles(profiles,x,y):
    return [(name,[[(a+x,b+y) for a,b in chain] for chain in chains]) for name,chains in profiles]


def _nested_fit(profiles, nearby, gap):
    # A crossing can have widely separated vertices. Check topology as well
    # as the minimum vertex-to-segment distance in both directions.
    for prior in nearby:
        for first,second in ((profiles,prior),(prior,profiles)):
            for _,chains in first:
                for chain in chains:
                    for pt in chain[:-1]:
                        for _,loops in second:
                            for loop in loops:
                                if any(_distance_point_segment2(pt,a,b) < gap-0.00001
                                       for a,b in zip(loop,loop[1:])):
                                    return False
        try:
            _validate_outlines(profiles+prior)
        except RuntimeError:
            return False
    return True


def _nest_axes(placed, axis, gap, limit):
    values = set()
    for profiles in placed:
        for _,chains in profiles:
            for chain in chains:
                coords = sorted(set(round(point[axis],5) for point in chain))
                if coords:
                    values.update((coords[0]+gap,coords[-1]+gap))
                    values.update(v+gap for v in coords[::max(1,len(coords)//10)])
    return sorted(x for x in values if 0 <= x < limit)[:40]



def _pack_many(scene, objects, preserve=False, initial=False):
    p = scene.flatfab_settings
    factor = bu_to_mm(scene, 1.0)
    kerf = max((_kerf(p,o) for o in objects),default=0) if p.use_kerf else 0.0
    border = max(p.sheet_margin_mm, kerf/2)
    gap = max(p.gap_mm, kerf+0.01)
    w, h = p.sheet_width_mm, p.sheet_height_mm
    units = build_layout_units(objects, p.use_lock_groups and not initial, p.use_name_lock_groups)
    units = sort_layout_units(units, p.sort_mode)
    pages = []
    if p.reuse_offcut:
        if p.offcut_w>w or p.offcut_h>h or min(p.offcut_w,p.offcut_h)<=2*border:
            raise RuntimeError("余料范围须在原板范围内且大于两侧边距")
        material=p.stock_name.strip()
        if not material:
            raise RuntimeError("请先指定余料的材料名称与实测厚度")
        if p.stock_color:
            material+=" · "+p.stock_color
        pages.append({"stock":(material,round(p.solidify_thickness_mm,3)),"rects":[],"placed":[]})
    plan = {}
    rotated = 0
    for unit in units:
        members = unit["members"]
        stock = {_stock_key(scene, obj) for obj in members}
        if len(stock) != 1:
            raise RuntimeError(f"{unit['name']} 锁组包含不同材料或板厚")
        key = stock.pop()
        fixed = preserve or bool(unit["lock"])
        obj = members[0]
        if fixed:
            width, height = unit["width"]*factor, unit["height"]*factor
        else:
            width, height = (v*factor for v in object_nominal_size_bu(scene,obj))
        choices = [(width,height,False)]
        if p.allow_rotate_90 and not fixed and _allowed(obj,"rotate"):
            choices.append((height,width,True))
        profiles = {t:_nest_profile(unit,scene,fixed,t,height) for _,_,t in choices} if p.contour_nesting else {}
        for index in range(len(pages)+1):
            if index == len(pages):
                pages.append({"stock":key,"rects":[],"placed":[]})
            page = pages[index]
            if page["stock"] != key:
                continue
            max_w,max_h=(p.offcut_w,p.offcut_h) if p.reuse_offcut and index==0 else (w,h)
            rects = page["rects"]
            xs = {border} | {r[2]+gap for r in rects}
            ys = {border} | {r[3]+gap for r in rects}
            if profiles:
                xs.update(_nest_axes(page["placed"],0,gap,w))
                ys.update(_nest_axes(page["placed"],1,gap,h))
            def candidates():
                for y in sorted(ys):
                    for x in sorted(xs):
                        for a,b,turn in choices:
                            if x+a > max_w-border+0.0001 or y+b > max_h-border+0.0001:
                                continue
                            conflicts = [i for i,(l,bottom,right,top) in enumerate(rects)
                                         if x+a+gap > l+1e-6 and y+b+gap > bottom+1e-6
                                         and x < right+gap-1e-6 and y < top+gap-1e-6]
                            if not conflicts or (profiles and _nested_fit(
                                    _shift_profiles(profiles[turn],x,y),
                                    [page["placed"][i] for i in conflicts],gap)):
                                yield x,y,a,b,turn
            placement = next(candidates(), None)
            if placement:
                break
        if placement is None:
            raise RuntimeError(f"{unit['name']} 单件或锁组放不下，请增大板材或缩小边距")
        x,y,a,b,turn = placement
        if profiles:
            page["placed"].append(_shift_profiles(profiles[turn],x,y))
        rects.append((x,y,x+a,y+b))
        x += index*_pitch(p)
        if fixed:
            dx,dy = x/factor-unit["bounds"][0], y/factor-unit["bounds"][1]
            for member in members:
                plan[member] = Matrix.Translation((dx,dy,0)) @ member.matrix_world
        else:
            rot = Matrix.Rotation(math.pi/2,4,'Z') if turn else Matrix.Identity(4)
            plan[obj] = Matrix.Translation(((x+(height if turn else 0))/factor,y/factor,0)) @ rot
            rotated += int(turn)

    originals = {obj:obj.matrix_world.copy() for obj in objects}
    try:
        for obj, matrix in plan.items():
            obj.matrix_world = matrix
        bpy.context.view_layer.update()
        _check_lines(scene, objects)
        _manufacturing_data(scene, objects)
    except Exception:
        for obj,matrix in originals.items():
            obj.matrix_world = matrix
        bpy.context.view_layer.update()
        raise
    groups = [unit for unit in units if unit["lock"]]
    return {"objects":objects, "units":units, "overflow":[], "rotated_count":rotated,
            "group_count":len(groups), "locked_parts":sum(len(u["members"]) for u in groups),
            "sheets":sum(bool(page["rects"]) for page in pages)}


class FLATFAB_OT_match_stock(Operator):
    bl_idname="flatfab.match_stock"
    bl_label="按板厚匹配"
    bl_description="按实测厚度匹配选中的未标记原板，精确到 0.001 mm。同厚多种、无匹配或已标记时跳过，不改几何。混合板厚请用多张排版"
    bl_options={"UNDO"}

    def execute(self,context):
        scene=context.scene
        p=scene.flatfab_settings
        plates=_selected_plates(context)
        if not plates or not p.stock_presets:
            self.report({"WARNING"},"请先保存或导入材料，再选中原板")
            return {"CANCELLED"}
        by_size={}
        for item in p.stock_presets:
            values=json.loads(item.values)
            by_size.setdefault(round(values["solidify_thickness_mm"],3),[]).append((item.name,values))
        applied=0
        skipped=[]
        context.view_layer.update()
        for obj in plates:
            if obj.get("flatfab_stock") or obj.library:
                skipped.append(obj.name+" 已标记或只读")
                continue
            try:
                frame=joint_plate_frame(obj,scene,p)
                size=round(bu_to_mm(scene,frame["thickness"]),3)
            except (RuntimeError,ValueError):
                skipped.append(obj.name+" 无法识别厚度")
                continue
            choices=by_size.get(size,[])
            if len(choices)!=1:
                reason="同厚多种" if choices else "无匹配"
                skipped.append(f"{obj.name} {size:g} mm {reason}")
                continue
            name,values=choices[0]
            _clear_stock(obj)
            obj["flatfab_stock"]=name
            for key in STOCK_MARKS:
                if key in values:
                    obj["ff_"+key]=values[key]
            applied+=1
        message=f"匹配 {applied} 件，跳过 {len(skipped)} 件"
        if skipped:
            message+="。"+" / ".join(skipped)
        scene.flatfab_last_result=message
        self.report({"WARNING"} if skipped else {"INFO"},message[:220])
        return {"FINISHED"}



class FLATFAB_OT_set_stock(Operator):
    bl_idname = "flatfab.set_stock"
    bl_label = "标记材料"
    bl_description = "将当前名称、颜色、方向限制、切缝和价格写入全部选中原板，不改厚度。混合规格请分组选取，留空可清除标记"
    bl_options = {"UNDO"}

    def execute(self, context):
        objects = _selected_plates(context)
        if not objects:
            self.report({"WARNING"}, "请选择原板")
            return {"CANCELLED"}
        for obj in objects:
            if context.scene.flatfab_settings.stock_name.strip():
                _assign_stock(obj,context.scene.flatfab_settings)
            else:
                _clear_stock(obj)
        self.report({"INFO"}, f"已更新 {len(objects)} 件材料标记")
        return {"FINISHED"}



def arrange_preserve_orientation(scene, settings, objects):
    """Pack by translation only. Rotation, mirror, scale and lock-group offsets stay untouched."""
    units = build_layout_units(
        objects,
        use_lock_groups=settings.use_lock_groups,
        use_name_groups=settings.use_name_lock_groups,
    )
    units = sort_layout_units(units, settings.sort_mode)
    gap = mm_to_bu(scene, settings.gap_mm)

    if settings.use_sheet_size:
        sheet_w = mm_to_bu(scene, settings.sheet_width_mm)
        sheet_h = mm_to_bu(scene, settings.sheet_height_mm)
        margin = mm_to_bu(scene, settings.sheet_margin_mm)
        start_x = margin
        start_y = margin
        max_x = max(start_x, sheet_w - margin)
        max_y = max(start_y, sheet_h - margin)
        row_limit = max_x
    else:
        start_x = 0.0
        start_y = 0.0
        max_y = float("inf")
        row_limit = (
            mm_to_bu(scene, settings.row_width_mm)
            if settings.row_width_mm > 0.0
            else 0.0
        )

    if settings.square_packing:
        target_width = _square_row_width_from_sizes(
            [(unit["width"], unit["height"]) for unit in units], gap
        )
        if target_width > 0.0:
            row_limit = start_x + target_width
            if settings.use_sheet_size:
                row_limit = min(row_limit, max_x)

    cursor_x = start_x
    cursor_y = start_y
    row_height = 0.0
    overflow = []

    for unit in units:
        item_w = unit["width"]
        item_h = unit["height"]

        if row_limit > 0.0 and cursor_x > start_x and cursor_x + item_w > row_limit + 1.0e-9:
            cursor_x = start_x
            cursor_y += row_height + gap
            row_height = 0.0

        old_min_x, old_min_y = unit["bounds"][0], unit["bounds"][1]
        translate_unit(unit, cursor_x - old_min_x, cursor_y - old_min_y)

        if settings.use_sheet_size and (
            cursor_x + item_w > max_x + 1.0e-9
            or cursor_y + item_h > max_y + 1.0e-9
        ):
            overflow.append(unit["name"])

        cursor_x += item_w + gap
        row_height = max(row_height, item_h)

    locked_units = [unit for unit in units if unit["lock"]]
    locked_parts = sum(len(unit["members"]) for unit in locked_units)
    return {
        "units": units,
        "overflow": overflow,
        "group_count": len(locked_units),
        "locked_parts": locked_parts,
    }


def transform_objects_about_selection_center(objects, transform_2d):
    """Apply a world-space 2D transform around the selected set's bbox center."""
    if not objects:
        return
    b = combined_world_xy_bounds_bu(objects)
    cx = (b[0] + b[2]) * 0.5
    cy = (b[1] + b[3]) * 0.5
    to_origin = Matrix.Translation(Vector((-cx, -cy, 0.0)))
    back = Matrix.Translation(Vector((cx, cy, 0.0)))
    matrix = back @ transform_2d @ to_origin
    for obj in objects:
        obj.matrix_world = matrix @ obj.matrix_world


def mirror_objects_world(objects, axis):
    reflect = Matrix.Identity(4)
    if axis == "X":
        reflect[0][0] = -1.0
    else:
        reflect[1][1] = -1.0
    transform_objects_about_selection_center(objects, reflect)


def rotate_objects_world(objects, radians):
    rotate = Matrix.Rotation(radians, 4, "Z")
    transform_objects_about_selection_center(objects, rotate)


def sort_layout_objects(scene, objects, sort_mode):
    def size(obj):
        return object_nominal_size_bu(scene, obj)

    if sort_mode == "NAME":
        return sorted(objects, key=lambda obj: obj.name.casefold())
    if sort_mode == "AREA_DESC":
        return sorted(objects, key=lambda obj: size(obj)[0] * size(obj)[1], reverse=True)
    if sort_mode == "LONG_DESC":
        return sorted(objects, key=lambda obj: max(size(obj)), reverse=True)
    return list(objects)


def set_part_transform(obj, x, y, width, height, rotate_90=False):
    if rotate_90:
        # Local geometry begins at (0,0). +90° rotates it to x=[-h,0], y=[0,w].
        # Offset by +height so its lower-left bounds land on (x,y).
        obj.location = (x + height, y, 0.0)
        obj.rotation_euler = (0.0, 0.0, math.radians(90.0))
    else:
        obj.location = (x, y, 0.0)
        obj.rotation_euler = (0.0, 0.0, 0.0)
    obj.scale = (1.0, 1.0, 1.0)


def arrange_objects(scene, settings, objects):
    """Shelf packing using bounding rectangles, optional 90-degree rotation."""
    objects = sort_layout_objects(scene, objects, settings.sort_mode)
    gap = mm_to_bu(scene, settings.gap_mm)

    if settings.use_sheet_size:
        sheet_w = mm_to_bu(scene, settings.sheet_width_mm)
        sheet_h = mm_to_bu(scene, settings.sheet_height_mm)
        margin = mm_to_bu(scene, settings.sheet_margin_mm)
        start_x = margin
        start_y = margin
        max_x = max(start_x, sheet_w - margin)
        max_y = max(start_y, sheet_h - margin)
        row_limit = max_x
    else:
        start_x = 0.0
        start_y = 0.0
        max_y = float("inf")
        row_limit = (
            mm_to_bu(scene, settings.row_width_mm)
            if settings.row_width_mm > 0.0
            else 0.0
        )

    if settings.square_packing:
        target_width = _square_row_width_from_sizes(
            [object_nominal_size_bu(scene, obj) for obj in objects], gap
        )
        if target_width > 0.0:
            row_limit = start_x + target_width
            if settings.use_sheet_size:
                row_limit = min(row_limit, max_x)

    cursor_x = start_x
    cursor_y = start_y
    row_height = 0.0
    overflow = []
    rotated_count = 0

    for obj in objects:
        width, height = object_nominal_size_bu(scene, obj)
        rotate = False

        def fits_in_row(w):
            return row_limit <= 0.0 or cursor_x + w <= row_limit + 1.0e-9

        # If the part cannot fit in the remaining width but its 90° orientation can,
        # use rotation before deciding to start a new row.
        if _allowed(obj,"rotate") and settings.allow_rotate_90 and not fits_in_row(width) and fits_in_row(height):
            rotate = True

        item_w, item_h = (height, width) if rotate else (width, height)

        if row_limit > 0.0 and cursor_x > start_x and cursor_x + item_w > row_limit + 1.0e-9:
            cursor_x = start_x
            cursor_y += row_height + gap
            row_height = 0.0

            # Re-evaluate orientation in a fresh row. Prefer the orientation that fits.
            rotate = False
            if _allowed(obj,"rotate") and settings.allow_rotate_90:
                avail = row_limit - start_x
                normal_fits = width <= avail + 1.0e-9
                rotated_fits = height <= avail + 1.0e-9
                if not normal_fits and rotated_fits:
                    rotate = True
                elif normal_fits and rotated_fits and height < width:
                    # Prefer smaller packed width only when it also does not increase row height badly.
                    rotate = height < width and width <= max(height * 1.8, height + gap)

            item_w, item_h = (height, width) if rotate else (width, height)

        set_part_transform(obj, cursor_x, cursor_y, width, height, rotate)
        if rotate:
            rotated_count += 1

        if settings.use_sheet_size:
            if (
                cursor_x + item_w > max_x + 1.0e-9
                or cursor_y + item_h > max_y + 1.0e-9
            ):
                overflow.append(obj.name)

        cursor_x += item_w + gap
        row_height = max(row_height, item_h)

    return {
        "objects": objects,
        "overflow": overflow,
        "rotated_count": rotated_count,
    }


def enabled_bevel_objects(objects):
    result = []
    for obj in objects:
        if any(mod.type == "BEVEL" and mod.show_viewport for mod in obj.modifiers):
            result.append(obj.name)
    return result


# Display placement is independent of sheet-local manufacturing coordinates.
_VIEW_SHIFT = "ff_layout_view_shift"


def _layout_matrix(obj):
    matrix = obj.matrix_world.copy()
    if _VIEW_SHIFT in obj:
        dx, dy = obj[_VIEW_SHIFT]
        matrix[0][3] -= dx
        matrix[1][3] -= dy
    return matrix


def _show_at(obj, matrix, origin):
    placed = matrix.copy()
    placed[0][3] += origin.x
    placed[1][3] += origin.y
    obj.matrix_world = placed
    # Store the actual float32 displacement so a distant model does not round
    # sheet margins, marks or UV coordinates during a round trip.
    obj[_VIEW_SHIFT] = [placed[i][3] - matrix[i][3] for i in (0, 1)]


def _model_bounds(context):
    depsgraph = context.evaluated_depsgraph_get()
    points = []
    for obj in context.visible_objects:
        if obj.type != 'MESH' or any(obj.get(tag) for tag in (GENERATED_TAG, SHEET_TAG, JOINT_HELPER_TAG)):
            continue
        evaluated = obj.evaluated_get(depsgraph)
        if evaluated.type != 'MESH' or not evaluated.data.polygons:
            continue
        points.extend(evaluated.matrix_world @ Vector(v) for v in evaluated.bound_box)
    if points:
        return min(v.x for v in points), min(v.y for v in points), max(v.x for v in points), max(v.y for v in points)


def _repack_layout(scene, objects, preserve):
    settings = scene.flatfab_settings
    saved = [(o, o.matrix_world.copy(), list(o.get(_VIEW_SHIFT, (0, 0)))) for o in objects]
    try:
        for obj in objects:
            obj.matrix_world = _layout_matrix(obj)
            obj[_VIEW_SHIFT] = [0., 0.]
        bpy.context.view_layer.update()
        if _multi(settings):
            return _pack_many(scene, objects, preserve=preserve)
        arrange = arrange_preserve_orientation if preserve else arrange_objects
        return arrange(scene, settings, objects)
    except Exception:
        for obj, matrix, shift in saved:
            obj.matrix_world = matrix
            obj[_VIEW_SHIFT] = shift
        bpy.context.view_layer.update()
        raise


def _frame_layout(context, collection, fresh=False):
    scene = context.scene
    settings = scene.flatfab_settings
    context.view_layer.update()
    if collection is None:
        return
    flats = generated_objects(collection)
    if not flats:
        remove_sheet_preview(collection)
        return
    origin = Vector((*flats[0].get(_VIEW_SHIFT, (0., 0.)), 0.))
    x0,y0,x1,y1 = combined_world_xy_bounds_bu(flats)
    if settings.use_sheet_size:
        x0, y0 = min(x0, origin.x), min(y0, origin.y)
        pitch = mm_to_bu(scene, _pitch(settings))
        last = max(0, math.floor((x1-origin.x)/pitch)) if _multi(settings) else 0
        x1 = max(x1, origin.x + last*pitch + mm_to_bu(scene,settings.sheet_width_mm))
        y1 = max(y1, origin.y + mm_to_bu(scene,settings.sheet_height_mm))
    else:
        pad = mm_to_bu(scene, 5)
        x0,y0,x1,y1 = x0-pad,y0-pad,x1+pad,y1+pad
    model = _model_bounds(context)
    if model:
        left,bottom,right,top = model
        gap = mm_to_bu(scene, 20)
        if fresh or (x0 < right+gap*.999 and x1 > left and y0 < top and y1 > bottom):
            origin.x += right + gap - x0
            origin.y += (bottom+top-y0-y1)*.5
            for obj in flats:
                _show_at(obj, _layout_matrix(obj), origin)
            context.view_layer.update()
    create_sheet_preview(scene, settings)



def create_sheet_preview(scene, settings):
    collection = get_or_create_collection(
        scene, settings.output_collection.strip() or "FLAT_LAYOUT"
    )
    remove_sheet_preview(collection)

    flats = generated_objects(collection)
    if not flats and not settings.use_sheet_size:
        return None
    origin = Vector((*flats[0].get(_VIEW_SHIFT, (0., 0.)), 0.)) if flats else Vector((0,0,0))
    if settings.use_sheet_size:
        w = mm_to_bu(scene, settings.sheet_width_mm)
        h = mm_to_bu(scene, settings.sheet_height_mm)
    else:
        x0,y0,x1,y1 = combined_world_xy_bounds_bu(flats)
        pad = mm_to_bu(scene, 5)
        origin = Vector((x0-pad, y0-pad, 0))
        w,h = x1-x0+2*pad, y1-y0+2*pad
    coords = [(0.0, 0.0, 0.0), (w, 0.0, 0.0), (w, h, 0.0), (0.0, h, 0.0)]
    edges = [(0, 1), (1, 2), (2, 3), (3, 0)]
    if _multi(settings):
        step = mm_to_bu(scene, _pitch(settings))
        indices = sorted({0} | {max(0, int((object_world_xy_bounds_bu(o)[0]-origin.x+0.0001*step)/step))
                                 for o in generated_objects(collection)})
        coords = [(x+i*step,y,z) for i in indices for x,y,z in coords]
        edges = [(a+i*4,b+i*4) for i in range(len(indices)) for a,b in edges]
    mesh = bpy.data.meshes.new(f"{SHEET_OBJECT_NAME}_MESH")
    mesh.from_pydata(coords, edges, [])
    mesh.update()
    obj = bpy.data.objects.new(SHEET_OBJECT_NAME, mesh)
    obj[SHEET_TAG] = True
    obj.location = origin
    obj.hide_select = True
    obj.hide_render = True
    obj["flatfab_sheet_width_mm"] = bu_to_mm(scene,w)
    obj["flatfab_sheet_height_mm"] = bu_to_mm(scene,h)
    obj.display_type = "WIRE"
    obj.show_in_front = True
    collection.objects.link(obj)
    return obj


def world_xy_bounds_mm(scene, objects):
    points = []
    for obj in objects:
        if obj.type != "MESH":
            continue
        mw = obj.matrix_world
        for v in obj.data.vertices:
            p = mw @ v.co
            points.append((bu_to_mm(scene, p.x), bu_to_mm(scene, p.y)))
    if not points:
        return None
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


# -----------------------------------------------------------------------------
# Export geometry helpers
# -----------------------------------------------------------------------------


def edge_chains_from_mesh(obj, scene):
    """Return edge chains in layout XY, millimeters. Closed chains repeat first point."""
    mesh = obj.data
    mw = _layout_matrix(obj)
    coords = {
        i: (bu_to_mm(scene, (mw @ v.co).x), bu_to_mm(scene, (mw @ v.co).y))
        for i, v in enumerate(mesh.vertices)
    }

    adjacency = {i: [] for i in coords}
    unused = set()
    for edge in mesh.edges:
        a, b = edge.vertices
        key = (a, b) if a < b else (b, a)
        unused.add(key)
        adjacency.setdefault(a, []).append(b)
        adjacency.setdefault(b, []).append(a)

    chains = []

    def take_edge(a, b):
        key = (a, b) if a < b else (b, a)
        if key in unused:
            unused.remove(key)
            return True
        return False

    # Open chains / branches first.
    starts = [i for i, nbs in adjacency.items() if len(nbs) != 2 and len(nbs) > 0]
    for start in starts:
        for nb in list(adjacency[start]):
            key = (start, nb) if start < nb else (nb, start)
            if key not in unused:
                continue
            chain = [start]
            prev = None
            cur = start
            nxt = nb
            while True:
                if not take_edge(cur, nxt):
                    break
                chain.append(nxt)
                prev, cur = cur, nxt
                candidates = [
                    x
                    for x in adjacency.get(cur, [])
                    if x != prev
                    and ((cur, x) if cur < x else (x, cur)) in unused
                ]
                if len(candidates) != 1:
                    break
                nxt = candidates[0]
            if len(chain) >= 2:
                chains.append([coords[i] for i in chain])

    # Remaining components should usually be closed loops.
    while unused:
        a, b = next(iter(unused))
        chain = [a]
        prev = None
        cur = a
        nxt = b
        while True:
            if not take_edge(cur, nxt):
                break
            chain.append(nxt)
            prev, cur = cur, nxt
            candidates = [
                x
                for x in adjacency.get(cur, [])
                if x != prev
                and ((cur, x) if cur < x else (x, cur)) in unused
            ]
            if not candidates:
                break
            nxt = candidates[0]
            if nxt == chain[0]:
                if take_edge(cur, nxt):
                    chain.append(nxt)
                break
        if len(chain) >= 2:
            chains.append([coords[i] for i in chain])

    return chains


def export_object_data(scene, objects):
    data = []
    for obj in objects:
        chains = edge_chains_from_mesh(obj, scene)
        if not chains:
            continue
        pts = [p for chain in chains for p in chain]
        min_x = min(p[0] for p in pts)
        min_y = min(p[1] for p in pts)
        max_x = max(p[0] for p in pts)
        max_y = max(p[1] for p in pts)
        data.append(
            {
                "name": obj.name,
                "marks": _mark_positions(scene,obj),
                "aux": _aux_lines(scene,obj),
                "pairs": [x[0] for x in _pairs(scene,_source(obj))],
                "code": _source(obj).get(PART_CODE,"") if _source(obj) else "",
                "source": _source_name(obj),
                "chains": chains,
                "bbox": (min_x, min_y, max_x, max_y),
                "center": ((min_x + max_x) * 0.5, (min_y + max_y) * 0.5),
            }
        )
    return data


def _offset_contour(chain, amount):
    """Offset a simple closed polyline in mm. Refuse collapsed corners."""
    pts = chain[:-1]
    area = _poly_area2(pts)
    if abs(area) < 1e-8:
        raise RuntimeError("轮廓面积不足，无法补偿")
    delta = amount if area > 0 else -amount
    directions = []
    for i, (x,y) in enumerate(pts):
        dx, dy = x - pts[i-1][0], y - pts[i-1][1]
        length = math.hypot(dx,dy)
        if length < 1e-8:
            raise RuntimeError("补偿前发现零长边")
        directions.append((dx/length,dy/length))
    result = []
    for i, (x,y) in enumerate(pts):
        ux, uy = directions[i]
        vx, vy = directions[(i+1) % len(pts)]
        divisor = 1 + ux*vx + uy*vy
        if divisor < 0.03125:
            raise RuntimeError("尖角过小，无法可靠补偿")
        result.append((x + (uy+vy)*delta/divisor, y - (ux+vx)*delta/divisor))
    for i, (x,y) in enumerate(result):
        dx,dy = directions[i]
        if (x-result[i-1][0])*dx + (y-result[i-1][1])*dy <= 0.0001:
            raise RuntimeError("切缝过大，补偿会吞掉细节或使槽口闭合")
    if _poly_area2(result)*area <= 0:
        raise RuntimeError("切缝过大，轮廓已退化")
    return result + [result[0]]


def _contour_depths(chains):
    return [sum(_point_in_poly2(chain[0],other) for other in chains if other is not chain)
            for chain in chains]


def _manufacturing_data(scene, objects):
    settings = scene.flatfab_settings
    data = export_object_data(scene, objects)
    if settings.use_kerf:
        for flat,part in zip(objects,data):
            radius = _kerf(settings,flat)/2
            if radius<=0:
                raise RuntimeError(f"{flat.name} 请填写切缝全宽，或关闭补偿")
            depths = _contour_depths(part["chains"])
            try:
                shifted = [_offset_contour(chain, -radius if depth % 2 else radius)
                           for chain,depth in zip(part["chains"],depths)]
                if _contour_depths(shifted) != depths:
                    raise RuntimeError("补偿改变了轮廓的包含关系")
            except RuntimeError as exc:
                raise RuntimeError(f"{part['name']}  {exc}") from exc
            part["chains"] = shifted
        _validate_outlines([(d["name"],d["chains"]) for d in data])
    for part in data:
        x0,y0,x1,y1=part["bbox"]
        for x,y,r in part["marks"]:
            if x-r<x0-.001 or y-r<y0-.001 or x+r>x1+.001 or y+r>y1+.001:
                raise RuntimeError(f"{part['name']} 沉头标记超出板件范围")
        for layer,line in part["aux"]:
            if any(not (x0-.001<=x<=x1+.001 and y0-.001<=y<=y1+.001) for x,y in line):
                raise RuntimeError(f"{part['name']} {layer} 标记越出零件外接框，请重新定位")
    if _multi(settings) or (settings.use_sheet_size and settings.export_page_mode=="SHEET"):
        checked=_pages(scene,objects,data)
        if not _multi(settings) and any(checked):
            raise RuntimeError("刀线越出单张板材")
    return data


def compute_export_page(settings, object_data):
    pts = [p for d in object_data for chain in d["chains"] for p in chain]
    if not pts:
        raise RuntimeError("没有可导出的轮廓")

    min_x = min(p[0] for p in pts)
    min_y = min(p[1] for p in pts)
    max_x = max(p[0] for p in pts)
    max_y = max(p[1] for p in pts)
    margin = settings.export_margin_mm

    if settings.export_page_mode == "SHEET":
        # Manufacturing sheet mode must preserve the exact Blender XY placement.
        # This is critical after manual rotation/mirror/locked-group positioning.
        page_w = settings.sheet_width_mm
        if _multi(settings):
            page_w += max(0, int(max_x // _pitch(settings))) * _pitch(settings)
        page_h = settings.sheet_height_mm
        offset_x = 0.0
        offset_y = 0.0
        overflow = (
            min_x < -0.0001
            or min_y < -0.0001
            or max_x > page_w + 0.0001
            or max_y > page_h + 0.0001
        )
    else:
        page_w = (max_x - min_x) + margin * 2.0
        page_h = (max_y - min_y) + margin * 2.0
        offset_x = margin - min_x
        offset_y = margin - min_y
        overflow = False

    if page_w <= 0.0 or page_h <= 0.0:
        raise RuntimeError("导出页面尺寸无效")

    return {
        "width": page_w,
        "height": page_h,
        "offset_x": offset_x,
        "offset_y": offset_y,
        "overflow": overflow,
        "source_bbox": (min_x, min_y, max_x, max_y),
    }


def project_source_local_to_flat(rows, co):
    row_x, row_y = rows
    x = row_x[0] * co.x + row_x[1] * co.y + row_x[2] * co.z + row_x[3]
    y = row_y[0] * co.x + row_y[1] * co.y + row_y[2] * co.z + row_y[3]
    return Vector((x, y, 0.0))


def write_layout_uv(source_obj, flat_obj, rows, scene, page):
    """Write UVs on the original plate model so one full-page layout texture aligns exactly."""
    if source_obj.type != "MESH":
        raise RuntimeError("源物体不是 Mesh")

    # Linked duplicates need different UV positions on the atlas, so make the
    # processed object single-user before modifying its mesh UV data.
    if source_obj.data.users > 1:
        source_obj.data = source_obj.data.copy()

    mesh = source_obj.data
    if not mesh.loops:
        raise RuntimeError("源网格没有可写入 UV 的面")

    uv_layer = mesh.uv_layers.get(UV_MAP_NAME)
    if uv_layer is None:
        uv_layer = mesh.uv_layers.new(name=UV_MAP_NAME)

    try:
        mesh.uv_layers.active = uv_layer
        uv_layer.active_render = True
    except Exception:
        pass

    width = page["width"]
    height = page["height"]
    ox = page["offset_x"]
    oy = page["offset_y"]
    min_u = float("inf")
    min_v = float("inf")
    max_u = float("-inf")
    max_v = float("-inf")

    # Blender 4.2+ exposes UV coordinates as Float2 corner attributes. Keep a
    # legacy fallback so the same add-on remains usable on nearby versions.
    modern_uv = getattr(uv_layer, "uv", None)
    legacy_uv = getattr(uv_layer, "data", None)

    layout_matrix = _layout_matrix(flat_obj)
    for loop in mesh.loops:
        co = mesh.vertices[loop.vertex_index].co
        flat_local = project_source_local_to_flat(rows, co)
        world = layout_matrix @ flat_local
        u = (bu_to_mm(scene, world.x) + ox) / width
        v = (bu_to_mm(scene, world.y) + oy) / height

        if modern_uv is not None:
            modern_uv[loop.index].vector = (u, v)
        elif legacy_uv is not None:
            legacy_uv[loop.index].uv = (u, v)
        else:
            raise RuntimeError("当前 Blender 版本无法访问 UV 数据")

        min_u = min(min_u, u)
        min_v = min(min_v, v)
        max_u = max(max_u, u)
        max_v = max(max_v, v)

    mesh.update()
    return (min_u, min_v, max_u, max_v)


def get_projection_rows_for_uv(flat_obj, source_obj, depsgraph, scene, settings):
    rows = projection_rows_from_flat(flat_obj)
    if rows is not None:
        return rows, False

    # Compatibility with layouts created by FlatFab 1.4.x: rebuild the same
    # affine projection once, then store it on the flat outline for future use.
    projection = build_flat_projection_geometry(source_obj, depsgraph, scene, settings)
    store_projection_metadata(flat_obj, projection)
    return (projection["row_x"], projection["row_y"]), True


def transformed_chain(chain, page):
    ox, oy = page["offset_x"], page["offset_y"]
    return [(x + ox, y + oy) for x, y in chain]


def ensure_extension(filepath, fmt):
    ext = "." + fmt.lower()
    root, current = os.path.splitext(filepath)
    if current.lower() == ext:
        return filepath
    if current.lower() in {".svg", ".dxf", ".pdf"}:
        return root + ext
    return filepath + ext


def _cut_groups(data, settings):
    if not settings.split_cuts:
        yield "CUT", data
        return
    groups = {"CUT_INNER":[], "CUT_OUTER":[]}
    for part in data:
        depths = _contour_depths(part["chains"])
        for layer, parity in (("CUT_INNER",1),("CUT_OUTER",0)):
            chains = [c for c,d in zip(part["chains"],depths) if d%2 == parity]
            if chains:
                groups[layer].append(dict(part,chains=chains))
    for layer, parts in groups.items():
        if parts:
            yield layer, parts


def _svg_color(value):
    return "#" + "".join(f"{round(c*255):02x}" for c in value)



def export_svg(filepath, settings, object_data, page):
    width = page["width"]
    height = page["height"]
    stroke = max(settings.export_line_width_mm, 0.001)
    lines = [
        '<?xml version="1.0" encoding="UTF-8" standalone="no"?>',
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.6f}mm" '
            f'height="{height:.6f}mm" viewBox="0 0 {width:.6f} {height:.6f}">'
        ),
        "  <title>FlatFab 1:1 Manufacturing Layout</title>",
        "  <desc>Coordinates use millimeters. Print/import at 100% / 1:1.</desc>",
    ]

    if settings.export_sheet_border:
        lines.append(
            f'  <rect id="sheet-border" x="0" y="0" width="{width:.6f}" height="{height:.6f}" '
            f'fill="none" stroke="{_svg_color(settings.sheet_color)}" stroke-width="{settings.sheet_width:.6f}" />'
        )

    for part in object_data:
        for x,y,r in part.get("marks",[]):
            lines.append(f'<circle class="MARK" cx="{x+page["offset_x"]:.6f}" cy="{height-y-page["offset_y"]:.6f}" r="{r:.6f}" stroke="{_svg_color(settings.mark_color)}" fill="none" stroke-width="{settings.mark_width:.6f}"/>')
    for layer in ("SCORE","GUIDE","MARK","ENGRAVE"):
        segments=[pts for part in object_data for kind,pts in part.get("aux",[]) if kind==layer]
        if segments:
            color=_svg_color(getattr(settings,layer.lower()+"_color"))
            pen=getattr(settings,layer.lower()+"_width")
            lines.append(f'<g id="{layer}" stroke="{color}" fill="none" stroke-width="{pen:.4f}">')
            for pts in segments:
                (x,y),(u,v)=transformed_chain(pts,page)
                lines.append(f'<line x1="{x:.6f}" y1="{height-y:.6f}" x2="{u:.6f}" y2="{height-v:.6f}"/>')
            lines.append("</g>")
    for layer, parts in _cut_groups(object_data,settings):
        color = "black"
        pen = stroke
        if settings.split_cuts:
            color = _svg_color(settings.inner_color if layer == "CUT_INNER" else settings.outer_color)
            if layer == "CUT_INNER":
                pen = settings.inner_width
        group = layer if settings.split_cuts else "cut"
        lines.append(f'  <g id="{group}" fill="none" stroke="{color}" stroke-width="{pen:.6f}" '
                     'stroke-linecap="butt" stroke-linejoin="miter">')
        for d in parts:
            safe_id = html.escape(clean_name(d["name"]), quote=True)
            if settings.split_cuts:
                safe_id = layer + "_" + safe_id
            lines.append(f'    <g id="{safe_id}" data-source="{html.escape(d["source"], quote=True)}">')
            for chain in d["chains"]:
                tchain = transformed_chain(chain, page)
                if not tchain:
                    continue
                cmd = [f"M {tchain[0][0]:.6f},{height - tchain[0][1]:.6f}"]
                for x, y in tchain[1:]:
                    cmd.append(f"L {x:.6f},{height - y:.6f}")
                if len(tchain) > 2 and tchain[0] == tchain[-1]:
                    cmd.append("Z")
                lines.append(f'      <path d="{" ".join(cmd)}" />')
            lines.append("    </g>")
        lines.append("  </g>")

    if settings.export_labels:
        font_size = settings.label_size_mm
        lines.append(
            f'  <g id="engrave-labels" fill="{_svg_color(settings.engrave_color)}" stroke="none" '
            f'font-family="sans-serif" font-size="{font_size:.6f}mm" text-anchor="middle">'
        )
        for d in object_data:
            cx = d["center"][0] + page["offset_x"]
            cy = height - (d["center"][1] + page["offset_y"])
            label = html.escape(_part_label(d, settings))
            lines.append(f'    <text x="{cx:.6f}" y="{cy:.6f}">{label}</text>')
        lines.append("  </g>")

    lines.append("</svg>")
    with open(filepath, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))


def dxf_pair(code, value):
    return f"{code}\n{value}\n"


def export_dxf(filepath, settings, object_data, page):
    out = []
    add = out.append
    add(dxf_pair(0, "SECTION")); add(dxf_pair(2, "HEADER"))
    add(dxf_pair(9, "$ACADVER")); add(dxf_pair(1, "AC1015"))
    add(dxf_pair(9, "$INSUNITS")); add(dxf_pair(70, 4))  # millimeters
    add(dxf_pair(9, "$MEASUREMENT")); add(dxf_pair(70, 1))
    add(dxf_pair(0, "ENDSEC"))

    add(dxf_pair(0, "SECTION")); add(dxf_pair(2, "TABLES"))
    layers = [("0",7),("ENGRAVE",3),("SHEET",8)]
    if settings.split_cuts:
        layers.extend([("CUT_INNER",settings.inner_aci),("CUT_OUTER",settings.outer_aci),
                       ("MARK",4),("SCORE",5),("GUIDE",9)])
    else:
        layers.append(("CUT",7))
    if not settings.split_cuts and any(d.get("marks") for d in object_data):
        layers.append(("MARK",4))
    for layer in sorted({k for d in object_data for k,_ in d.get("aux",[])}):
        if layer not in dict(layers):
            layers.append((layer,7))
    layers=[(k,getattr(settings,k.lower()+"_aci",v)) for k,v in layers]
    add(dxf_pair(0, "TABLE")); add(dxf_pair(2, "LAYER")); add(dxf_pair(70, len(layers)))
    for layer_name, color in layers:
        add(dxf_pair(0, "LAYER"))
        add(dxf_pair(100, "AcDbSymbolTableRecord"))
        add(dxf_pair(100, "AcDbLayerTableRecord"))
        add(dxf_pair(2, layer_name)); add(dxf_pair(70, 0)); add(dxf_pair(62, color)); add(dxf_pair(6, "CONTINUOUS"))
        width=getattr(settings,layer_name.lower()+"_width",settings.inner_width if layer_name=="CUT_INNER" else settings.export_line_width_mm)
        weights=(0,5,9,13,15,18,20,25,30,35,40,50,53,60,70,80,90,100,106,120,140,158,200,211)
        add(dxf_pair(370,min(weights,key=lambda w:abs(w-width*100))))
    add(dxf_pair(0, "ENDTAB")); add(dxf_pair(0, "ENDSEC"))

    add(dxf_pair(0, "SECTION")); add(dxf_pair(2, "ENTITIES"))

    def polyline(layer, chain, apply_page_transform=True):
        tchain = transformed_chain(chain, page) if apply_page_transform else list(chain)
        if not tchain:
            return
        closed = len(tchain) > 2 and tchain[0] == tchain[-1]
        pts = tchain[:-1] if closed else tchain
        add(dxf_pair(0, "LWPOLYLINE"))
        add(dxf_pair(100, "AcDbEntity")); add(dxf_pair(8, layer))
        add(dxf_pair(100, "AcDbPolyline")); add(dxf_pair(90, len(pts))); add(dxf_pair(70, 1 if closed else 0))
        for x, y in pts:
            add(dxf_pair(10, f"{x:.6f}")); add(dxf_pair(20, f"{y:.6f}"))

    for part in object_data:
        for layer,pts in part.get("aux",[]):
            polyline(layer,pts)
    for layer, parts in _cut_groups(object_data, settings):
        for d in parts:
            for chain in d["chains"]:
                polyline(layer, chain)

    for part in object_data:
        for x,y,r in part.get("marks",[]):
            add(dxf_pair(0,"CIRCLE")); add(dxf_pair(100,"AcDbEntity")); add(dxf_pair(8,"MARK"))
            add(dxf_pair(100,"AcDbCircle")); add(dxf_pair(10,x+page["offset_x"]))
            add(dxf_pair(20,y+page["offset_y"])); add(dxf_pair(40,r))

    if settings.export_sheet_border:
        w, h = page["width"], page["height"]
        polyline("SHEET", [(0, 0), (w, 0), (w, h), (0, h), (0, 0)], apply_page_transform=False)

    if settings.export_labels:
        for d in object_data:
            cx = d["center"][0] + page["offset_x"]
            cy = d["center"][1] + page["offset_y"]
            # DXF R2000 TEXT codepages vary by reader. Keep UTF-8 source string;
            # modern readers usually preserve it, while laser software may ignore text.
            txt = _part_label(d, settings).replace("\n", " ").replace("\r", " ")
            add(dxf_pair(0, "TEXT")); add(dxf_pair(100, "AcDbEntity")); add(dxf_pair(8, "ENGRAVE"))
            add(dxf_pair(100, "AcDbText")); add(dxf_pair(10, f"{cx:.6f}")); add(dxf_pair(20, f"{cy:.6f}")); add(dxf_pair(30, "0.0"))
            add(dxf_pair(40, f"{settings.label_size_mm:.6f}")); add(dxf_pair(1, txt))

    add(dxf_pair(0, "ENDSEC")); add(dxf_pair(0, "EOF"))
    with open(filepath, "w", encoding="utf-8", newline="\n") as f:
        f.write("".join(out))


def pdf_escape_text(text):
    # Built-in Helvetica cannot represent arbitrary Unicode without embedding a font.
    # Keep PDF self-contained and dependency-free by replacing unsupported characters.
    ascii_text = text.encode("latin-1", "replace").decode("latin-1")
    return ascii_text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


def build_pdf_bytes(page_w_pt, page_h_pt, content_bytes):
    objects = []
    objects.append(b"<< /Type /Catalog /Pages 2 0 R >>")
    objects.append(b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>")
    objects.append(
        (
            f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {page_w_pt:.6f} {page_h_pt:.6f}] "
            f"/Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>"
        ).encode("ascii")
    )
    objects.append(
        b"<< /Length " + str(len(content_bytes)).encode("ascii") + b" >>\nstream\n" + content_bytes + b"\nendstream"
    )
    objects.append(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>")

    data = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = [0]
    for idx, obj in enumerate(objects, start=1):
        offsets.append(len(data))
        data.extend(f"{idx} 0 obj\n".encode("ascii"))
        data.extend(obj)
        data.extend(b"\nendobj\n")

    xref = len(data)
    data.extend(f"xref\n0 {len(objects) + 1}\n".encode("ascii"))
    data.extend(b"0000000000 65535 f \n")
    for off in offsets[1:]:
        data.extend(f"{off:010d} 00000 n \n".encode("ascii"))
    data.extend(
        (
            f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\n"
            f"startxref\n{xref}\n%%EOF\n"
        ).encode("ascii")
    )
    return bytes(data)


def export_pdf(filepath, settings, object_data, page):
    page_w_pt = mm_to_pt(page["width"])
    page_h_pt = mm_to_pt(page["height"])
    if page_w_pt > 14400.0 or page_h_pt > 14400.0:
        raise RuntimeError("PDF 页面超过传统 200 英寸 / 14400 pt 限制；请缩小板材页面或改用 SVG/DXF")

    content = []
    line_w = max(mm_to_pt(settings.export_line_width_mm), 0.01)
    content.append("q")
    content.append("0 G")
    content.append(f"{line_w:.6f} w")

    for d in object_data:
        for chain in d["chains"]:
            tchain = transformed_chain(chain, page)
            if len(tchain) < 2:
                continue
            x0, y0 = tchain[0]
            content.append(f"{mm_to_pt(x0):.6f} {mm_to_pt(y0):.6f} m")
            for x, y in tchain[1:]:
                content.append(f"{mm_to_pt(x):.6f} {mm_to_pt(y):.6f} l")
            if len(tchain) > 2 and tchain[0] == tchain[-1]:
                content.append("h")
            content.append("S")

    if settings.export_sheet_border:
        w, h = page_w_pt, page_h_pt
        content.append(f"0 0 m {w:.6f} 0 l {w:.6f} {h:.6f} l 0 {h:.6f} l h S")
    content.append("Q")

    if settings.export_labels:
        font_pt = mm_to_pt(settings.label_size_mm)
        for d in object_data:
            cx = mm_to_pt(d["center"][0] + page["offset_x"])
            cy = mm_to_pt(d["center"][1] + page["offset_y"])
            txt = pdf_escape_text(_part_label(d, settings))
            content.append("BT")
            content.append(f"/F1 {font_pt:.6f} Tf")
            content.append(f"{cx:.6f} {cy:.6f} Td")
            content.append(f"({txt}) Tj")
            content.append("ET")

    content_bytes = ("\n".join(content) + "\n").encode("latin-1", "replace")
    pdf = build_pdf_bytes(page_w_pt, page_h_pt, content_bytes)
    with open(filepath, "wb") as f:
        f.write(pdf)


# -----------------------------------------------------------------------------
# Settings
# -----------------------------------------------------------------------------


class FLATFAB_OT_initialize(Operator):
    bl_idname="flatfab.initialize"
    bl_label="初始化场景"
    bl_description="切换到公制厘米并添加一块 10 × 10 cm、厚 3 mm 的可编辑平板。保留已有对象和工程比例，重复点击会新增板件"
    bl_options={"REGISTER","UNDO"}

    @classmethod
    def poll(cls,context):
        return context.mode=="OBJECT"

    def execute(self,context):
        scene=context.scene
        p=scene.flatfab_settings
        units=scene.unit_settings
        units.system="METRIC"
        meshes=[o for o in scene.objects if o.type=="MESH"]
        if not meshes:
            units.scale_length=.01
        units.length_unit="CENTIMETERS"
        half=mm_to_bu(scene,50)
        thickness=mm_to_bu(scene,3)
        center=scene.cursor.location.copy()
        # Start at the cursor. Leave a small gap if an existing mesh occupies it.
        boxes=[]
        for obj in meshes:
            if obj.get(JOINT_HELPER_TAG) or not obj.visible_get():
                continue
            axes=list(zip(*(obj.matrix_world @ Vector(corner) for corner in obj.bound_box)))
            x,y,z=axes
            if min(z)<=center.z+thickness and max(z)>=center.z and min(y)<=center.y+half and max(y)>=center.y-half:
                boxes.append((min(x),max(x)))
        for left,right in sorted(boxes):
            if center.x+half>=left and center.x-half<=right:
                center.x=right+half+mm_to_bu(scene,10)
        mesh=bpy.data.meshes.new("板件 100 × 100 mm")
        mesh.from_pydata([(-half,-half,0),(half,-half,0),(half,half,0),(-half,half,0)],[],[(0,1,2,3)])
        mesh.update()
        board=bpy.data.objects.new("板件 100 × 100 × 3 mm",mesh)
        scene.collection.objects.link(board)
        board.location=center
        mod=board.modifiers.new("FlatFab Solidify","SOLIDIFY")
        mod.thickness=thickness
        mod.offset=1
        p.solidify_thickness_mm=3
        p.solidify_offset="POSITIVE"
        bpy.ops.object.select_all(action="DESELECT")
        board.select_set(True)
        context.view_layer.objects.active=board
        context.view_layer.update()
        scene.flatfab_last_result="已设置厘米，新增 10 × 10 cm 板件，厚 3 mm"
        self.report({"INFO"},scene.flatfab_last_result)
        return {"FINISHED"}



class FLATFAB_OT_set_scene_unit(Operator):
    bl_idname = "flatfab.set_scene_unit"
    bl_label = "设置板材单位"
    bl_description = "快速把场景设置为公制毫米或厘米"
    bl_options = {"REGISTER", "UNDO"}

    unit: EnumProperty(
        items=(("MM", "毫米", "毫米"), ("CM", "厘米", "厘米")),
        default="MM",
    )

    def execute(self, context):
        units = context.scene.unit_settings
        units.system = "METRIC"
        if self.unit == "CM":
            units.scale_length = 0.01
            units.length_unit = "CENTIMETERS"
            label = "厘米 (cm)"
        else:
            units.scale_length = 0.001
            units.length_unit = "MILLIMETERS"
            label = "毫米 (mm)"
        context.scene.flatfab_last_result = f"场景单位已设置为 {label}。已有连接如需保持当前参数含义，请执行重算。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_apply_solidify(Operator):
    bl_idname = "flatfab.apply_solidify"
    bl_label = "添加 / 更新实体化"
    bl_description = "给所有选中板材添加 Solidify；已有 Solidify 时直接更新厚度和偏移"
    bl_options = {"REGISTER", "UNDO"}

    @staticmethod
    def _local_thickness(obj, context, desired_world):
        try:
            world_verts, face_data = polygon_world_data(obj.data, obj.matrix_world)
            settings = context.scene.flatfab_settings
            axis = axis_from_mode(obj, face_data, settings.projection_mode, settings.angle_tolerance)
            if axis is None:
                return desired_world
            local_n = (obj.matrix_world.to_3x3().transposed() @ axis).normalized()
            scale = (obj.matrix_world.to_3x3() @ local_n).length
            if scale > 1.0e-12:
                return desired_world / scale
        except Exception:
            pass
        return desired_world

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        selected = [
            obj for obj in context.selected_objects
            if obj.type == "MESH"
            and not obj.get(GENERATED_TAG, False)
            and not obj.get(JOINT_HELPER_TAG, False)
        ]
        if not selected:
            self.report({"ERROR"}, "请先选择至少一个板材 Mesh")
            return {"CANCELLED"}

        desired_world = mm_to_bu(scene, settings.solidify_thickness_mm)
        offset = 1.0 if settings.solidify_offset == "POSITIVE" else -1.0
        added = updated = 0
        for obj in selected:
            mod = next((m for m in obj.modifiers if m.type == "SOLIDIFY"), None)
            if mod is None:
                mod = obj.modifiers.new(name="FlatFab Solidify", type="SOLIDIFY")
                added += 1
            else:
                updated += 1
            if settings.stock_name.strip():
                _assign_stock(obj,settings)
            _bevel_last(obj)
            mod.thickness = self._local_thickness(obj, context, desired_world)
            mod.offset = offset
            if hasattr(mod, "use_even_offset"):
                mod.use_even_offset = True
            if hasattr(mod, "use_quality_normals"):
                mod.use_quality_normals = True
            mod.show_viewport = True
            mod.show_render = True

        sign = "+1" if offset > 0 else "-1"
        scene.flatfab_last_result = (
            f"实体化：{len(selected)} 件，厚度 {settings.solidify_thickness_mm:g} mm，偏移 {sign}；"
            f"新增 {added} / 更新 {updated}。"
        )
        self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


BEVEL_NAME = "FlatFab Plate Bevel"


def _bevel_last(obj):
    index = obj.modifiers.find(BEVEL_NAME)
    if 0 <= index < len(obj.modifiers) - 1:
        obj.modifiers.move(index, len(obj.modifiers) - 1)


OUTLINE_RADIUS = "ff_outline_radius_mm"
OUTLINE_STATE = "ff_outline_state"
OUTLINE_ID = "ff_outline_id"


HOLES = "ff_hole_sets"
HOLE_FIELDS = ("hole_origin","nut_origin","hole_kind","hole_x","hole_y","hole_w","hole_h","hole_r","hole_angle",
               "hole_nx","hole_ny","hole_dx","hole_dy","hole_points","hole_mark","nut_edge","nut_spec","nut_width","nut_height","nut_depth","nut_bore")


def _hole_records(obj):
    return json.loads(obj.get(HOLES,"{}"))


def _hole_profile(q):
    kind = q["hole_kind"]
    x,y = q["hole_w"]/2, q["hole_h"]/2
    if kind in {"CIRCLE","SINK"}:
        return [(x*math.cos(i*math.pi/24),x*math.sin(i*math.pi/24)) for i in range(48)]
    if kind == "CUSTOM":
        try:
            points = [tuple(float(c) for c in pair.split(",")) for pair in q["hole_points"].split(";")]
            if not 3 <= len(points) <= 256 or any(len(pt)!=2 or not all(map(math.isfinite,pt)) for pt in points):
                raise ValueError()
        except ValueError:
            raise RuntimeError("自定义轮廓请填写 x,y;x,y;x,y 格式的坐标")
        if points[0]==points[-1]:
            points.pop()
        if len(points)<3 or abs(_poly_area2(points))<0.0001 or len(set(points))!=len(points):
            raise RuntimeError("轮廓退化或有重复点")
        return points
    rect = [(-x,-y),(x,-y),(x,y),(-x,y)]
    if kind == "RECT":
        return rect
    r = min(x,y) if kind == "SLOT" else q["hole_r"]
    if r > min(x,y):
        raise RuntimeError("圆角超过短边的一半")
    return [(pt.x,pt.y) for pt in _round_corners([Vector((a,b,0)) for a,b in rect],r)]


_HOLE_GRID = (
    (("TL","左上"),("TC","上中"),("TR","右上")),
    (("CL","左中"),("CENTER","中心"),("CR","右中")),
    (("BL","左下"),("BC","下中"),("BR","右下")),
)


def _hole_axes(obj, frame):
    # Use the first two in-plane local axes in XYZ order. The dominant
    # face normal may point either way even on two otherwise identical cubes.
    n = frame["n"]
    axes = [c.copy() for c in obj.matrix_world.to_3x3().col]
    normal = max(range(3), key=lambda i: abs(axes[i].normalized().dot(n)))
    axes.pop(normal)
    x = (axes[0] - n * axes[0].dot(n)).normalized()
    y = n.cross(x).normalized()
    return x, y if y.dot(axes[1]) >= 0 else -y


def _positioned_holes(obj, frame, q, bounds, base, scale):
    nut = q["hole_kind"]=="NUT"
    origin = q.get("nut_origin" if nut else "hole_origin","CENTER")
    if q.get("legacy_center", "hole_origin" not in q):
        yield from _hole_patterns(q,bounds)
        return
    x_axis,y_axis = _hole_axes(obj,frame)
    u,v = frame["u"],frame["v"]
    def project(x,y):
        return (x*x_axis.dot(u)+y*y_axis.dot(u), x*x_axis.dot(v)+y*y_axis.dot(v))
    local = dict(q)
    if nut:
        xs,ys = zip(*[((pt-base).dot(x_axis)/scale,(pt-base).dot(y_axis)/scale)
                     for pt in frame["outer_world"]])
        bounds = (max(xs)-min(xs),max(ys)-min(ys))
        horizontal = q["nut_edge"] in "BT"
        half = bounds[0 if horizontal else 1]/2
        if origin=="START":
            local["hole_x"] -= half
        elif origin=="END":
            local["hole_x"] = half-q["hole_x"]
        elif origin=="CURSOR":
            delta = obj.matrix_world @ Vector(q["cursor_local"]) - base
            local["hole_x"] += delta.dot(x_axis if horizontal else y_axis)/scale
    elif origin=="CURSOR":
        delta = obj.matrix_world @ Vector(q["cursor_local"]) - base
        local["hole_x"] += delta.dot(x_axis)/scale
        local["hole_y"] += delta.dot(y_axis)/scale
    elif origin!="CENTER":
        xs,ys = zip(*[((pt-base).dot(x_axis)/scale,(pt-base).dot(y_axis)/scale)
                       for pt in frame["outer_world"]])
        for field,side,values in (("hole_x",origin[1],xs),("hole_y",origin[0],ys)):
            if side in "LB":
                local[field] += min(values)
            elif side in "RT":
                local[field] = max(values)-q[field]
            else:
                local[field] += (min(values)+max(values))/2
    for points,mark in _hole_patterns(local,bounds):
        yield [project(x,y) for x,y in points], ((*project(*mark[:2]),mark[2]) if mark else None)



def _hole_patterns(q, bounds):
    if q["hole_kind"]=="NUT":
        w,h,d = {"M3":(5.7,2.6,3.3),"M4":(7.2,3.4,4.4),"M5":(8.2,4.2,5.5)}.get(
            q["nut_spec"],(q["nut_width"],q["nut_height"],q["nut_bore"]))
        a,b,t = d/2,w/2,q["nut_depth"]
        if a>=b:
            raise RuntimeError("螺母宽度须大于螺丝孔径")
        edge = q["nut_edge"]
        length,depth = bounds if edge in "BT" else bounds[::-1]
        for i in range(q["hole_nx"]):
            x = q["hole_x"]+(i-(q["hole_nx"]-1)/2)*q["hole_dx"]
            if abs(x)+b>=length/2 or t+h+d>=depth:
                raise RuntimeError("螺母槽超出板边")
            poly = [(-a,-.1),(a,-.1),(a,t),(b,t),(b,t+h),(a,t+h),(a,t+h+d),
                    (-a,t+h+d),(-a,t+h),(-b,t+h),(-b,t),(-a,t)]
            points = [(x+u,(v-depth/2)*(1 if edge in "BL" else -1)) for u,v in poly]
            yield (points if edge in "BT" else [(y,x) for x,y in points]),None
        return
    poly = _hole_profile(q)
    radians = math.radians(q["hole_angle"])
    co,si = math.cos(radians),math.sin(radians)
    for i in range(q["hole_nx"]):
        for j in range(q["hole_ny"]):
            x = q["hole_x"] + (i-(q["hole_nx"]-1)/2)*q["hole_dx"]
            y = q["hole_y"] + (j-(q["hole_ny"]-1)/2)*q["hole_dy"]
            pts = [(x+u*co-v*si,y+u*si+v*co) for u,v in poly]
            mark = None
            if q["hole_kind"]=="SINK":
                if q["hole_mark"]<=q["hole_w"]:
                    raise RuntimeError("沉头标记直径必须大于孔径")
                mark = (x,y,q["hole_mark"]/2)
            yield pts,mark


def _hole_state(scene,obj):
    return json.dumps([_plate_state(obj),scene.unit_settings.scale_length])


def _clear_plate_feature(obj,uid,label):
    # A copied plate may still share the original cutter. Limit cleanup
    # to this owner and retain operands referenced by another object.
    if not uid:
        return
    prefix=f"{JOINT_MOD_PREFIX}{uid[:8]}_{label}"
    for mod in list(obj.modifiers):
        if mod.type!="BOOLEAN":
            continue
        if mod.object and mod.object.get(JOINT_ID_TAG)==uid:
            obj.modifiers.remove(mod)
        elif not mod.object and (mod.name==prefix or mod.name.startswith(prefix+".")):
            obj.modifiers.remove(mod)
    for helper in list(obj.children):
        if (helper.get(JOINT_HELPER_TAG) and helper.get(JOINT_ID_TAG)==uid
                and helper.users<=1 and helper.type=="MESH"):
            _remove_flat(helper)



def _replace_holes(scene,obj,records):
    frame = joint_plate_frame(obj,scene,scene.flatfab_settings)
    u,v,n = frame["u"],frame["v"],frame["n"]
    fx,fy = zip(*frame["outer_2d"])
    cx,cy = (min(fx)+max(fx))/2,(min(fy)+max(fy))/2
    base = u*cx+v*cy+n*frame["center_d"]
    scale = mm_to_bu(scene,1)
    bounds = ((max(fx)-min(fx))/scale,(max(fy)-min(fy))/scale)
    verts,faces,marks,loops = [],[],[],[]
    labels = []
    inverse = obj.matrix_world.inverted_safe()
    for key,q in records.items():
        for pts,mark in _positioned_holes(obj,frame,q,bounds,base,scale):
            if len(loops)>=256:
                raise RuntimeError("单板最多 256 个孔")
            check = pts
            if q["hole_kind"]=="NUT":
                check = pts[2:]
                for a,b in zip(pts[:2],(pts[-1],pts[2])):
                    check.append(tuple(x+(y-x)*.11/(.1+q["nut_depth"]) for x,y in zip(a,b)))
            for x,y in check:
                point = (cx+x*scale,cy+y*scale)
                if not _frame_contains_2d(frame,point) or _frame_boundary_clearance_2d(frame,point)<scale*0.001:
                    raise RuntimeError(f"第 {key} 组孔超出板材或落在已有孔内")
            x,y = _profile_center(pts)
            labels.append((key,list(inverse @ (base+scale*(x*u+y*v)))))
            loops.append((str(len(loops)),[pts+[pts[0]]]))
            if mark:
                x,y,r = mark
                local = obj.matrix_world.inverted() @ (base+scale*(x*u+y*v))
                marks.append([*local,r])
            points = [base+scale*(x*u+y*v) for x,y in pts]
            a,b = _prism_geometry("孔",points,n,frame["thickness"]+4*_joint_epsilon(scene))
            faces.extend(tuple(i+len(verts) for i in f) for f in b)
            verts.extend(a)
    _validate_outlines(loops)
    previous = obj.get("ff_hole_id")
    uid = uuid.uuid4().hex
    if records:
        try:
            helper = _make_helper_mesh(scene,uid,obj,"DIFFERENCE","FF_Holes_"+obj.name,verts,faces)
            _add_joint_boolean(obj,helper,uid,"DIFFERENCE","HOLES")
        except Exception:
            clear_joint_geometry(uid)
            raise
    _clear_plate_feature(obj,previous,"HOLES")
    obj["ff_label_points"] = json.dumps(labels)
    obj[HOLES] = json.dumps(records)
    obj["ff_marks"] = json.dumps(marks)
    obj["ff_hole_id"] = uid if records else ""
    obj["ff_hole_state"] = _hole_state(scene,obj)
    return len(loops)


def _holes_ready(scene,obj):
    uid = obj.get("ff_hole_id")
    return not uid or (obj.get("ff_hole_state")==_hole_state(scene,obj) and
                       any(m.type=="BOOLEAN" and m.object and m.object.parent==obj and m.show_viewport
                           and m.object.get(JOINT_ID_TAG)==uid and _valid_operand(m) for m in obj.modifiers))


def _mark_positions(scene,obj):
    source = _source(obj)
    rows = projection_rows_from_flat(obj)
    if not source or not rows:
        return []
    results = []
    for x,y,z,r in json.loads(source.get("ff_marks","[]")):
        co = _layout_matrix(obj) @ project_source_local_to_flat(rows,Vector((x,y,z)))
        results.append((bu_to_mm(scene,co.x),bu_to_mm(scene,co.y),r))
    return results


_label_handle = None


def _hole_label_points(scene, obj):
    # Store positions in the original plate's coordinates, so copies and
    # rigid transforms never need to recompute profiles during viewport draws.
    if obj.get("ff_label_points"):
        return [(key,obj.matrix_world @ Vector(pt)) for key,pt in json.loads(obj["ff_label_points"])]
    records = _hole_records(obj)
    if not records:
        return []
    # Compatibility with projects saved before viewport labels.
    frame = joint_plate_frame(obj,scene,scene.flatfab_settings)
    u,v = frame["u"],frame["v"]
    xs,ys = zip(*frame["outer_2d"])
    base = u*((max(xs)+min(xs))/2)+v*((max(ys)+min(ys))/2)+frame["n"]*frame["center_d"]
    scale = mm_to_bu(scene,1)
    bounds = ((max(xs)-min(xs))/scale,(max(ys)-min(ys))/scale)
    return [(key,base+scale*(x*u+y*v)) for key,q in records.items()
            for pts,_ in _positioned_holes(obj,frame,q,bounds,base,scale)
            for x,y in [_profile_center(pts)]]


def _profile_center(points):
    xs,ys = zip(*points)
    return (min(xs)+max(xs))/2,(min(ys)+max(ys))/2


def _draw_plate_labels():
    import blf
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    ctx = bpy.context
    p = getattr(ctx.scene,"flatfab_settings",None)
    if not p or not (p.show_plate_names or p.show_hole_numbers):
        return
    if not ctx.region_data or not ctx.space_data.overlay.show_overlays:
        return
    scale = ctx.preferences.system.ui_scale
    region = ctx.region
    used = []
    def draw(point, text, color, offset):
        xy = location_3d_to_region_2d(region,ctx.region_data,point)
        if xy is None or not (0<=xy.x<=region.width and 0<=xy.y<=region.height):
            return
        width,height = blf.dimensions(0,text)
        x = max(2,min(region.width-width-2,xy.x-width/2))
        y = min(region.height-height-2,xy.y+offset*scale)
        for _ in range(6):
            if not any(x<r and x+width>l and y<t and y+height>b for l,b,r,t in used):
                break
            y -= 17*scale
        used.append((x-2,y-2,x+width+2,y+height+2))
        blf.color(0,*color,1)
        blf.position(0,x,y,0)
        blf.draw(0,text)
    blf.size(0,14*scale)
    blf.enable(0,blf.SHADOW)
    blf.shadow(0,3,0,0,0,1)
    blf.shadow_offset(0,1,-1)
    try:
        if p.show_hole_numbers:
            for obj in _selected_plates(ctx):
                if not obj.get("ff_hole_id"):
                    continue
                try:
                    points = _hole_label_points(ctx.scene,obj)
                except (RuntimeError,ValueError,KeyError):
                    continue
                for key,pt in points:
                    color = (.33,1,.55) if key==str(p.hole_group) else (1,.86,.34)
                    draw(pt,"#"+key,color,7)
        if p.show_plate_names:
            for obj in ctx.visible_objects:
                if obj.type!="MESH" or obj.get(JOINT_HELPER_TAG) or obj.get(SHEET_TAG):
                    continue
                flat = obj.get(GENERATED_TAG)
                if not flat and not obj.data.polygons:
                    continue
                center = obj.matrix_world @ ((Vector(obj.bound_box[0])+Vector(obj.bound_box[6]))*.5)
                screen_center = location_3d_to_region_2d(region,ctx.region_data,center)
                if screen_center is None:
                    continue
                corners = [location_3d_to_region_2d(region,ctx.region_data,obj.matrix_world @ Vector(v))
                           for v in obj.bound_box]
                top = max((pt.y for pt in corners if pt is not None),default=screen_center.y)
                draw(center,_source_name(obj) if flat else obj.name,(.85,.95,1),(top-screen_center.y)/scale+6)
    finally:
        blf.disable(0,blf.SHADOW)



class FLATFAB_OT_holes(Operator):
    bl_idname = "flatfab.holes"
    bl_label = "参数化开孔"

    @classmethod
    def description(cls,context,properties):
        return {"APPLY":"按当前编号在选中原板生成或替换孔组，已有排版请同步工程",
                "NEW":"自动选择当前板的第一个空编号，保留面板参数，调整位置后再点新增孔组",
                "PICK":"用当前 3D 游标在板面上的投影替换已保存的基准，同时应用当前孔组参数",
                "LOAD":"按孔组编号读回选中原板的孔型、尺寸和阵列参数",
                "DELETE":"删除选中原板上的当前孔组，其他孔组保持不变"}[properties.action]

    bl_options = {"UNDO"}
    action: EnumProperty(items=(("APPLY","生成或更新",""),("LOAD","载入",""),("DELETE","移除",""),("PICK","重新取点",""),("NEW","新增编号","")))
    group_id: IntProperty(default=0,options={"SKIP_SAVE"})

    def execute(self,context):
        scene = context.scene
        p = scene.flatfab_settings
        selected = _selected_plates(context)
        if len(selected)!=1:
            self.report({"WARNING"},"请选择一块原板")
            return {"CANCELLED"}
        obj = selected[0]
        context.view_layer.update()
        sets = _hole_records(obj)
        if self.action=="NEW":
            p.hole_group = next(i for i in range(1,len(sets)+2) if str(i) not in sets)
            return {"FINISHED"}
        key = str(self.group_id or p.hole_group)
        if self.action!="APPLY" and key not in sets:
            self.report({"WARNING"},"该编号没有孔组")
            return {"CANCELLED"}
        if self.action=="LOAD":
            p.hole_group = int(key)
            p.nut_origin = sets[key].get("nut_origin","CENTER")
            p.hole_origin = sets[key].get("hole_origin","CENTER")
            for k in HOLE_FIELDS:
                if k in sets[key]:
                    setattr(p,k,sets[key][k])
            return {"FINISHED"}
        if self.action=="DELETE":
            del sets[key]
        else:
            old = sets.get(key)
            record = {k:getattr(p,k) for k in HOLE_FIELDS}
            origin = p.nut_origin if p.hole_kind=="NUT" else p.hole_origin
            if origin=="CURSOR":
                point = old.get("cursor_local") if old and self.action!="PICK" else None
                if point is None:
                    try:
                        frame = joint_plate_frame(obj,scene,p)
                    except RuntimeError as exc:
                        self.report({"ERROR"},str(exc))
                        return {"CANCELLED"}
                    projected = _project_point_to_plane(scene.cursor.location,frame["n"],frame["center_d"])
                    point = list(obj.matrix_world.inverted_safe() @ projected)
                record["cursor_local"] = point
            elif origin=="CENTER" and old and old.get("legacy_center", "hole_origin" not in old):
                record["legacy_center"] = True
            sets[key] = record
        try:
            count = _replace_holes(scene,obj,sets)
        except Exception as exc:
            self.report({"ERROR"},str(exc)[:200])
            return {"CANCELLED"}
        self.report({"INFO"},f"{obj.name} 共 {len(sets)} 组，{count} 孔。已有排版请同步工程")
        return {"FINISHED"}



def _outline_state(obj, scene):
    joints = [mod.object.get(JOINT_ID_TAG) for mod in obj.modifiers
              if mod.type == "BOOLEAN" and mod.object and mod.object.get(JOINT_HELPER_TAG)
              and not mod.object.get(OUTLINE_ID)]
    return json.dumps([_plate_state(obj), scene.unit_settings.scale_length, joints])


def _outline_ready(obj, scene):
    if not obj.get(OUTLINE_RADIUS):
        return True
    return (obj.get(OUTLINE_STATE) == _outline_state(obj, scene)
            and any(mod.type == "BOOLEAN" and mod.show_viewport and mod.object
                    and mod.object.parent == obj and mod.object.get(OUTLINE_ID) == obj.get(OUTLINE_ID) and _valid_operand(mod)
                    for mod in obj.modifiers))


def _outline_geometry(scene, obj, radius_mm, options=None):
    scope,contacts,margin=options or ("ALL",False,0)
    frame = joint_plate_frame(obj, scene, scene.flatfab_settings)
    n = frame["n"]
    points = [_project_point_to_plane(v, n, frame["center_d"]) for v in frame["outer_world"]]
    poly = frame["outer_2d"]
    xs0,ys0=zip(*poly)
    bounds={"TOP":(1,max(ys0)),"BOTTOM":(1,min(ys0)),"LEFT":(0,min(xs0)),"RIGHT":(0,max(xs0))}
    neighbors=[]
    if contacts:
        for r in scene.flatfab_joints:
            if obj in _ends(r):
                neighbors.extend(joint_plate_frame(o,scene,scene.flatfab_settings) for o in _ends(r) if o and o!=obj)
    winding = _poly_area2(poly)
    radius = mm_to_bu(scene, radius_mm)
    eps = _joint_epsilon(scene)
    # Use a conservative projection of each operand so no tab or slot
    # is shortened when a new feature is added at a plate corner.
    protected = []
    for mod in obj.modifiers:
        if mod.type != "BOOLEAN" or not mod.object or mod.object.get(OUTLINE_ID):
            continue
        helper = mod.object
        if helper.type != "MESH":
            continue
        uv = [_project_point_to_frame_2d(frame, helper.matrix_world @ v.co) for v in helper.data.vertices]
        if uv:
            xs, ys = zip(*uv)
            protected.append((min(xs), min(ys), max(xs), max(ys)))

    verts, faces = [], []
    skipped = count = 0
    for i, point in enumerate(points):
        prev, cur, nxt = poly[i-1], poly[i], poly[(i+1) % len(poly)]
        incoming = (cur[0]-prev[0], cur[1]-prev[1])
        outgoing = (nxt[0]-cur[0], nxt[1]-cur[1])
        if _cross2(incoming, outgoing) * winding <= 0:
            continue
        u = points[i-1] - point
        v = points[(i+1) % len(points)] - point
        angle = u.angle(v, 0.0)
        if angle <= 1e-4 or angle >= math.radians(175):
            continue
        tangent = radius / math.tan(angle/2)
        reach = tangent + 2*eps + mm_to_bu(scene,margin)
        if scope in bounds:
            axis,extreme=bounds[scope]
            if abs(cur[axis]-extreme)>eps:
                continue
        if any(abs(point.dot(other["n"])-other["center_d"])<=other["thickness"]/2+reach and
               (_frame_contains_2d(other,_project_point_to_frame_2d(other,point)) or
                _frame_boundary_clearance_2d(other,_project_point_to_frame_2d(other,point))<reach)
               for other in neighbors):
            skipped+=1
            continue
        if (reach >= min(u.length, v.length)/2 or
                any(x0-reach <= cur[0] <= x1+reach and y0-reach <= cur[1] <= y1+reach
                    for x0,y0,x1,y1 in protected)):
            skipped += 1
            continue
        # Reject nearby holes and nonadjacent edges of concave outlines.
        if any(_distance_point_segment2(cur, q, loop[(j+1) % len(loop)]) <= reach
               for loop in frame["loops_2d"] for j,q in enumerate(loop)
               if loop is not poly or j not in {i,(i-1) % len(poly)}):
            skipped += 1
            continue
        u.normalize()
        v.normalize()
        center = point + (u+v).normalized() * (radius / math.sin(angle/2))
        start = (point + u*tangent - center).normalized()
        end = (point + v*tangent - center).normalized()
        segments = max(6, math.ceil((math.pi-angle) / math.radians(7.5)))
        arc = [center + start.slerp(end, j/segments)*radius for j in range(segments+1)]
        # Extend beyond the two incident edges while keeping exact tangency.
        outside = (u+v).normalized()*eps
        cutter = arc + [arc[-1]-outside, point-outside, arc[0]-outside]
        vs, fs = _prism_geometry("FlatFab outline", cutter, n, frame["thickness"]+4*eps)
        offset = len(verts)
        faces.extend(tuple(offset+k for k in face) for face in fs)
        verts.extend(vs)
        count += 1
    if not count:
        raise RuntimeError(f"{obj.name} 没有可用外角，请减小半径或检查连接位置")
    return verts, faces, count, skipped


def _remove_outline(obj):
    uid = obj.get(OUTLINE_ID)
    _clear_plate_feature(obj,uid,"OUTLINE")
    for key in (OUTLINE_ID, OUTLINE_STATE, OUTLINE_RADIUS):
        if key in obj:
            del obj[key]


def _set_outline(scene, obj, radius_mm, options=None):
    if options is None:
        options=json.loads(obj.get("ff_corner_options",'["ALL",false,0]'))
    verts, faces, count, skipped = _outline_geometry(scene, obj, radius_mm, options)
    uid = uuid.uuid4().hex
    try:
        helper = _make_helper_mesh(scene, uid, obj, "DIFFERENCE", "FF_Outline_" + obj.name, verts, faces)
        helper[OUTLINE_ID] = uid
        _add_joint_boolean(obj, helper, uid, "DIFFERENCE", "OUTLINE")
    except Exception:
        clear_joint_geometry(uid)
        raise
    _remove_outline(obj)
    obj[OUTLINE_ID] = uid
    obj["ff_corner_options"]=json.dumps(options)
    obj[OUTLINE_RADIUS] = radius_mm
    obj[OUTLINE_STATE] = _outline_state(obj, scene)
    return count, skipped


class FLATFAB_OT_outline(Operator):
    bl_idname = "flatfab.outline"
    bl_label = "板件轮廓圆角"
    bl_description = "按毫米切圆原板凸角，保留靠近开孔和连接的角。结果进入展平刀线"
    bl_options = {"REGISTER", "UNDO"}
    remove: BoolProperty(default=False, options={"SKIP_SAVE", "HIDDEN"})

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and bool(_selected_plates(context))

    @classmethod
    def description(cls, context, properties):
        if properties.remove:
            return "移除选中板件的轮廓圆角，不移除厚度倒角"
        return cls.bl_description

    def execute(self, context):
        scene = context.scene
        context.view_layer.update()
        done = count = skipped = 0
        errors = []
        for obj in _selected_plates(context):
            try:
                if self.remove:
                    _remove_outline(obj)
                else:
                    if obj.get("flatfab_gauge_mm") is not None:
                        raise RuntimeError("公差测试板保留原轮廓")
                    _check_connections(scene, [obj], check_outline=False)
                    p=scene.flatfab_settings
                    n, ignored = _set_outline(scene,obj,p.outline_radius_mm,(p.outline_scope,p.outline_contacts,p.outline_margin))
                    count += n
                    skipped += ignored
                done += 1
            except Exception as exc:
                errors.append(str(exc))
        message = f"已移除 {done} 件轮廓圆角" if self.remove else f"{done} 件，圆角 {count} 处，避让 {skipped} 处"
        if errors:
            message += f"，失败 {len(errors)} 件。{errors[0]}"
        scene.flatfab_last_result = message
        self.report({"WARNING"} if errors or skipped else {"INFO"}, message[:240])
        return {"FINISHED"} if done else {"CANCELLED"}


class FLATFAB_OT_bevel(Operator):
    bl_idname = "flatfab.bevel"
    bl_label = "更新厚度倒角"
    bl_description = "对选中原板应用厚度倒角。0 mm 仅移除 FlatFab 厚度倒角，不影响轮廓圆角"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        if scene.flatfab_settings.bevel_mm == 0:
            plates = _selected_plates(context)
            if not plates:
                self.report({"WARNING"}, "请先选中原板")
                return {"CANCELLED"}
            removed = 0
            for obj in plates:
                mod = obj.modifiers.get(BEVEL_NAME)
                if mod and mod.type == "BEVEL":
                    obj.modifiers.remove(mod)
                    removed += 1
            self.report({"INFO"}, f"已移除 {removed} 件厚度倒角，保留轮廓圆角" if removed else "选中原板已无 FlatFab 厚度倒角")
            return {"FINISHED"}
        width = mm_to_bu(scene, scene.flatfab_settings.bevel_mm)
        count = 0
        for obj in context.selected_objects:
            if obj.type != "MESH" or any(obj.get(k) for k in (GENERATED_TAG, JOINT_HELPER_TAG, SHEET_TAG)):
                continue
            scale = obj.matrix_world.to_scale()
            if min(scale) <= 0 or max(scale) - min(scale) > max(scale) * 1e-5:
                self.report({"WARNING"}, f"{obj.name} 请先应用缩放")
                continue
            mod = obj.modifiers.get(BEVEL_NAME) or obj.modifiers.new(BEVEL_NAME, "BEVEL")
            mod.width = width / scale.x
            mod.segments = 4
            mod.limit_method = "ANGLE"
            mod.use_clamp_overlap = True
            _bevel_last(obj)
            count += 1
        self.report({"INFO"}, f"已更新 {count} 块板件倒角，薄板自动限制重叠")
        return {"FINISHED"} if count else {"CANCELLED"}



class FLATFAB_PG_JointMarker(PropertyGroup):
    gap_mm: FloatProperty(
        name="间距 (mm)",
        description="从上一齿末端（第一个标记从边起点）到当前齿起点的距离",
        default=10.0,
        min=0.0,
        soft_max=500.0,
        precision=2,
    )
    width_mm: FloatProperty(
        name="宽度 (mm)",
        default=60.0,
        min=0.001,
        soft_max=500.0,
        precision=2,
    )


class FLATFAB_PG_JointRecord(PropertyGroup):
    plate_a: PointerProperty(type=bpy.types.Object)
    plate_b: PointerProperty(type=bpy.types.Object)
    joint_state: StringProperty()
    helper_count: IntProperty()
    pair_number: IntProperty(default=0)
    key_geometry_version: IntProperty(default=0)
    h_geometry_version: IntProperty(default=0)
    joint_id: StringProperty(name="连接 ID")
    name: StringProperty(name="连接名称")
    insert: PointerProperty(type=bpy.types.Object)
    joint_type: EnumProperty(
        name="连接类型",
        items=(
            ("EDGE_INSERT", "边插", "自动识别边插面：边侧生成插齿，面侧生成插槽"),
            ("CROSS", "十字插", "两板重叠后沿交线方向半齿镶嵌"),
            ("EDGE_CONNECT", "边连接", "两块共面板材的锯齿/楔形连接"),
            ("H_CLASP", "h 扣插", "两块垂直贴边板材生成相反朝向的 h 形互锁扣舌"),
            ("THROUGH", "贯穿", "自动判断贯穿片/接收板，并在接收板生成多区间投影槽"),
            ("LATCH", "可拆卸连接", "可拆卸连接"),
            ("WEDGE", "楔形锁紧", "楔形锁紧"),
            ("SLIDE", "滑轨插槽", "滑轨插槽"),
            ("KEY", "独立插销", "独立插销"),
        ),
        default="EDGE_INSERT",
    )
    object_a: StringProperty(name="A")
    object_b: StringProperty(name="B")
    params_json: StringProperty(name="参数")
    status: StringProperty(name="状态")


class FLATFAB_OT_add_joint_marker(Operator):
    bl_idname = "flatfab.add_joint_marker"
    bl_label = "增加标记"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        item = context.scene.flatfab_settings.joint_markers.add()
        item.gap_mm = 10.0
        item.width_mm = 60.0
        return {"FINISHED"}


class FLATFAB_OT_remove_joint_marker(Operator):
    bl_idname = "flatfab.remove_joint_marker"
    bl_label = "删除标记"
    bl_options = {"REGISTER", "UNDO"}
    index: IntProperty(default=-1)

    def execute(self, context):
        markers = context.scene.flatfab_settings.joint_markers
        if 0 <= self.index < len(markers):
            markers.remove(self.index)
        return {"FINISHED"}


class FLATFAB_OT_create_joint(Operator):
    bl_idname = "flatfab.create_joint"
    bl_label = "生成参数化连接"
    bl_description = "创建或更新两个选中板件的同类型连接；边插和贯穿会自动判定几何角色，不依赖活动对象"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        selected = [
            o for o in context.selected_objects
            if o.type == "MESH"
            and not o.get(GENERATED_TAG, False)
            and not o.get(JOINT_HELPER_TAG, False)
        ]
        if len(selected) != 2:
            self.report({"ERROR"}, "请选择恰好两个原始板件 Mesh")
            return {"CANCELLED"}

        _separate_copies(context,selected)
        # Stable initial order only; role-aware generators can rewrite the
        # record after geometric detection.  Active-object order is irrelevant.
        a, b = sorted(selected, key=lambda obj: obj.name.casefold())
        try:
            updated, count, detail = _upsert(context, a, b, settings.joint_type,
                                              json.dumps(joint_params_from_settings(settings)))
        except Exception as exc:
            self.report({"ERROR"}, str(exc)[:250])
            return {"CANCELLED"}

        scene.flatfab_last_result = ("已更新" if updated else "已生成") + f" {detail}，{count} 个辅助体"
        self.report({"INFO"}, scene.flatfab_last_result[:250])
        return {"FINISHED"}


class FLATFAB_OT_create_edge_insert_batch(Operator):
    bl_idname = "flatfab.create_edge_insert_batch"
    bl_label = "批量生成边插"
    bl_description = "在所有选中板件中自动检测有效的边贴面组合，并批量创建或更新边插连接"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        selected = sorted((
            obj for obj in context.selected_objects
            if obj.type == "MESH"
            and not obj.get(GENERATED_TAG, False)
            and not obj.get(JOINT_HELPER_TAG, False)
        ), key=lambda obj: obj.name.casefold())
        if len(selected) < 2:
            self.report({"ERROR"}, "请至少选择两个原始板件 Mesh")
            return {"CANCELLED"}

        _separate_copies(context,selected)
        updated = 0
        params_json = json.dumps(joint_params_from_settings(settings), ensure_ascii=False)
        created = 0
        unrelated = 0
        failed = []

        for index, a in enumerate(selected[:-1]):
            for b in selected[index + 1:]:
                try:
                    changed, _, _ = _upsert(context, a, b, "EDGE_INSERT", params_json)
                except Exception as exc:
                    unrelated += 1
                    if len(failed) < 3:
                        failed.append(f"{a.name}/{b.name}: {str(exc)[:60]}")
                    continue

                if changed:
                    updated += 1
                else:
                    created += 1

        total_pairs = len(selected) * (len(selected) - 1) // 2
        summary = (
            f"批量边插：检查 {total_pairs} 对，新增 {created}，"
            f"更新 {updated}，不相邻或失败 {unrelated}"
        )
        scene.flatfab_last_result = summary
        if created or updated:
            self.report({"INFO"}, summary)
            return {"FINISHED"}
        if failed:
            self.report({"WARNING"}, (summary + "；" + failed[0])[:250])
        else:
            self.report({"WARNING"}, summary)
        return {"CANCELLED"}


class FLATFAB_OT_regenerate_joint(Operator):
    bl_idname = "flatfab.regenerate_joint"
    bl_label = "重新生成连接"
    bl_options = {"REGISTER", "UNDO"}
    joint_id: StringProperty()

    def execute(self, context):
        _separate_copies(context,context.scene.objects)
        record = _find_joint_record(context.scene, self.joint_id)
        if record is None:
            self.report({"ERROR"}, "找不到连接记录")
            return {"CANCELLED"}
        try:
            count, detail = generate_joint_record(context, record)
        except Exception as exc:
            self.report({"ERROR"}, str(exc)[:250])
            return {"CANCELLED"}
        context.scene.flatfab_last_result = f"已重新生成 {record.name}：{detail}。"
        self.report({"INFO"}, context.scene.flatfab_last_result[:250])
        return {"FINISHED"}


class FLATFAB_OT_regenerate_all_joints(Operator):
    bl_idname = "flatfab.regenerate_all_joints"
    bl_label = "重新生成全部连接"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        _separate_copies(context,context.scene.objects)
        ok, failed = 0, []
        for record in context.scene.flatfab_joints:
            try:
                generate_joint_record(context, record)
                ok += 1
            except Exception as exc:
                failed.append(f"{record.name}: {exc}")
        msg = f"已重新生成 {ok} 个连接"
        if failed:
            msg += f"；失败 {len(failed)} 个：" + "; ".join(failed[:2])
            self.report({"WARNING"}, msg[:250])
        else:
            self.report({"INFO"}, msg)
        context.scene.flatfab_last_result = msg
        return {"FINISHED"}


class FLATFAB_OT_clear_joint_geometry(Operator):
    bl_idname = "flatfab.clear_joint_geometry"
    bl_label = "清除连接几何（保留参数）"
    bl_options = {"REGISTER", "UNDO"}
    joint_id: StringProperty(default="")

    def invoke(self,context,event):
        return context.window_manager.invoke_confirm(self,event)

    def execute(self, context):
        records = []
        if self.joint_id:
            record = _find_joint_record(context.scene, self.joint_id)
            if record:
                records = [record]
        else:
            records = list(context.scene.flatfab_joints)
        mods = helpers = 0
        for record in records:
            m, h = clear_joint_geometry(record.joint_id)
            mods += m; helpers += h
            record.status = "几何已清除，参数保留，可重新生成"
        context.scene.flatfab_last_result = f"已清除 {mods} 个连接修改器 / {helpers} 个辅助体；连接参数仍保留。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_delete_joint(Operator):
    bl_idname = "flatfab.delete_joint"
    bl_label = "删除连接"
    bl_options = {"REGISTER", "UNDO"}
    joint_id: StringProperty()

    def execute(self, context):
        scene = context.scene
        clear_joint_geometry(self.joint_id)
        index = _joint_record_index(scene, self.joint_id)
        if index >= 0:
            _drop_insert(scene.flatfab_joints[index])
            scene.flatfab_joints.remove(index)
        scene.flatfab_last_result = "已删除连接定义及其 FlatFab 连接几何。"
        self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_delete_all_joints(Operator):
    bl_idname = "flatfab.delete_all_joints"
    bl_label = "删除全部连接定义"
    bl_options = {"REGISTER", "UNDO"}

    def invoke(self,context,event):
        return context.window_manager.invoke_confirm(self,event)

    def execute(self, context):
        scene = context.scene
        for record in list(scene.flatfab_joints):
            clear_joint_geometry(record.joint_id)
            _drop_insert(record)
        scene.flatfab_joints.clear()
        scene.flatfab_last_result = "已删除全部参数化连接定义和连接几何。"
        self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}



def _load_record(context, record):
    settings = context.scene.flatfab_settings
    params = json.loads(record.params_json or "{}")
    settings.joint_type = record.joint_type
    settings.joint_round_slots = params.get("round_slots", False)
    settings.joint_radius_mm = params.get("radius_mm", 1.5)
    settings.joint_lead_mm = params.get("lead_mm", 0.0)
    settings.pin_width = params.get("pin_width",8)
    settings.pin_depth = params.get("pin_depth",9)
    settings.pin_gap = params.get("pin_gap",0.1)
    settings.rail_width = params.get("rail_width",14)
    settings.rail_travel = params.get("rail_travel",20)
    settings.lock_stock = params.get("lock_stock",3)
    settings.lock_height = params.get("lock_height",5)
    settings.lock_length = params.get("lock_length",24)
    settings.lock_taper = params.get("lock_taper",2)
    settings.lock_tip = params.get("lock_tip",3)
    settings.lock_head = params.get("lock_head",3)
    settings.joint_extension_mm = params.get("extension_mm", 0.0)
    settings.joint_tolerance_mm = float(params.get("tolerance_mm", settings.joint_tolerance_mm))
    settings.joint_fit_mm = params.get("fit_mm", 0 if params.get("tolerance_width_only") else params.get("tolerance_mm", 0))
    settings.joint_tolerance_width_only = bool(params.get("tolerance_width_only", settings.joint_tolerance_width_only))
    if hasattr(settings, "joint_allow_boundary_insert"):
        settings.joint_allow_boundary_insert = bool(params.get(
            "allow_boundary_insert", settings.joint_allow_boundary_insert
        ))
    settings.joint_tooth_mode = params.get("tooth_mode", settings.joint_tooth_mode)
    settings.joint_average_input = params.get("average_input", settings.joint_average_input)
    settings.joint_tooth_count = int(params.get("tooth_count", settings.joint_tooth_count))
    settings.joint_tooth_width_mm = float(params.get("tooth_width_mm", settings.joint_tooth_width_mm))
    settings.joint_point_edge_distance_mm = float(params.get("point_edge_distance_mm", settings.joint_point_edge_distance_mm))
    settings.joint_cross_ratio = params.get("cross_ratio", 50)
    settings.joint_cross_reverse = bool(params.get("cross_reverse", settings.joint_cross_reverse))
    settings.joint_through_reverse = bool(params.get("through_reverse", settings.joint_through_reverse))
    settings.joint_edge_depth_mm = float(params.get("edge_depth_mm", settings.joint_edge_depth_mm))
    settings.joint_edge_wedge = bool(params.get("edge_wedge", settings.joint_edge_wedge))
    settings.joint_edge_wedge_ratio = float(params.get("edge_wedge_ratio", settings.joint_edge_wedge_ratio))
    settings.joint_h_tongue_length_mm = float(params.get("h_tongue_length_mm", settings.joint_h_tongue_length_mm))
    settings.joint_h_total_length_mm = float(params.get("h_total_length_mm", settings.joint_h_total_length_mm))
    settings.joint_h_count = int(params.get("h_count", settings.joint_h_count))
    settings.joint_h_reverse = bool(params.get("h_reverse", settings.joint_h_reverse))
    settings.joint_h_chamfer_mm = float(params.get("h_chamfer_mm", settings.joint_h_chamfer_mm))
    settings.joint_markers.clear()
    for marker in params.get("markers", []):
        item = settings.joint_markers.add()
        item.gap_mm = float(marker.get("gap_mm", 0.0))
        item.width_mm = float(marker.get("width_mm", 1.0))
    for key in ("detect_tolerance_mm", "angle_tolerance_deg"):
        if key in params:
            setattr(settings, "joint_" + key, float(params[key]))


_last_selection = None


def _selected_plates(context):
    return [obj for obj in context.selected_objects
            if obj.type == "MESH" and not any(obj.get(k) for k in
            (GENERATED_TAG, SHEET_TAG, JOINT_HELPER_TAG))]


def _pair_records(scene, names):
    if len(names) != 2:
        return []
    return [r for r in scene.flatfab_joints if set(_names(r)) == names]


def _separate_copies(context, objects):
    """Detach inherited FlatFab operands without touching user modifiers or mesh links."""
    scene=context.scene
    copies={}
    changed=[]
    for obj in list(objects):
        if obj.type!="MESH" or obj.library or obj.get(GENERATED_TAG) or obj.get(JOINT_HELPER_TAG):
            continue
        foreign=[mod for mod in obj.modifiers if mod.type=="BOOLEAN" and mod.object
                 and mod.object.get(JOINT_HELPER_TAG) and mod.object.parent and mod.object.parent!=obj
                 and mod.name.startswith(JOINT_MOD_PREFIX)]
        if not foreign:
            continue
        # A damaged operand on a registered endpoint must instead be repaired by sync.
        own={r.joint_id for r in scene.flatfab_joints if obj in _ends(r)}
        for mod in foreign:
            original=mod.object
            uid=original.get(JOINT_ID_TAG)
            if not uid or uid in own:
                continue
            owner=original.parent
            if obj not in changed:
                changed.append(obj)
            if uid in (obj.get("ff_hole_id"),obj.get(OUTLINE_ID)):
                # Local features keep their shape and position in plate coordinates.
                outline=uid==obj.get(OUTLINE_ID)
                new_id=uuid.uuid4().hex
                helper=original.copy()
                helper.data=original.data.copy()
                _joint_helper_collection(scene).objects.link(helper)
                helper.parent=obj
                helper.matrix_parent_inverse=original.matrix_parent_inverse.copy()
                helper.matrix_basis=original.matrix_basis.copy()
                helper[JOINT_ID_TAG]=new_id
                helper[JOINT_TARGET_TAG]=obj.name
                helper["ff_bound"]=_bound_state(helper)
                if outline:
                    helper[OUTLINE_ID]=new_id
                obj[OUTLINE_ID if outline else "ff_hole_id"]=new_id
                mod.name=mod.name.replace(uid[:8],new_id[:8],1)
                mod.object=helper
                try:
                    helper.hide_set(True)
                except RuntimeError:
                    pass
            else:
                copies.setdefault(uid,{}).setdefault(owner,set()).add(obj)
                obj.modifiers.remove(mod)
            if obj.get(PART_CODE) and obj.get(PART_CODE)==owner.get(PART_CODE):
                del obj[PART_CODE]
    if not changed:
        return
    context.view_layer.update()
    for r in list(scene.flatfab_joints):
        group=copies.get(r.joint_id)
        if not group:
            continue
        left,right=_ends(r)
        if len(group.get(left,()))!=1 or len(group.get(right,()))!=1:
            continue
        a,b=next(iter(group[left])),next(iter(group[right]))
        if a==b or not r.joint_state or not _joint_matches(r,a,b,scene):
            continue
        try:
            _upsert(context,a,b,r.joint_type,r.params_json)
        except RuntimeError as exc:
            scene.flatfab_last_result=f"副本已独立，连接需重新生成。{exc}"
    context.view_layer.update()
    for obj in changed:
        if obj.get(OUTLINE_RADIUS) and not _outline_ready(obj,scene):
            try:
                _set_outline(scene,obj,obj[OUTLINE_RADIUS])
            except RuntimeError as exc:
                scene.flatfab_last_result=f"{obj.name} 请检查圆角后同步工程。{exc}"



def _sync_selection(context):
    global _last_selection
    scene = context.scene
    plates = _selected_plates(context)
    key = (scene.as_pointer(), frozenset(obj.as_pointer() for obj in plates))
    if key == _last_selection:
        return
    _last_selection = key
    _separate_copies(context,plates)
    matches = _pair_records(scene, {obj.name for obj in plates})
    if matches:
        current = scene.flatfab_settings.joint_type
        record = next((r for r in matches if r.joint_type == current), matches[-1])
        _load_record(context, record)
        for area in context.screen.areas if context.screen else ():
            if area.type == "VIEW_3D":
                area.tag_redraw()


def _watch_selection():
    context = bpy.context
    if context.window and context.mode == "OBJECT" and not context.window_manager.is_interface_locked:
        try:
            _sync_selection(context)
        except (AttributeError, ReferenceError, RuntimeError, TypeError, ValueError) as exc:
            print("FlatFab 载入连接失败", exc)
    return 0.12


@bpy.app.handlers.persistent
def _reset_selection(_):
    global _last_selection
    _last_selection = None


@bpy.app.handlers.persistent
def _bind_legacy(_):
    # Establish references before the user renames anything. Old cut geometry
    # still needs rebuilding, so leave the corresponding state stamps empty.
    for scene in bpy.data.scenes:
        if scene.library:
            continue
        for r in scene.flatfab_joints:
            if not r.joint_state and not r.plate_a and not r.plate_b:
                a, b = _ends(r)
                if a and b:
                    r.plate_a, r.plate_b = a, b
        for flat in scene.objects:
            if flat.get(GENERATED_TAG) and not flat.library and not flat.get("ff_bound"):
                obj = _source(flat)
                if obj:
                    flat["ff_original"] = obj
                    flat["ff_bound"] = True


class FLATFAB_OT_load_joint_params(Operator):
    bl_idname = "flatfab.load_joint_params"
    bl_label = "载入连接参数"
    bl_description = "重载已保存的连接参数，放弃未应用的修改"
    bl_options = {"REGISTER", "UNDO"}
    joint_id: StringProperty()

    def execute(self, context):
        record = _find_joint_record(context.scene, self.joint_id)
        if record is None:
            self.report({"ERROR"}, "找不到连接记录")
            return {"CANCELLED"}
        _load_record(context, record)
        context.scene.flatfab_last_result = f"已把 {record.name} 的参数载入上方编辑区。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}

class FLATFAB_OT_apply_joint_params(Operator):
    bl_idname = "flatfab.apply_joint_params"
    bl_label = "应用当前参数并重算"
    bl_options = {"REGISTER", "UNDO"}
    joint_id: StringProperty()

    def execute(self, context):
        record = _find_joint_record(context.scene, self.joint_id)
        if record is None:
            self.report({"ERROR"}, "找不到连接记录")
            return {"CANCELLED"}
        settings = context.scene.flatfab_settings
        if settings.joint_type != record.joint_type:
            self.report({"ERROR"}, "上方连接类型与该记录不同；请先点“载入”再编辑")
            return {"CANCELLED"}
        params_json = json.dumps(joint_params_from_settings(settings), ensure_ascii=False)
        try:
            _count, detail = generate_joint_record(context, record, params_json)
        except Exception as exc:
            self.report({"ERROR"}, str(exc)[:250])
            return {"CANCELLED"}
        context.scene.flatfab_last_result = f"已应用参数并重算 {record.name}：{detail}。"
        self.report({"INFO"}, context.scene.flatfab_last_result[:250])
        return {"FINISHED"}


class FLATFAB_PG_Stock(PropertyGroup):
    name: StringProperty()
    values: StringProperty()


STOCK_FIELDS = ("nominal_mm", "solidify_thickness_mm", "kerf_mm", "joint_fit_mm",
                "joint_tolerance_width_only", "joint_tolerance_mm", "joint_radius_mm",
                "joint_round_slots", "sheet_width_mm", "sheet_height_mm","stock_rotate","stock_mirror",
                "stock_color","stock_price","cut_price","engrave_price","outline_radius_mm","bevel_mm","joint_lead_mm")


def _load_stock(p,item):
    values=json.loads(item.values)
    p.stock_name=item.name
    for key in STOCK_FIELDS:
        if key in values:
            setattr(p,key,values[key])


def _pick_stock(self,context):
    item=self.stock_presets.get(self.stock_pick)
    if item is not None:
        _load_stock(self,item)
    if self.stock_pick:
        self.stock_pick=""



DEFAULT_STOCK = (
    ("透明亚克力", "透明", (2,3,4,5), True, True),
    ("黑色亚克力", "黑色", (3,5), True, True),
    ("镜面亚克力", "镜面", (3,), True, False),
    ("桦木多层板", "原木", (3,5,6), False, False),
    ("MDF 密度板", "本色", (3,6), True, True),
)


class FLATFAB_OT_stock_defaults(Operator):
    bl_idname="flatfab.stock_defaults"
    bl_label="添加常用材料"
    bl_description="添加 12 组可编辑的亚克力、多层板与 MDF 起始预设。同名跳过，实测厚度暂按标称值，切缝和价格需自行校准"
    bl_options={"UNDO"}

    def execute(self,context):
        p=context.scene.flatfab_settings
        base={key:p.bl_rna.properties[key].default for key in STOCK_FIELDS}
        count=0
        for title,color,sizes,rotate,mirror in DEFAULT_STOCK:
            for mm in sizes:
                name=f"{title} {mm}mm"
                if p.stock_presets.get(name) is not None:
                    continue
                values=dict(base, nominal_mm=mm, solidify_thickness_mm=mm,
                            joint_tolerance_mm=mm/2, joint_radius_mm=mm/2,
                            stock_rotate=rotate,stock_mirror=mirror,stock_color=color)
                item=p.stock_presets.add()
                item.name=name
                item.values=json.dumps(values,ensure_ascii=False)
                count+=1
        self.report({"INFO"},f"新增 {count} 组，共 {len(p.stock_presets)} 组。请选用后校准实测厚度与切缝")
        return {"FINISHED"}



class FLATFAB_OT_stock_export(Operator,ExportHelper):
    bl_idname="flatfab.stock_export"
    bl_label="导出材料库"
    bl_description="将当前场景已保存的全部预设写入同一个 JSON 文件。先点保存，未保存的修改不会导出"
    filename_ext=".json"
    filter_glob:StringProperty(default="*.json",options={"HIDDEN"})

    def execute(self,context):
        from pathlib import Path
        presets=context.scene.flatfab_settings.stock_presets
        try:
            data={item.name:json.loads(item.values) for item in presets}
            if not data:
                raise ValueError("请先保存材料预设")
            payload=json.dumps({"FlatFab":1,"materials":data},ensure_ascii=False).encode("utf8")
            if len(payload)>2_000_000:
                raise ValueError("材料库超过 2 MB 导入上限，请精简后再导出")
            Path(bpy.path.ensure_ext(self.filepath,".json")).write_bytes(payload)
            self.report({"INFO"},f"已导出全部 {len(data)} 组材料")
        except (ValueError,OSError) as exc:
            self.report({"WARNING"},str(exc))
            return {"CANCELLED"}
        return {"FINISHED"}


class FLATFAB_OT_stock_import(Operator,ImportHelper):
    bl_idname="flatfab.stock_import"
    bl_label="导入材料库"
    bl_description="一次导入 JSON 中的全部材料，不限组数，单文件最多 2 MB。同名保留本地预设。导入后通过搜索框选用材料"
    bl_options={"UNDO"}
    filter_glob:StringProperty(default="*.json",options={"HIDDEN"})

    def execute(self,context):
        from pathlib import Path
        p=context.scene.flatfab_settings
        try:
            raw=Path(self.filepath)
            if raw.stat().st_size>2_000_000:
                raise ValueError("单个材料库文件不能超过 2 MB")
            data=json.loads(raw.read_text(encoding="utf-8-sig"))
            if not isinstance(data,dict) or data.get("FlatFab")!=1 or not isinstance(data.get("materials"),dict):
                raise ValueError("不是 FlatFab 材料文件")
            pending={}
            for name,values in data["materials"].items():
                if not name.strip() or len(name)>128 or not isinstance(values,dict) or "solidify_thickness_mm" not in values:
                    raise ValueError("材料信息不完整")
                for key,value in values.items():
                    if key not in STOCK_FIELDS:
                        raise ValueError("未知参数 "+key)
                    field=p.bl_rna.properties[key]
                    if field.type=="FLOAT":
                        ok=type(value) in (int,float) and math.isfinite(value) and field.hard_min<=value<=field.hard_max
                    else:
                        ok=type(value) is type(getattr(p,key))
                    if not ok:
                        raise ValueError("无效参数 "+key)
                if not p.stock_presets.get(name):
                    pending[name]=json.dumps(values)
        except (OSError,ValueError,OverflowError) as exc:
            self.report({"WARNING"},str(exc))
            return {"CANCELLED"}
        for name,values in pending.items():
            item=p.stock_presets.add()
            item.name=name
            item.values=values
        self.report({"INFO"},f"新增 {len(pending)} 组，同名跳过 {len(data['materials'])-len(pending)} 组，共 {len(p.stock_presets)} 组")
        return {"FINISHED"}



class FLATFAB_OT_stock(Operator):
    bl_idname = "flatfab.stock"
    bl_label = "工程材料预设"
    bl_options = {"UNDO"}
    @classmethod
    def description(cls,context,properties):
        return {"SAVE":"保存当前参数。同名会更新，保留多个厚度时请分别命名，如透明板 3mm、透明板 5mm",
                "LOAD":"重新载入同名预设，放弃面板中未保存的材料修改",
                "REMOVE":"从当前场景移除同名预设，保留原板上的已有标记"}[properties.action]

    action: EnumProperty(items=(("SAVE","保存",""), ("LOAD","载入",""), ("REMOVE","删除","")))

    def execute(self, context):
        p = context.scene.flatfab_settings
        name = p.stock_name.strip()
        if not name:
            self.report({"WARNING"}, "请填写材料名")
            return {"CANCELLED"}
        presets = p.stock_presets
        item = presets.get(name)
        if self.action == "SAVE":
            if item is None:
                item = presets.add()
                item.name = name
            item.values = json.dumps({k: getattr(p,k) for k in STOCK_FIELDS})
        elif item is None:
            self.report({"WARNING"}, "请先选择已保存的材料")
            return {"CANCELLED"}
        elif self.action == "LOAD":
            _load_stock(p,item)
            self.report({"INFO"}, "已载入材料参数，使用实体化应用实测厚度")
        else:
            presets.remove(presets.find(name))
            p.stock_name = ""
        return {"FINISHED"}


def _gauge_widths(p):
    if p.gauge_range:
        n = int(math.floor((p.gauge_end-p.gauge_start+1e-5)/p.gauge_step_mm))
        if n<0 or n>=128:
            return [0]
        widths = [round(p.gauge_start+i*p.gauge_step_mm,4) for i in range(n+1)]
        if widths[-1]<p.gauge_end-.0001:
            widths.append(round(p.gauge_end,4))
        if len(widths)>128:
            return [0]
        return widths
    return [round(p.solidify_thickness_mm + i * p.gauge_step_mm, 4)
            for i in range(-p.gauge_pairs, p.gauge_pairs+1)]


def _gauge_shape(p, widths):
    depth = p.gauge_depth_mm
    height = depth + 10
    gap = max(4, p.solidify_thickness_mm)
    length = sum(widths) + gap * (len(widths) + 1)
    # Clockwise from the marked upper left corner, reversed for +Z.
    pts = [(0,height-2),(2,height)]
    labels = []
    x = gap
    for width in widths:
        r = min(width/2,depth*.99,p.gauge_radius)
        pts.append((x,height))
        for side in (0,1):
            cx = x+width-r if side else x+r
            for j in range(9 if r else 1):
                a=math.pi*(1+side*.5+j/16)
                pt=(cx+r*math.cos(a),height-depth+r+r*math.sin(a))
                if math.dist(pts[-1],pt)>1e-5:
                    pts.append(pt)
        pts.append((x+width,height))
        labels.append((x+width/2, width))
        x += width + gap
    pts.extend([(length,height),(length,0),(0,0)])
    return pts, length, height, labels


def _sample_tab(p,length):
    x = length+5+(p.kerf_mm if p.use_kerf else 0)
    d = p.gauge_depth_mm
    return [(x,0),(x,8),(x+4,8),(x+4,8+d),(x+12,8+d),(x+12,8),(x+16,8),(x+16,0)]


class FLATFAB_OT_calibrate(Operator):
    bl_idname="flatfab.calibrate"
    bl_label="保存试配"
    bl_description="输入试切后最合适的槽宽，按（槽宽 − 实测板厚）÷ 2 计算厚度单侧余量，保存或覆盖同名预设。已有连接需另行更新"
    bl_options={"UNDO"}

    def execute(self,context):
        p=context.scene.flatfab_settings
        fit=(p.gauge_choice-p.solidify_thickness_mm)/2
        prop=p.bl_rna.properties["joint_fit_mm"]
        if not p.stock_name.strip() or not prop.hard_min<=fit<=prop.hard_max:
            self.report({"WARNING"},"请填写材料名并检查余量范围")
            return {"CANCELLED"}
        p.joint_fit_mm=fit
        p.joint_tolerance_width_only=False
        return bpy.ops.flatfab.stock(action="SAVE")



class FLATFAB_OT_gauge_svg(Operator, ExportHelper):
    bl_idname = "flatfab.gauge_svg"
    bl_label = "单独导出试片 SVG"
    bl_description = "按当前实测厚度生成试片，使用导出区的切缝设置，不改变已有排版"
    filename_ext = ".svg"
    filter_glob: StringProperty(default="*.svg", options={"HIDDEN"})

    def execute(self, context):
        p = context.scene.flatfab_settings
        widths = _gauge_widths(p)
        if widths[0] <= 0 or (p.use_kerf and not 0 < p.kerf_mm < widths[0]):
            self.report({"ERROR"}, "请检查试片槽宽和切缝全宽")
            return {"CANCELLED"}
        pts, length, height, labels = _gauge_shape(p, widths)
        chain = pts + [pts[0]]
        try:
            if p.use_kerf:
                chain = _offset_contour(chain, p.kerf_mm / 2)
            _validate_outlines([("试片", [chain])])
            margin = 2 + (p.kerf_mm/2 if p.use_kerf else 0)
            w, h = length + 2*margin, height + 2*margin
            if p.gauge_tab:
                tab = _sample_tab(p,length)
                w = tab[-1][0]+2*margin
                tab.append(tab[0])
                if p.use_kerf:
                    tab = _offset_contour(tab,p.kerf_mm/2)
                _validate_outlines([("试片",[chain]),("插齿",[tab])])
            path = " L ".join(f"{x+margin:.6f},{height-y+margin:.6f}" for x,y in chain[:-1])
            lines = [
                f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.6f}mm" height="{h:.6f}mm" viewBox="0 0 {w:.6f} {h:.6f}">',
                f'<path id="cut" fill="none" stroke="black" stroke-width="{p.export_line_width_mm:.6f}" d="M {path} Z"/>'
            ]
            if p.gauge_tab:
                path = " L ".join(f"{x+margin:.6f},{height-y+margin:.6f}" for x,y in tab[:-1])
                lines.append(f'<path id="tab" fill="none" stroke="black" stroke-width="{p.export_line_width_mm:.6f}" d="M {path} Z"/>')
            if p.gauge_labels:
                lines.append('<g id="engrave" fill="#2255bb" text-anchor="middle" font-family="sans-serif">')
                for x, width in labels:
                    text = f"{width:.4f}".rstrip("0").rstrip(".")
                    size = min(1.6, (width+2)/len(text))
                    lines.append(f'<text x="{x+margin:.6f}" y="{height-4+margin:.6f}" font-size="{size:.3f}">{text}</text>')
                lines.append('</g>')
            lines.append('</svg>')
            with open(ensure_extension(self.filepath, "SVG"), "w", encoding="utf8") as out:
                out.write(chr(10).join(lines))
        except (OSError,RuntimeError) as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        self.report({"INFO"}, f"已导出 {len(widths)} 槽试片，尺寸单位 mm")
        return {"FINISHED"}


class FLATFAB_OT_gauge(Operator):
    bl_idname = "flatfab.gauge"
    bl_label = "生成公差测试板"
    bl_description = "在游标创建实体化试片，斜角端为最窄槽。选中试片后可单独展平"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT"

    def execute(self, context):
        scene = context.scene
        p = scene.flatfab_settings
        widths = _gauge_widths(p)
        if widths[0] <= 0 or (p.use_kerf and widths[0] <= p.kerf_mm):
            self.report({"WARNING"}, "最小槽宽必须大于零和启用的切缝宽度")
            return {"CANCELLED"}
        pts, _, _, _ = _gauge_shape(p, widths)
        name = f"试片_{widths[0]:g}-{widths[-1]:g}_步长{p.gauge_step_mm:g}"
        mesh = bpy.data.meshes.new(name)
        vertices = [(mm_to_bu(scene,x),mm_to_bu(scene,y),0) for x,y in reversed(pts)]
        mesh.from_pydata(vertices, [], [list(range(len(vertices)))])
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        context.collection.objects.link(obj)
        obj.location = scene.cursor.location
        obj["flatfab_gauge_mm"] = widths
        _assign_stock(obj,p)
        solid = obj.modifiers.new("FlatFab Solidify","SOLIDIFY")
        solid.thickness = mm_to_bu(scene,p.solidify_thickness_mm)
        solid.offset = 1
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        context.view_layer.objects.active = obj
        if p.gauge_tab:
            poly=_sample_tab(p,max(x for x,y in pts))
            tab=obj.copy()
            tab.data=bpy.data.meshes.new("配套插齿")
            tab.data.from_pydata([(mm_to_bu(scene,x),mm_to_bu(scene,y),0) for x,y in reversed(poly)],[],[list(range(len(poly)))])
            tab.data.update()
            tab.name="配套插齿"
            del tab["flatfab_gauge_mm"]
            context.collection.objects.link(tab)
            tab.select_set(True)
        scene.flatfab_last_result = "从斜角端起 (mm)  " + " / ".join(f"{w:g}" for w in widths)
        self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_PG_Settings(PropertyGroup):
    sync_uv: BoolProperty(name="含 UV", default=False, description="同步时按完整画布更新 FlatFab_Layout UV")
    stock_presets: CollectionProperty(type=FLATFAB_PG_Stock)
    min_web: FloatProperty(name="最窄留料",min=0,description="毫米，0 关闭。按平行或相向边之间的距离筛查")
    min_hole: FloatProperty(name="最小孔宽",min=0,description="毫米，按孔的最小包围宽度筛查")
    travel_check: FloatProperty(name="抽出距离",min=0,description="沿世界坐标轴试抽活动板，0 关闭")
    travel_axis: EnumProperty(description='沿世界坐标轴试抽最后选中的活动原板，正负号决定方向', name="抽出方向",items=[(x,x,"") for x in ("+Z","-Z","+X","-X","+Y","-Y")])
    travel_steps: IntProperty(description='把抽出距离分成多少步逐次检查。增加采样可减少漏检，也会增加耗时', name="采样",min=2,max=64,default=8)
    findings: StringProperty(options={"SKIP_SAVE"})
    finding_index: IntProperty(default=0,options={"SKIP_SAVE"})
    outline_scope: EnumProperty(description='按板件投影选择需倒圆的外角范围，单侧只处理该方向最外侧的角', name="外角范围",items=[("ALL","全部外角",""),("TOP","上侧",""),("BOTTOM","下侧",""),("LEFT","左侧",""),("RIGHT","右侧","")])
    outline_contacts: BoolProperty(description='跳过靠近连接板接触面的外角，减少圆角对配合的影响', name="避让接触边",default=True)
    outline_margin: FloatProperty(name="额外避让",min=0,description="孔槽和插齿周围的额外保护距离")
    mark_color: bpy.props.FloatVectorProperty(description='标记的 SVG 颜色，便于加工软件识别', name="颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0.13,0.46,0.86))
    mark_aci: IntProperty(description='标记的 DXF 颜色索引，范围 1 至 255', name="色号",min=1,max=255,default=4)
    mark_width: FloatProperty(description='标记的输出线宽（mm），不改变切缝补偿', name="线宽",min=.01,default=.1)
    score_color: bpy.props.FloatVectorProperty(description='浅刻线的 SVG 颜色，便于加工软件识别', name="颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0.7,0.2,0.8))
    score_aci: IntProperty(description='浅刻线的 DXF 颜色索引，范围 1 至 255', name="色号",min=1,max=255,default=5)
    score_width: FloatProperty(description='浅刻线的输出线宽（mm），不改变切缝补偿', name="线宽",min=.01,default=.1)
    guide_color: bpy.props.FloatVectorProperty(description='参考线的 SVG 颜色，便于加工软件识别', name="颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(.5,.5,.5))
    guide_aci: IntProperty(description='参考线的 DXF 颜色索引，范围 1 至 255', name="色号",min=1,max=255,default=9)
    guide_width: FloatProperty(description='参考线的输出线宽（mm），不改变切缝补偿', name="线宽",min=.01,default=.1)
    engrave_color: bpy.props.FloatVectorProperty(description='雕刻的 SVG 颜色，便于加工软件识别', name="颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0,0,0))
    engrave_aci: IntProperty(description='雕刻的 DXF 颜色索引，范围 1 至 255', name="色号",min=1,max=255,default=3)
    engrave_width: FloatProperty(description='雕刻的输出线宽（mm），不改变切缝补偿', name="线宽",min=.01,default=.1)
    sheet_color: bpy.props.FloatVectorProperty(description='板框的 SVG 颜色，便于加工软件识别', name="颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0,0,0))
    sheet_aci: IntProperty(description='板框的 DXF 颜色索引，范围 1 至 255', name="色号",min=1,max=255,default=8)
    sheet_width: FloatProperty(description='板框的输出线宽（mm），不改变切缝补偿', name="线宽",min=.01,default=.1)
    aux_layer: EnumProperty(description='选择标记、浅刻、参考、雕刻或板框。板框只能设置样式，不能写入自定义线', name="图层",items=[(k,k,"") for k in ("MARK","SCORE","GUIDE","ENGRAVE","SHEET")])
    aux_x: FloatProperty(description='线段起点 X，相对展平件局部原点输入毫米坐标', name="起 X",default=5)
    aux_y: FloatProperty(description='线段起点 Y，相对展平件局部原点输入毫米坐标', name="起 Y",default=5)
    aux_u: FloatProperty(description='线段终点 X，相对展平件局部原点输入毫米坐标', name="终 X",default=15)
    aux_v: FloatProperty(description='线段终点 Y，相对展平件局部原点输入毫米坐标', name="终 Y",default=5)
    aux_index: IntProperty(description='当前展平件的线段编号。相同编号覆盖，换新编号后写入可追加线段', name="线号",default=1,min=1)
    aux_show: BoolProperty(description='展开自定义图层参数。选中展平件后按局部毫米坐标写入线段', name="标记与浅刻线")
    engrave_price: FloatProperty(description='每米矢量刻线价格，仅统计 SCORE 与 ENGRAVE 线段，不含文字', name="刻线 / m",min=0)
    joint_labels: BoolProperty(description='在零件文字旁显示关联的连接号，建议先自动编号再导出', name="标注连接号")
    bill_group: BoolProperty(description='合并同张板上材料、厚度、镜像状态及轮廓等一致的零件，汇总数量和费用', name="合并相同轮廓")
    reuse_offcut: BoolProperty(name="优先利用余料",description="第一张板只用左下角指定的可用矩形，后续使用整张板材")
    offcut_w: FloatProperty(description='第一张余料可用矩形宽度（mm），不能超过整板宽度', name="可用宽",min=1,default=100)
    offcut_h: FloatProperty(description='第一张余料可用矩形高度（mm），不能超过整板高度', name="可用高",min=1,default=100)
    stock_rotate: BoolProperty(description='允许自动排版或手动旋转 90°。有纹理方向要求时关闭，然后重新标记原板', name="允许旋转",default=True)
    stock_mirror: BoolProperty(description='允许翻转排版方向。单面覆膜、镜面或有字图案建议关闭并重新标记', name="允许镜像",default=True)
    stock_color: StringProperty(description='输入颜色或饰面。同材料不同颜色将在多张排版时分开', name="颜色")
    stock_price: FloatProperty(description='每平方米材料单价，按零件净面积估算费用，不含余料损耗。0 表示不计费', name="材料 / m²",min=0)
    cut_price: FloatProperty(description='每米切割费用，乘以补偿后的刀路长度计入 BOM。0 表示不计费', name="切割 / m",min=0)
    stock_kerf: BoolProperty(name="按板补偿",description="使用各原板标记时保存的切缝全宽，未标记时使用当前值")
    gauge_range: BoolProperty(description='开启后自定起宽和终宽，最多 128 槽。关闭后以实测板厚为中心向两侧递增、递减', name="指定范围")
    gauge_start: FloatProperty(description='最窄槽宽（mm），例如 2.85。必须大于零和启用的切缝全宽', name="起宽",min=.01,default=2.85,precision=3)
    gauge_end: FloatProperty(description='最宽槽宽（mm），不得小于起宽。步长不能整除时，最后一槽仍取终宽', name="终宽",min=.01,default=3.15,precision=3)
    gauge_radius: FloatProperty(description='槽底两角的半径（mm）。0 为直角，自动限制在半槽宽与槽深以内', name="槽底圆角",min=0,precision=2)
    gauge_tab: BoolProperty(description='同时生成同厚试插片。试切后将插齿逐槽试插，找出松紧合适的槽宽', name="配套插齿")
    gauge_choice: FloatProperty(description='填入实际试插最合适的槽宽（mm）。例如实测板厚 3、槽宽 3.10，点保存试配得到单侧余量 0.05', name="试配槽宽",default=3,min=.01,precision=3)
    stock_pick: StringProperty(name="选用材料",description="搜索已保存的材料，选中立即载入厚度、公差、切缝、板材规格和单价。不会自动修改模型",update=_pick_stock,options={"SKIP_SAVE"})
    stock_name: StringProperty(name="材料名", description="用名称区分预设，例如透明亚克力 3mm 和透明亚克力 5mm。同名更新，换名另存")
    nominal_mm: FloatProperty(description='材料标称厚度（mm），用于记录规格。实体化和按板厚匹配使用实测厚度', name="标称厚度", min=0.01, default=3, precision=3)
    kerf_mm: FloatProperty(name="切缝全宽", min=0, default=0, precision=3,
                           description="实际切缝全宽，导出时每侧补偿一半")
    use_kerf: BoolProperty(name="切缝补偿", default=False,
                           description="仅偏移导出刀线，请关闭加工软件中的同类补偿")
    gauge_step_mm: FloatProperty(description='相邻槽宽的增量（mm）。例如从 2.85 到 3.15，步长 0.05 生成 7 槽', name="步长", min=0.001, default=0.05, precision=3)
    gauge_labels: BoolProperty(name="刻字", default=False, description="SVG 蓝色文字单独分组，请在加工软件中设为雕刻")
    gauge_pairs: IntProperty(description='实测板厚两侧各生成几档。设为 3 时加上中心槽共 7 槽，斜角端最窄', name="每侧档数", min=1, max=15, default=3)
    gauge_depth_mm: FloatProperty(description='从试片开口边到槽底的距离（mm），也决定配套插齿的伸出长度', name="槽深", min=1, default=12)

    output_collection: StringProperty(
        name="输出 Collection",
        default="FLAT_LAYOUT",
        description="展平结果存放位置",
    )
    prefix: StringProperty(description='新建展平件的名称前缀，用于在大纲视图中区分原板与刀线', name="名称前缀", default="FLAT_")
    solidify_thickness_mm: FloatProperty(
        name="板厚 (mm)", default=3.0, min=0.001, soft_max=100.0, precision=3,
        description="输入实测板厚（mm），用于实体化、试片中心槽和厚度匹配。载入材料不会改变现有板厚",
    )
    solidify_offset: EnumProperty(description='沿板面法线正向或反向增加板厚。若插槽开在错误一侧，请检查法线与偏移',
        name="实体化偏移",
        items=(("POSITIVE", "+1", "沿板面正法线实体化"), ("NEGATIVE", "-1", "沿板面反法线实体化")),
        default="POSITIVE",
    )
    projection_mode: EnumProperty(
        name="板面识别",
        description="自动寻找最大板面，或直接指定物体的局部厚度轴",
        items=(
            ("AUTO", "自动（主平面）", "按平行面总面积自动识别板面"),
            ("LOCAL_Z", "Local Z", "把物体 Local Z 当作板厚方向"),
            ("LOCAL_Y", "Local Y", "把物体 Local Y 当作板厚方向"),
            ("LOCAL_X", "Local X", "把物体 Local X 当作板厚方向"),
        ),
        default="AUTO",
    )
    angle_tolerance: FloatProperty(
        name="角度容差 (°)",
        description="判断两个面是否近似平行，单位为度",
        default=2.0,
        min=0.05,
        max=15.0,
        precision=2,
    )
    plane_tolerance_mm: FloatProperty(description='判断顶点是否位于同一板面的距离容差（mm）',
        name="平面距离容差 (mm)", default=0.05, min=0.001, soft_max=2.0, precision=3
    )
    gap_mm: FloatProperty(description='相邻零件之间预留的净间距（mm），多张排版会同时考虑切缝',
        name="零件间距 (mm)", default=10.0, min=0.0, soft_max=100.0, precision=2
    )
    row_width_mm: FloatProperty(
        name="自由排版宽度 (mm)",
        description="未启用板材尺寸时使用；0 = 不换行",
        default=1000.0,
        min=0.0,
        soft_max=5000.0,
        precision=1,
    )
    usage_report: StringProperty(options={"SKIP_SAVE"})
    show_usage: BoolProperty(description='显示上一次利用率统计，调整排版后请重新统计', name="上次统计",default=True)
    contour_nesting: BoolProperty(name="利用凹口与内孔", default=False,
                                 description="尝试按真实轮廓嵌套，复杂零件计算较慢，请复核切割顺序")
    number_prefix: StringProperty(description='零件号的开头，例如 P 会生成 P001、P002。已有同前缀编号尽量保留', name="编号前缀",default="P",maxlen=16)
    label_mode: EnumProperty(description='选择导出时显示编号、名称或两者。未编号时使用原板名', name="标注", items=(("NAME","名称",""),("CODE","编号","未编号则用名称"),
                             ("BOTH","编号与名称","")),default="NAME")
    split_cuts: BoolProperty(description='把内孔和外轮廓分成独立切割图层，方便在加工软件中先切内孔', name="分层切割",default=False)
    inner_color: bpy.props.FloatVectorProperty(description='内孔的 SVG 颜色，便于加工软件识别', name="内孔颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0,0.4,1))
    outer_color: bpy.props.FloatVectorProperty(description='外框的 SVG 颜色，便于加工软件识别', name="外框颜色",subtype="COLOR_GAMMA",size=3,min=0,max=1,default=(0.95,0.1,0))
    inner_width: FloatProperty(description='内孔的输出线宽（mm），不改变切缝补偿', name="内孔线宽",default=0.1,min=0.001,precision=3)
    inner_aci: IntProperty(description='内孔的 DXF 颜色索引，范围 1 至 255', name="内孔色号",min=1,max=255,default=5)
    outer_aci: IntProperty(description='外框的 DXF 颜色索引，范围 1 至 255', name="外框色号",min=1,max=255,default=1)
    nut_origin: EnumProperty(name="沿边基准",description="从开口边两端向内量距、从边中心偏移，或按游标沿边投影定位",
        items=(("START","起点","左端或下端"),("CENTER","中点","从开口边中点偏移"),
               ("END","终点","右端或上端"),("CURSOR","游标","取游标沿开口边的投影")),default="CENTER")
    nut_edge: EnumProperty(description='选择螺丝从哪条直边进入，方向按板件局部投影判断。横移沿选定边计算', name="开口边",items=[(k,n,"") for k,n in zip("BTRL","下上右左")])
    nut_spec: EnumProperty(description='M3、M4、M5 提供起始尺寸，选择手动可按实物调整螺母宽、厚和螺丝通道宽', name="规格",items=[(k,k,"") for k in ("M3","M4","M5","手动")])
    nut_width: FloatProperty(description='螺母对边宽加装配间隙（mm），决定横向卡槽宽度，必须大于螺丝孔径', name="螺母宽",default=5.7,min=.1)
    nut_height: FloatProperty(description='沿螺丝轴向的螺母厚度加间隙（mm），决定横向卡槽占用的深度', name="螺母厚",default=2.6,min=.1)
    nut_depth: FloatProperty(description='从开口板边到螺母槽近边的距离（mm），不含螺母厚度。根据螺丝长度和留边调整', name="距边",default=6,min=.1)
    nut_bore: FloatProperty(description='螺丝通过的直槽宽度（mm），应按螺杆外径和所需间隙设置', name="孔径",default=3.3,min=.1)
    hole_group: IntProperty(description='同一原板内的孔组编号。相同编号更新，换新编号可保留已有孔组', name="孔组",min=1,default=1)
    hole_kind: EnumProperty(description='选择通孔、沉头标记或 T 型螺母槽。沉头仅附加 SVG 与 DXF 参考圆，需另行加工', name="孔型",items=(("CIRCLE","圆孔",""),("RECT","矩形",""),("ROUND","圆角矩形",""),
                    ("SLOT","长圆孔",""),("SINK","沉头标记","通孔加 SVG/DXF 沉头标记"),("CUSTOM","自定义",""),("NUT","T 型螺母槽","")))
    show_plate_names: BoolProperty(name="板名",description="在可见网格及展平件上显示原板名称，不写入切割文件",default=False)
    show_hole_numbers: BoolProperty(name="孔号",description="显示选中原板的孔组编号，当前组为绿色，阵列共用编号，不写入切割文件",default=False)
    hole_origin: EnumProperty(name="定位基准",description="按板面局部方向从角、边中点、中心或游标投影定位整组孔",default="CENTER",
        items=[(key,label,"以板面外轮廓包围框的"+label+"为基准，边距正值朝板内，阵列按整组中心定位")
               for row in _HOLE_GRID for key,label in row]+[
               ("CURSOR","3D 游标","将游标投影到板面并保存基准，更新时保留原点，可重新取点")])
    hole_x: FloatProperty(description='孔组中心到所选侧边的距离或水平偏移（mm），边距正值朝板内。螺母槽沿开口边移动', name="横移",default=0)
    hole_y: FloatProperty(description='孔组中心到所选上下边的距离或垂直偏移（mm），边距正值朝板内', name="纵移",default=0)
    hole_angle: FloatProperty(description='每个孔绕自身中心旋转的角度，单位为度，阵列方向不变', name="旋转 °",default=0)
    hole_w: FloatProperty(description='圆孔填直径，其他孔填轮廓宽度（mm），未计入切缝补偿', name="宽",min=0.01,default=6)
    hole_h: FloatProperty(description='旋转前的孔高（mm），长圆孔两端按短边的一半倒圆', name="高",min=0.01,default=4)
    hole_mark: FloatProperty(description='沉头加工参考圆直径（mm），需大于通孔直径。通过 SVG 或 DXF 的 MARK 输出', name="沉头直径",min=0.01,default=10)
    hole_r: FloatProperty(description='矩形孔四角的内圆角半径（mm），不能大于短边的一半', name="圆角",min=0.01,default=1)
    hole_nx: IntProperty(description='沿横向排列的孔数。螺母槽沿所选开口边排列，以整组中心定位', name="列数",min=1,max=64,default=1)
    hole_ny: IntProperty(description='垂直方向的孔数，1 表示只生成一行', name="行数",min=1,max=64,default=1)
    hole_dx: FloatProperty(description='相邻两列孔中心的距离（mm），螺母槽沿开口边测量。应预留足够材料', name="列距",min=0.01,default=12)
    hole_dy: FloatProperty(description='相邻两行孔中心的距离（mm），只有一行时不生效', name="行距",min=0.01,default=12)
    hole_points: StringProperty(description='以毫米输入轮廓点，逗号分隔 X 和 Y，分号分隔点。例如 -4,-3;4,-3;0,4。自动闭合', name="轮廓",default="-4,-3;4,-3;0,4")
    multi_sheet: BoolProperty(name="多张分材排版", default=False,
                              description="按材料名称与实际厚度分张，另起新板，板间隔 20 mm")
    use_sheet_size: BoolProperty(
        name="按板材尺寸排版",
        description="使用指定板材宽高与边距作为排版边界",
        default=False,
    )
    sheet_width_mm: FloatProperty(description='单张原材料的可用宽度（mm），多张排版统一使用此规格',
        name="板材宽度 (mm)", default=600.0, min=1.0, soft_max=5000.0, precision=1
    )
    sheet_height_mm: FloatProperty(description='单张原材料的可用高度（mm），混合板厚也使用同一板面规格',
        name="板材高度 (mm)", default=400.0, min=1.0, soft_max=5000.0, precision=1
    )
    sheet_margin_mm: FloatProperty(description='零件与原材料边缘之间的预留距离（mm）',
        name="板材边距 (mm)", default=10.0, min=0.0, soft_max=100.0, precision=2
    )
    sort_mode: EnumProperty(description='决定自动排版时各零件进入排版的先后次序',
        name="排版排序",
        items=(
            ("AREA_DESC", "面积大优先", "较大零件先排"),
            ("LONG_DESC", "长边大优先", "长边较大的零件先排"),
            ("NAME", "按名称", "按物体名称排序"),
        ),
        default="AREA_DESC",
    )
    long_side_horizontal: BoolProperty(
        name="展平时长边横放",
        description="若展平后高度大于宽度，则把局部几何旋转 90°",
        default=True,
    )
    allow_rotate_90: BoolProperty(
        name="排版允许旋转 90°",
        description="当剩余宽度不足时允许把零件旋转 90°以改善矩形排版",
        default=True,
    )
    use_modifiers: BoolProperty(
        name="包含修改器结果",
        description="读取 Boolean 等修改器计算后的最终几何",
        default=True,
    )
    include_accessories: BoolProperty(name="带配件",default=True,
        description="首次展平两块连接原板时自动加入插销或锁片，原位更新不增加零件")
    clear_before_build: BoolProperty(
        name="生成前清空旧结果",
        description="只删除本插件生成并带标记的旧展平对象",
        default=True,
    )
    use_lock_groups: BoolProperty(
        name="锁组作为整体",
        description="保留方向时，把同一 lock 组内的多个零件视为一个整体移动",
        default=True,
    )
    use_name_lock_groups: BoolProperty(
        name="从名称识别锁组",
        description="识别名称中的 _lock1、_lock2 等 token；源物体名称也会被检查",
        default=True,
    )
    lock_group_name: StringProperty(
        name="锁组名称",
        description="给选中展平零件指定锁组，例如 lock1；不写 lock 前缀也会自动补上",
        default="lock1",
    )

    # Parametric joints
    joint_type: EnumProperty(description='按两块原板的接触方式选择连接，选中已有连接的原板可自动载入参数',
        name="连接类型",
        items=(
            ("EDGE_INSERT", "边插", "自动识别边贴面关系；边侧插齿，面侧插槽"),
            ("CROSS", "十字插", "两板交叉重叠，按分割比例切出互补槽"),
            ("EDGE_CONNECT", "边连接", "A/B 共面贴边，生成锯齿或楔形拼接"),
            ("H_CLASP", "h 扣插", "两块垂直贴边板材生成互锁 h 形扣舌"),
            ("THROUGH", "贯穿", "自动判断贯穿方，并在接收板生成多区间投影槽"),
            ("LATCH", "可拆卸连接", "可拆卸连接"),
            ("WEDGE", "楔形锁紧", "楔形锁紧"),
            ("SLIDE", "滑轨插槽", "滑轨插槽"),
            ("KEY", "独立插销", "独立插销"),
        ),
        default="EDGE_INSERT",
    )
    joint_round_slots: BoolProperty(description='对插槽切割轮廓的拐角倒圆，更新连接后同步刀线', name="插槽圆角", default=False)
    joint_radius_mm: FloatProperty(description='槽内圆角半径（mm），请按槽宽及配合要求设置', name="半径 (mm)", default=1.5, min=0.01)
    joint_lead_mm: FloatProperty(name="导入倒角 (mm)", min=0, default=0, precision=2,
                                 description="切去插齿自由端的两个角，0 关闭，保留齿根与槽宽")
    pin_width: FloatProperty(description='双燕尾插销中部最窄处宽度（mm），两端会加宽', name="腰宽",default=8,min=1)
    pin_depth: FloatProperty(description='插销从共边向每块板伸入的深度（mm）', name="单侧深",default=9,min=1)
    pin_gap: FloatProperty(description='每侧装配间隙（mm），两侧合计为此值的两倍', name="单侧间隙",default=0.1,min=0)
    rail_width: FloatProperty(description='插舌沿接触边的宽度（mm），需给滑动或锁孔留出空间', name="插舌宽",default=14,min=1)
    rail_travel: FloatProperty(description='从一端滑到另一端的总行程（mm），初始位置居中', name="总行程",default=20,min=0)
    lock_stock: FloatProperty(description='独立锁片或直销使用的板厚（mm），决定插舌横孔宽度', name="锁片厚",default=3,min=0.1)
    lock_height: FloatProperty(description='锁孔沿插舌伸出方向的净高（mm），不含两侧间隙', name="锁孔净高",default=5,min=1)
    lock_length: FloatProperty(description='锁片或直销全长（mm），应足以穿过插舌并在两侧露出', name="锁片长",default=24,min=2)
    lock_taper: FloatProperty(description='楔片两端的高度差（mm）。相同长度下差值越大，斜度越大', name="高差",default=2,min=0.1)
    lock_tip: FloatProperty(description='横孔外沿至插舌末端保留的材料长度（mm）', name="端部留边",default=3,min=0.1)
    lock_head: FloatProperty(description='直销挡头比销身多出的高度（mm），用于单侧限位', name="头部加高",default=3,min=0.1)
    joint_extension_mm: FloatProperty(name="插齿额外伸出 (mm)", default=0.0, description="负值内缩，正值伸出")
    outline_radius_mm: FloatProperty(description='板面外角半径（mm），会进入实际切割轮廓', name="轮廓半径 (mm)", min=0.1, default=2, soft_max=10, precision=2)
    bevel_mm: FloatProperty(description='厚度倒角 0 至 3 mm。设为 0 后点击移除倒角，保留平面轮廓圆角和切割刀线', name="板件倒角 (mm)", default=1.0, min=0.0, max=3.0)
    joint_tolerance_mm: FloatProperty(
        name="单侧公差 (mm)", min=0.0, soft_max=5.0, precision=3,
        get=lambda self: self.get("joint_tolerance_mm", self.solidify_thickness_mm * 0.5),
        set=lambda self, value: self.__setitem__("joint_tolerance_mm", value),
        description="公差只放大插槽/插孔，不改变插齿",
    )
    joint_fit_mm: FloatProperty(description='槽厚方向每侧的余量（mm），正值放松，负值收紧。关闭仅宽度公差后生效', name="厚度单侧余量 (mm)", default=0, precision=3)
    joint_tolerance_width_only: BoolProperty(
        name="仅宽度公差",
        default=True,
        description="启用后只放大齿宽/槽长方向，不再放大用于容纳另一块板材厚度的槽宽",
    )
    joint_allow_boundary_insert: BoolProperty(
        name="允许板面边界开放插槽",
        default=True,
        description="边插接触线位于接收板轮廓边缘时也生成插齿，并在接收板生成向边缘敞开的插槽",
    )
    joint_detect_tolerance_mm: FloatProperty(
        name="贴合识别容差 (mm)", default=1.0, min=0.01, soft_max=10.0, precision=3,
        description="用于识别边插的边-面贴合、或两块共面板是否真正贴边",
    )
    joint_angle_tolerance_deg: FloatProperty(description='判定两板接触角度时允许的误差，单位为度',
        name="角度识别容差 (°)", default=5.0, min=0.1, max=20.0, precision=2,
    )
    joint_tooth_mode: EnumProperty(description='平均齿均匀分配，点齿指定宽度和边距，标记齿逐个设置位置',
        name="齿模式",
        items=(
            ("AVERAGE", "平均齿", "沿整条贴合边自动均匀分配锯齿"),
            ("POINT", "点齿", "按数量均匀放置固定宽度的局部齿"),
            ("MARK", "标记齿", "按逐个标记的间距和宽度生成不均匀齿"),
        ),
        default="AVERAGE",
    )
    joint_average_input: EnumProperty(description='选择按齿数均分或按指定宽度计算插齿',
        name="平均齿输入",
        items=(("COUNT", "按齿数", "指定 A 齿数量"), ("WIDTH", "按目标齿宽", "按目标齿宽自动估算齿数并重新均分")),
        default="COUNT",
    )
    joint_tooth_count: IntProperty(description='接触边上的插齿数。边连接模式下表示齿对数', name="齿数", default=4, min=1, soft_max=50)
    joint_tooth_width_mm: FloatProperty(
        name="齿宽 (mm)", default=50.0, min=0.001, soft_max=500.0, precision=2,
    )
    joint_point_edge_distance_mm: FloatProperty(
        name="边缘距离 (mm)", default=50.0, min=0.0, soft_max=500.0, precision=2,
        description="点齿模式下板边到最外侧点齿边缘的距离；不参与齿间均匀间隙计算，可设为 0",
    )
    joint_markers: CollectionProperty(type=FLATFAB_PG_JointMarker)
    joint_cross_ratio: FloatProperty(description='十字交叉处两块板开槽深度的分配比例，50 表示对半', name="分割比例 (%)", default=50, min=1, max=99)
    joint_cross_reverse: BoolProperty(
        name="反转半齿 / 进入方向", default=False,
        description="交换十字插两块板各自承担的槽段，并反转优先进入方向",
    )
    joint_through_reverse: BoolProperty(
        name="反转贯穿方", default=False,
        description="贯穿默认自动选择较局部的板作为贯穿片；自动判断不符合装配意图时反转",
    )
    joint_edge_depth_mm: FloatProperty(description='边连接的齿向对面板件嵌入的深度（mm）',
        name="连接齿深度 (mm)", default=10.0, min=0.001, soft_max=200.0, precision=2,
    )
    joint_edge_wedge: BoolProperty(description='启用楔形齿，用宽度差形成咬合', name="楔形 / 拼图齿", default=False)
    joint_edge_wedge_ratio: FloatProperty(
        name="楔形扩张", default=0.20, min=0.0, max=0.45, subtype="FACTOR", precision=2,
        description="齿尖相对齿根的横向扩张比例",
    )
    joint_h_tongue_length_mm: FloatProperty(
        name="插舌长度 (mm)", default=10.0, min=0.001, soft_max=200.0, precision=2,
        description="h 扣末端沿公共边继续伸出的锁定长度",
    )
    joint_h_total_length_mm: FloatProperty(
        name="总体长度 (mm)", default=30.0, min=0.002, soft_max=500.0, precision=2,
        description="沿公共边的根部长度与插舌长度之和",
    )
    joint_h_count: IntProperty(description='沿两板公共边排列的扣舌数量', name="h 扣数量", default=2, min=1, soft_max=50)
    joint_h_reverse: BoolProperty(
        name="翻转扣插方向", default=False,
        description="交换两块板扣舌的伸出朝向，从而改变插入方向",
    )
    joint_h_chamfer_mm: FloatProperty(
        name="扣舌倒角 (mm)", default=1.0, min=0.0, soft_max=10.0, precision=2,
        description="h 扣外侧转角与插舌自由端的直线倒角；过大时自动限制",
    )

    square_packing: BoolProperty(
        name="方形拼板",
        default=False,
        description="自动估算接近正方形的排版行宽；固定板材模式下仍受板材可用宽度限制",
    )

    # UI fold state
    workflow: EnumProperty(name="工作流程",items=(
        ("PARTS","板件","材料、试片、实体化、开孔和倒角"),
        ("JOINTS","装配","参数化连接、干涉检查和连接记录"),
        ("LAYOUT","排版","板材规格、展平、锁组和重排"),
        ("OUTPUT","输出","加工图层、编号、刀线检查、UV 与导出")),default="PARTS")
    record_search: StringProperty(description='输入原板名称、连接模式或编号，筛选连接记录', name="查找板名、模式或编号",options={"TEXTEDIT_UPDATE","SKIP_SAVE"})
    record_selected: BoolProperty(description='只列出与选中原板有关的连接，取消后恢复全部记录', name="仅显示与选中原板相关的连接",options={"SKIP_SAVE"})
    show_projection: BoolProperty(description='展开板面识别、角度和面差容差设置', name="投影与识别")
    show_rates: BoolProperty(description='设置估算 BOM 费用使用的材料、切割和刻线单价', name="加工单价")
    ui_detection: BoolProperty(description='修改自动识别板面接触时使用的距离和角度容差', name="接触检测设置", default=False)

    export_format: EnumProperty(description='SVG 和 DXF 支持分层加工。PDF 用于按实际尺寸输出页面',
        name="导出格式",
        items=(
            ("SVG", "SVG", "矢量切割文件，页面单位明确为 mm"),
            ("DXF", "DXF", "AutoCAD DXF，坐标单位为 mm"),
            ("PDF", "PDF", "矢量 PDF，页面按 1:1 物理尺寸生成"),
        ),
        default="SVG",
    )
    export_scope: EnumProperty(description='选择导出整个排版或仅选中的原板及其对应展平件',
        name="导出范围",
        items=(
            ("ALL", "全部展平结果", "导出输出 Collection 中的全部 FlatFab 零件"),
            ("SELECTED", "仅选中的展平结果", "只导出当前选中的 FlatFab 零件"),
        ),
        default="ALL",
    )
    export_page_mode: EnumProperty(description='按板材尺寸保留排版原点，按内容包围框则裁至零件范围并添加边距',
        name="页面尺寸",
        items=(
            ("CONTENT", "按内容包围框", "按实际轮廓自动生成最小页面并添加导出边距"),
            ("SHEET", "按板材尺寸", "使用板材宽度和高度作为 SVG/PDF 页面或 DXF 布局边界"),
        ),
        default="SHEET",
    )
    export_margin_mm: FloatProperty(description='内容包围框四周额外保留的空白（mm）',
        name="导出边距 (mm)", default=5.0, min=0.0, soft_max=100.0, precision=2
    )
    export_line_width_mm: FloatProperty(
        name="线宽 (mm)",
        description="SVG/PDF 可见线宽；DXF 几何仍是零宽中心线",
        default=0.10,
        min=0.001,
        soft_max=2.0,
        precision=3,
    )
    export_sheet_border: BoolProperty(
        name="导出板材边框",
        description="把页面/板材矩形也写入文件；激光软件可能会把它识别为切割线",
        default=False,
    )
    export_labels: BoolProperty(
        name="导出零件名称",
        description="增加文字标签作为 ENGRAVE/文本信息；默认关闭以避免被误切",
        default=False,
    )
    label_size_mm: FloatProperty(description='导出时零件标签的文字高度（mm）',
        name="标签字号 (mm)", default=4.0, min=0.5, soft_max=30.0, precision=1
    )


# -----------------------------------------------------------------------------
# Operators
# -----------------------------------------------------------------------------


class FLATFAB_OT_flatten_selected(Operator):
    bl_idname = "flatfab.flatten_selected"
    bl_label = "1:1 展平选中板件"
    bl_description = "将选中的刚性平板零件正投影为真实尺寸 XY 切割轮廓"
    bl_options = {"REGISTER", "UNDO"}

    refresh: BoolProperty(default=False, options={"SKIP_SAVE", "HIDDEN"})
    sync_all: BoolProperty(default=False, options={"SKIP_SAVE", "HIDDEN"})
    changed_only: BoolProperty(default=False,options={"SKIP_SAVE","HIDDEN"})
    checked_sync: BoolProperty(default=False, options={"SKIP_SAVE", "HIDDEN"})

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT"

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        source_objects = []
        selected_flat = False
        collection = bpy.data.collections.get(settings.output_collection)
        inputs = context.selected_objects
        if self.sync_all or self.changed_only:
            inputs = generated_objects(collection) if collection else []
            if self.changed_only:
                inputs=[o for o in inputs if not _source(o) or o.get("ff_state")!=_cut_state(_source(o),scene,settings)
                        or o.get("ff_outline")!=_mesh_stamp(o.data)]
                if not inputs:
                    self.report({"INFO"},"没有过期刀线")
                    return {"FINISHED"}
        for obj in inputs:
            if obj.type != "MESH" or obj.get(JOINT_HELPER_TAG) or obj.get(SHEET_TAG):
                continue
            if obj.get(GENERATED_TAG):
                selected_flat = True
                obj = _source(obj)
                if not obj:
                    self.report({"ERROR"}, "找不到原板件，已保留原排版")
                    return {"CANCELLED"}
            if obj not in source_objects:
                source_objects.append(obj)
        try:
            context.view_layer.update()
            _separate_copies(context,source_objects)
            if settings.include_accessories and not (self.refresh or selected_flat or self.sync_all):
                selected = set(source_objects)
                for r in scene.flatfab_joints:
                    if r.joint_type in EXTRA_MODES and r.insert and r.insert not in selected and all(
                            obj in selected for obj in _ends(r)):
                        source_objects.append(r.insert)
            _check_connections(scene, source_objects)
        except Exception as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}

        if not source_objects:
            self.report({"ERROR"}, "请先展平板件" if self.sync_all else "请先选中至少一个 Mesh 板件")
            return {"CANCELLED"}

        output_collection = get_or_create_collection(
            scene, settings.output_collection.strip() or "FLAT_LAYOUT"
        )

        old = generated_objects(output_collection)
        local = self.refresh or selected_flat
        by_source = {}
        for item in old:
            source = _source(item)
            if source in source_objects:
                if local and source in by_source:
                    self.report({"ERROR"}, f"{source.name} 有多个展平件，请先消除重复")
                    return {"CANCELLED"}
                by_source[source] = item
        if by_source and not local and not settings.clear_before_build:
            self.report({"WARNING"},"选中板件已在排版中，请使用原位更新或仅选择新增板件")
            return {"CANCELLED"}
        if local and len(by_source) != len(source_objects):
            self.report({"ERROR"}, "部分板件尚未展平，请先使用展平")
            return {"CANCELLED"}

        # Project nominal cutting dimensions before the edge finishing pass.
        finishing = [mod for obj in source_objects for mod in obj.modifiers
                     if mod.name == BEVEL_NAME and mod.type == "BEVEL" and mod.show_viewport]
        try:
            for mod in finishing:
                mod.show_viewport = False
            depsgraph = context.evaluated_depsgraph_get()
            created = []
            failed = []
            bevels = enabled_bevel_objects(source_objects) if settings.use_modifiers else []

            for obj in source_objects:
                try:
                    flat_obj, _width, _height = flatten_object(
                        obj, depsgraph, output_collection, scene, settings
                    )
                    created.append(flat_obj)
                except Exception as exc:
                    failed.append((obj.name, str(exc)))

        finally:
            for mod in finishing:
                mod.show_viewport = True

        layout_info = None
        try:
            if failed:
                raise RuntimeError(" / ".join(f"{name} {msg}" for name, msg in failed[:3]))
            if local:
                for item in created:
                    previous = by_source[_source(item)]
                    item.matrix_world = previous.matrix_world.copy()
                    if _VIEW_SHIFT in previous:
                        item[_VIEW_SHIFT] = list(previous[_VIEW_SHIFT])
            else:
                context.view_layer.update()
                if _multi(settings) and old and not settings.clear_before_build:
                    raise RuntimeError("多张排版请启用生成前清空旧结果，或使用原位更新")
                layout_info = _pack_many(scene,created,initial=True) if _multi(settings) else arrange_objects(scene, settings, created)
                if old and not settings.clear_before_build:
                    context.view_layer.update()
                    origin = Vector((*old[0].get(_VIEW_SHIFT,(0.,0.)),0.))
                    right = combined_world_xy_bounds_bu(old)[2]
                    dx = right - origin.x + mm_to_bu(scene, max(1.,settings.gap_mm))
                    for item in created:
                        matrix = item.matrix_world.copy()
                        matrix[0][3] += dx
                        _show_at(item, matrix, origin)
            context.view_layer.update()
            if self.checked_sync or local:
                combined=created+[o for o in old if o not in by_source.values()]
                if self.checked_sync:
                    _check_output(scene,combined)
                else:
                    _check_lines(scene,combined)
                page = compute_export_page(settings, _manufacturing_data(scene, combined))
                if page["overflow"]:
                    raise RuntimeError("同步后超出页面，请调整板材或导出页面")
            else:
                for item in created:
                    _check_lines(scene, [item])
        except Exception as exc:
            for item in created:
                _remove_flat(item)
            self.report({"ERROR"}, ("保留原排版，" + str(exc))[:240])
            return {"CANCELLED"}

        if created:
            if local:
                for index, item in enumerate(created):
                    previous = by_source[_source(item)]
                    old_mesh = previous.data
                    previous.data = item.data
                    for key in item.keys():
                        previous[key] = item[key]
                    bpy.data.objects.remove(item, do_unlink=True)
                    if not old_mesh.users:
                        bpy.data.meshes.remove(old_mesh)
                    created[index] = previous
            elif settings.clear_before_build:
                for previous in old:
                    _remove_flat(previous)
                for item in created:
                    item.name = settings.prefix + _source_name(item)
            _frame_layout(context, output_collection, fresh=not local and (not old or settings.clear_before_build))

            bpy.ops.object.select_all(action="DESELECT")
            for obj in created:
                obj.select_set(True)
            context.view_layer.objects.active = created[0]

        scene.flatfab_last_result = f"原位更新 {len(created)} 个板件。" if local else f"完成 {len(created)} 个板件。"

        if layout_info and layout_info["rotated_count"]:
            scene.flatfab_last_result += f" 排版旋转 {layout_info['rotated_count']} 个。"
        if layout_info and layout_info["overflow"]:
            scene.flatfab_last_result += f" 有 {len(layout_info['overflow'])} 个超出板材边界。"
        if bevels:
            scene.flatfab_last_result += (
                f" 注意：{len(bevels)} 个源物体启用了 Bevel，外轮廓可能取到倒角后的平面。"
            )

        if not created:
            self.report({"ERROR"}, scene.flatfab_last_result)
            return {"CANCELLED"}

        if failed or bevels or (layout_info and layout_info["overflow"]):
            self.report({"WARNING"}, scene.flatfab_last_result[:250])
        else:
            self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_repack(Operator):
    bl_idname = "flatfab.repack"
    bl_label = "重新排版"
    bl_description = "按当前板材、间距、旋转和排序设置重新排列已有展平结果"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"ERROR"}, "找不到输出 Collection")
            return {"CANCELLED"}

        objects = generated_objects(collection)
        if not objects:
            self.report({"ERROR"}, "输出 Collection 中没有本插件生成的对象")
            return {"CANCELLED"}

        try:
            context.view_layer.update()
            info = _repack_layout(scene, objects, preserve=False)
        except Exception as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        _frame_layout(context, collection, fresh=True)

        scene.flatfab_last_result = f"已重新排版 {len(objects)} 个板件"
        if info["rotated_count"]:
            scene.flatfab_last_result += f"，其中旋转 {info['rotated_count']} 个"
        if info["overflow"]:
            scene.flatfab_last_result += f"；{len(info['overflow'])} 个超出板材边界"
            self.report({"WARNING"}, scene.flatfab_last_result)
        else:
            scene.flatfab_last_result += "。"
            self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_repack_preserve(Operator):
    bl_idname = "flatfab.repack_preserve"
    bl_label = "保留方向"
    bl_description = "只平移现有零件进行排版；保留当前旋转、镜像、缩放以及锁组内部相对位置"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"ERROR"}, "找不到输出 Collection")
            return {"CANCELLED"}

        objects = generated_objects(collection)
        if not objects:
            self.report({"ERROR"}, "输出 Collection 中没有本插件生成的对象")
            return {"CANCELLED"}

        try:
            context.view_layer.update()
            info = _repack_layout(scene, objects, preserve=True)
        except Exception as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        _frame_layout(context, collection, fresh=True)

        scene.flatfab_last_result = f"保留方向 {len(objects)} 个板件"
        if info["group_count"]:
            scene.flatfab_last_result += (
                f"；识别 {info['group_count']} 个锁组 / {info['locked_parts']} 个组内零件"
            )
        if info["overflow"]:
            scene.flatfab_last_result += f"；{len(info['overflow'])} 个排版单元超出板材边界"
            self.report({"WARNING"}, scene.flatfab_last_result)
        else:
            scene.flatfab_last_result += "。"
            self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_mirror_selected(Operator):
    bl_idname = "flatfab.mirror_selected"
    bl_label = "镜像选中零件"
    bl_description = "围绕当前选中零件整体的中心沿板面 X/Y 镜像；保持组内相对关系"
    bl_options = {"REGISTER", "UNDO"}

    axis: EnumProperty(
        name="镜像轴",
        items=(("X", "X", "板面世界 X 镜像"), ("Y", "Y", "板面世界 Y 镜像")),
        default="X",
    )

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and any(
            obj.type == "MESH" and obj.get(GENERATED_TAG, False)
            for obj in context.selected_objects
        )

    def execute(self, context):
        objects = [
            obj for obj in context.selected_objects
            if obj.type == "MESH" and obj.get(GENERATED_TAG, False)
        ]
        if any(not _allowed(o,"mirror") for o in objects):
            self.report({"WARNING"},"材料限制该操作，请检查纹理方向或镜像设置")
            return {"CANCELLED"}
        mirror_objects_world(objects, self.axis)
        _frame_layout(context, bpy.data.collections.get(context.scene.flatfab_settings.output_collection))
        context.scene.flatfab_last_result = f"已沿局部 {self.axis} 镜像 {len(objects)} 个零件。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_rotate_selected_90(Operator):
    bl_idname = "flatfab.rotate_selected_90"
    bl_label = "旋转选中零件 90°"
    bl_description = "围绕当前选中零件整体的中心旋转 90°；多选时保持彼此相对位置"
    bl_options = {"REGISTER", "UNDO"}

    direction: EnumProperty(
        name="方向",
        items=(("CCW", "+90°", "逆时针 90°"), ("CW", "-90°", "顺时针 90°")),
        default="CCW",
    )

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and any(
            obj.type == "MESH" and obj.get(GENERATED_TAG, False)
            for obj in context.selected_objects
        )

    def execute(self, context):
        objects = [
            obj for obj in context.selected_objects
            if obj.type == "MESH" and obj.get(GENERATED_TAG, False)
        ]
        angle = math.radians(90.0 if self.direction == "CCW" else -90.0)
        if any(not _allowed(o,"rotate") for o in objects):
            self.report({"WARNING"},"材料限制该操作，请检查纹理方向或镜像设置")
            return {"CANCELLED"}
        rotate_objects_world(objects, angle)
        _frame_layout(context, bpy.data.collections.get(context.scene.flatfab_settings.output_collection))
        context.scene.flatfab_last_result = f"已旋转 {len(objects)} 个零件。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_assign_lock_group(Operator):
    bl_idname = "flatfab.assign_lock_group"
    bl_label = "连接为锁组"
    bl_description = "把选中的展平零件标记为同一个锁组；保留方向时整体移动"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and any(
            obj.get(GENERATED_TAG, False) for obj in context.selected_objects
        )

    def execute(self, context):
        settings = context.scene.flatfab_settings
        group = normalize_lock_name(settings.lock_group_name)
        if not group:
            self.report({"ERROR"}, "请输入锁组名称，例如 lock1")
            return {"CANCELLED"}
        objects = [obj for obj in context.selected_objects if obj.get(GENERATED_TAG, False)]
        for obj in objects:
            obj[LOCK_TAG] = group
        context.scene.flatfab_last_result = f"已将 {len(objects)} 个零件连接为锁组 {group}。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_clear_lock_group(Operator):
    bl_idname = "flatfab.clear_lock_group"
    bl_label = "解除锁组"
    bl_description = "清除选中展平零件的手动锁组标记；名称中的 _lockN 仍可继续被自动识别"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and any(
            obj.get(GENERATED_TAG, False) for obj in context.selected_objects
        )

    def execute(self, context):
        objects = [obj for obj in context.selected_objects if obj.get(GENERATED_TAG, False)]
        cleared = 0
        for obj in objects:
            if LOCK_TAG in obj:
                del obj[LOCK_TAG]
                cleared += 1
        context.scene.flatfab_last_result = f"已解除 {cleared} 个零件的手动锁组标记。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_update_sheet(Operator):
    bl_idname = "flatfab.update_sheet"
    bl_label = "更新板材边框"
    bl_description = "在 XY 平面生成/更新板材尺寸预览框（不会作为零件导出）"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = get_or_create_collection(scene,settings.output_collection.strip() or "FLAT_LAYOUT")
        if generated_objects(collection):
            _frame_layout(context, collection)
        elif settings.use_sheet_size:
            create_sheet_preview(scene, settings)
        else:
            self.report({"WARNING"}, "请先展平板件")
            return {"CANCELLED"}
        self.report({"INFO"}, "已更新排版预览框")
        return {"FINISHED"}


class FLATFAB_OT_select_layout(Operator):
    bl_idname = "flatfab.select_layout"
    bl_label = "选择展平结果"
    bl_description = "选择输出 Collection 中由 FlatFab 生成的零件对象"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        settings = context.scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"ERROR"}, "找不到输出 Collection")
            return {"CANCELLED"}

        objects = generated_objects(collection)
        bpy.ops.object.select_all(action="DESELECT")
        for obj in objects:
            obj.hide_set(False)
            obj.select_set(True)
        if objects:
            context.view_layer.objects.active = objects[0]
        self.report({"INFO"}, f"已选择 {len(objects)} 个展平对象")
        return {"FINISHED"}


def _volume_mm3(mesh, scene, require_solid=False):
    import bmesh
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        if require_solid and (not bm.faces or any(not e.is_manifold for e in bm.edges)):
            raise RuntimeError("板件未封闭，请先实体化或修复网格")
        return abs(bm.calc_volume()) * bu_to_mm(scene, 1.0)**3 if bm.faces else 0.0
    finally:
        bm.free()


def _interferences(context, plates, moving=None, shift=None):
    # Evaluate copies in world space. Only the copies receive intersection
    # modifiers. Exact Boolean distinguishes shared faces from actual overlap.
    scene = context.scene
    pairs = []
    copies = []
    finishing = [m for obj in plates for m in obj.modifiers
                 if m.name == BEVEL_NAME and m.type == "BEVEL" and m.show_viewport]
    try:
        for mod in finishing:
            mod.show_viewport = False
        graph = context.evaluated_depsgraph_get()
        for obj in plates:
            evaluated = obj.evaluated_get(graph)
            mesh = bpy.data.meshes.new_from_object(evaluated, depsgraph=graph)
            temp = bpy.data.objects.new("FlatFab_Check", mesh)
            copies.append(temp)
            mesh.transform(Matrix.Translation(shift) @ evaluated.matrix_world if obj==moving else evaluated.matrix_world)
            mesh.update()
            try:
                _volume_mm3(mesh, scene, require_solid=True)
            except RuntimeError as exc:
                raise RuntimeError(f"{obj.name}  {exc}") from exc
        for temp in copies:
            scene.collection.objects.link(temp)
        context.view_layer.update()
        bounds = []
        for obj in copies:
            bounds.append([(min(axis),max(axis)) for axis in zip(*(v.co for v in obj.data.vertices))])
        for i, obj in enumerate(copies[:-1]):
            for j in range(i+1, len(copies)):
                if any(min(a1,b1) <= max(a0,b0) for (a0,a1),(b0,b1) in zip(bounds[i],bounds[j])):
                    continue
                mod = obj.modifiers.new("Check", "BOOLEAN")
                mod.operation = "INTERSECT"
                mod.solver = "EXACT"
                mod.object = copies[j]
                context.view_layer.update()
                volume = _volume_mm3(obj.evaluated_get(context.evaluated_depsgraph_get()).data, scene)
                obj.modifiers.remove(mod)
                if volume > 0.001:
                    pairs.append((plates[i].name, plates[j].name, volume))
    finally:
        for temp in copies:
            _remove_flat(temp)
        for mod in finishing:
            mod.show_viewport = True
        context.view_layer.update()
    return sorted(pairs, key=lambda hit: -hit[2])


def _stale_record(scene,r):
    try:
        _require_current_joint(scene,r)
        return False
    except RuntimeError:
        return True



def _assembly_findings(context,plates,hits):
    scene=context.scene
    p=scene.flatfab_settings
    issues=[(a,b,f"实体重叠 {v:.3f} mm³") for a,b,v in hits]
    seen=set()
    for r in scene.flatfab_joints:
        a,b=_ends(r)
        if a not in plates or b not in plates:
            continue
        key=(frozenset((a,b)),r.joint_type)
        if key in seen:
            issues.append((a.name,b.name,"重复连接记录"))
        seen.add(key)
    for obj in plates:
        tools=[mod.object for mod in obj.modifiers if mod.type=="BOOLEAN" and mod.operation=="DIFFERENCE"
               and mod.show_viewport and mod.object and mod.object.get(JOINT_HELPER_TAG) and not mod.object.get(OUTLINE_ID)]
        if len(tools)>1 and _interferences(context,tools):
            issues.append((obj.name,obj.name,"切槽辅助体相交，请核对槽位"))
        if p.min_web or p.min_hole:
            frame=joint_plate_frame(obj,scene,p)
            for tool in tools:
                if tool.get(JOINT_ID_TAG)==obj.get("ff_hole_id"):
                    continue
                coords=[_project_point_to_frame_2d(frame,tool.matrix_world @ v.co) for v in tool.data.vertices]
                gaps=[bu_to_mm(scene,_frame_boundary_clearance_2d(frame,x)) for x in coords if _frame_contains_2d(frame,x)]
                if any(.001<g<p.min_web-.001 for g in gaps):
                    issues.append((obj.name,obj.name,"槽距板边过近"))
                    break
        if p.min_web:
            frame=joint_plate_frame(obj,scene,p)
            for mod in obj.modifiers:
                if not (mod.type=="BOOLEAN" and mod.object and mod.operation=="UNION" and mod.object.get(JOINT_HELPER_TAG)):
                    continue
                points=[_project_point_to_frame_2d(frame,mod.object.matrix_world @ v.co) for v in mod.object.data.vertices]
                # Project the tab onto the nearest perimeter edge at its root.
                center=tuple(sum(axis)/len(points) for axis in zip(*points))
                outer=frame["outer_2d"]
                a,b=min(zip(outer,outer[1:]+outer[:1]),key=lambda pair:_distance_point_segment2(center,*pair))
                axis=(Vector(b)-Vector(a)).normalized()
                projections=[axis.dot(Vector(pt)) for pt in points]
                if bu_to_mm(scene,max(projections)-min(projections))<p.min_web:
                    issues.append((obj.name,obj.name,"插齿投影宽度不足"))
                    break
    if p.travel_check:
        moving=context.view_layer.objects.active
        if moving not in plates:
            raise RuntimeError("抽出检查请将活动物体设为原板")
        axis=Vector((0,0,0))
        axis["XYZ".index(p.travel_axis[1])]=1 if p.travel_axis[0]=="+" else -1
        blocked=set()
        for step in range(1,p.travel_steps+1):
            length=p.travel_check*step/p.travel_steps
            for a,b,v in _interferences(context,plates,moving,axis*mm_to_bu(scene,length)):
                if moving.name in (a,b) and (a,b) not in blocked:
                    issues.append((a,b,f"抽出 {length:.2f} mm 处干涉"))
                    blocked.add((a,b))
    return issues


class FLATFAB_OT_find_issue(Operator):
    bl_idname="flatfab.find_issue"
    bl_label="定位问题"
    delta:IntProperty(default=0)

    def execute(self,context):
        p=context.scene.flatfab_settings
        issues=json.loads(p.findings or "[]")
        if not issues:
            return {"CANCELLED"}
        p.finding_index=(p.finding_index+self.delta)%len(issues)
        a,b,msg=issues[p.finding_index]
        objs=[context.view_layer.objects.get(n) for n in {a,b}]
        if any(not o or not o.visible_get() for o in objs):
            self.report({"WARNING"},"对象不可见或已改名，请重新检查")
            return {"CANCELLED"}
        bpy.ops.object.select_all(action="DESELECT")
        for obj in objs:
            obj.select_set(True)
        context.view_layer.objects.active=objs[0]
        self.report({"INFO"},f"{a} / {b}  {msg}")
        return {"FINISHED"}



class FLATFAB_OT_assembly(Operator):
    bl_idname = "flatfab.assembly"
    bl_label = "装配检查"
    bl_description = "检查实体重叠、槽体重叠与留边，可按世界轴采样检查活动板的抽出路径"

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT"

    def execute(self, context):
        scene = context.scene
        plates = _selected_plates(context)
        for flat in context.selected_objects:
            if flat.get(GENERATED_TAG) and not flat.get(SHEET_TAG):
                source = _source(flat)
                if source and source not in plates:
                    plates.append(source)
        scene.flatfab_settings.findings=""
        if len(plates) < 2:
            self.report({"WARNING"}, "请至少选择两块原板")
            return {"CANCELLED"}
        try:
            context.view_layer.update()
            scene.flatfab_settings.findings=json.dumps([(a.name,b.name,"连接已失效") for a,b in
                (_ends(r) for r in scene.flatfab_joints if _stale_record(scene,r))
                if a and b and (a in plates or b in plates)])
            _check_connections(scene, plates)
            p=scene.flatfab_settings
            hits = _interferences(context, plates)
            issues=_assembly_findings(context,plates,hits)
            p.findings=json.dumps(issues)
            p.finding_index=0
        except Exception as exc:
            scene.flatfab_last_result = f"装配检查未完成。{exc}"
            self.report({"WARNING"}, scene.flatfab_last_result[:240])
            return {"CANCELLED"}
        message = f"检查 {len(plates)} 件，实体重叠 {len(hits)} 对"
        if hits:
            message += "。" + " / ".join(f"{a} ↔ {b}  {v:.3f} mm³" for a,b,v in hits[:12])
            h_pairs = [set(_names(r)) for r in scene.flatfab_joints if r.joint_type == "H_CLASP"]
            if any({a,b} in h_pairs for a,b,_ in hits):
                message += "。H 扣干涉，请检查两板的实体化偏移方向"
            if len(hits) > 12:
                message += "（仅列出体积最大的 12 对）"
        if issues:
            message+=f" · {len(issues)} 处提示，可逐项定位"
        scene.flatfab_last_result = message
        self.report({"WARNING"} if issues else {"INFO"}, message[:240])
        return {"FINISHED"}


def _sync_joints(context):
    # Stage the full batch first. A detached pair must not erase working
    # geometry or commit only the first half of the joint list.
    pending = []
    try:
        for record in context.scene.flatfab_joints:
            try:
                _require_current_joint(context.scene, record)
            except RuntimeError:
                try:
                    staged, _ = _stage_joint(context, record)
                except Exception as exc:
                    raise RuntimeError(f"{record.name}  {exc}") from exc
                pending.append((record, staged))
    except Exception:
        for _, staged in pending:
            clear_joint_geometry(staged.joint_id)
        raise
    for record, staged in pending:
        _commit_joint(record, staged)
    return len(pending)


class FLATFAB_OT_sync_project(Operator):
    bl_idname = "flatfab.sync_project"
    bl_label = "同步工程"
    bl_description = "使用各连接已保存的参数，重算失效连接和轮廓圆角，原位更新已有排版并检查刀线"
    bl_options = {"UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT"

    def execute(self, context):
        scene = context.scene
        p = scene.flatfab_settings
        selected = list(context.selected_objects)
        active = context.view_layer.objects.active
        collection = bpy.data.collections.get(p.output_collection)
        flats = generated_objects(collection) if collection else []
        joints = rounded = skipped = refreshed = holes = 0
        step = "检查源板件"
        try:
            context.view_layer.update()
            _separate_copies(context,scene.objects)
            sources = [_source(o) for o in flats]
            if any(not obj or obj.name not in scene.objects for obj in sources):
                raise RuntimeError("排版含缺失的源板件，请检查连接和排版")
            if len(set(sources)) != len(sources):
                raise RuntimeError("同一源板件有多个展平件，请先消除重复")
            if flats and p.sync_uv:
                step="预检 UV"
                _uv_backup(set(sources),validate_only=True)
            step = "重算连接"
            joints = _sync_joints(context)
            context.view_layer.update()
            step = "刷新开孔"
            for obj in [o for o in scene.objects if o.get("ff_hole_id")]:
                if not _holes_ready(scene,obj):
                    _replace_holes(scene,obj,_hole_records(obj))
                    holes+=1
            context.view_layer.update()
            step = "刷新圆角"
            plates = [obj for obj in scene.objects if obj.type == "MESH" and obj.get(OUTLINE_RADIUS)]
            for obj in plates:
                if not _outline_ready(obj, scene):
                    _, bypassed = _set_outline(scene, obj, obj[OUTLINE_RADIUS])
                    skipped += bypassed
                    rounded += 1
            if flats:
                step = "原位更新刀线"
                result = bpy.ops.flatfab.flatten_selected(sync_all=True, checked_sync=True)
                if "FINISHED" not in result:
                    raise RuntimeError("原排版已保留")
                refreshed = len(flats)
                if p.sync_uv:
                    step = "更新 UV"
                    if "FINISHED" not in bpy.ops.flatfab.update_uv():
                        raise RuntimeError("请检查源板件与 UV")
            msg = f"重算 {joints} 组连接、{holes} 件开孔，刷新 {rounded} 件圆角，避让 {skipped} 处"
            if flats:
                msg += f"，原位更新 {refreshed} 件刀线"
                if p.sync_uv:
                    msg += "。" + scene.flatfab_last_result
            else:
                msg += "。当前无排版，请选择原板展平"
            scene.flatfab_last_result = msg
            self.report({"INFO"}, msg[:240])
            return {"FINISHED"}
        except Exception as exc:
            msg = f"{step}失败。{exc}"
            if joints or holes or rounded or refreshed:
                msg += f"。已完成连接 {joints} 组、开孔 {holes} 件、圆角 {rounded} 件、刀线 {refreshed} 件，可撤销"
            scene.flatfab_last_result = msg
            # Return FINISHED for Blender undo, but signal incomplete sync
            # to scripts through an error report when any stage committed.
            partial=bool(joints or holes or rounded or refreshed)
            self.report({"ERROR"} if partial else {"WARNING"}, msg[:240])
            # Keep the undo step if an earlier stage already committed.
            return {"FINISHED"} if partial else {"CANCELLED"}
        finally:
            for obj in list(context.selected_objects):
                if obj not in selected:
                    obj.select_set(False)
            for obj in selected:
                if obj.name in context.view_layer.objects:
                    obj.select_set(True)
            context.view_layer.objects.active = active


class FLATFAB_OT_preflight(Operator):
    bl_idname = "flatfab.preflight"
    bl_label = "检查刀线"
    bl_description = "检查全部展平板件的源关联、连接、过期轮廓、闭合、重复线和页面范围"

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        flats = generated_objects(collection) if collection else []
        try:
            if not flats:
                raise RuntimeError("请先展平板件")
            context.view_layer.update()
            _check_output(scene, flats)
            data=_manufacturing_data(scene,flats)
            if settings.export_format=="PDF" and any(part["aux"] for part in data):
                raise RuntimeError("独立标记线需用 SVG 或 DXF 输出")
            page = compute_export_page(settings,data)
            if page["overflow"]:
                raise RuntimeError("刀线超出导出页面，请检查页面与排版")
        except Exception as exc:
            scene.flatfab_last_result = str(exc)
            self.report({"WARNING"}, str(exc)[:240])
            return {"CANCELLED"}
        scene.flatfab_last_result = f"{len(flats)} 件通过关联、闭合、重复线与页面检查"
        self.report({"INFO"}, scene.flatfab_last_result)
        return {"FINISHED"}


def _uv_backup(sources,validate_only=False):
    from array import array
    targets=set(sources)
    targets.update(obj for obj in bpy.data.objects if obj.get(JOINT_HELPER_TAG)
                   and obj.parent in sources and obj.get(JOINT_OPERATION_TAG)=="UNION")
    saved=[]
    for obj in targets:
        mesh=obj.data
        layer=mesh.uv_layers.get(UV_MAP_NAME)
        if obj.library or mesh.library or mesh.is_editmode or not mesh.loops:
            raise RuntimeError(f"{obj.name} 无法在当前状态写入 UV")
        if layer is None and (len(mesh.uv_layers)>=8 or mesh.attributes.get(UV_MAP_NAME)):
            raise RuntimeError(f"{obj.name} 的 UV 层已满或名称冲突，请腾出一个 UV 层")
        if validate_only:
            continue
        values=None
        if layer:
            values=array("f",[0])*(2*len(mesh.loops))
            layer.uv.foreach_get("vector",values)
        render=next((uv.name for uv in mesh.uv_layers if uv.active_render),None)
        saved.append((obj,mesh,values,mesh.uv_layers.active_index,render))
    return saved


def _restore_uv(saved):
    for obj,mesh,values,index,render in saved:
        if obj.data!=mesh:
            tmp=obj.data
            obj.data=mesh
            if not tmp.users:
                bpy.data.meshes.remove(tmp)
        layer=mesh.uv_layers.get(UV_MAP_NAME)
        if values is None:
            if layer:
                mesh.uv_layers.remove(layer)
        else:
            layer.uv.foreach_set("vector",values)
        if mesh.uv_layers:
            mesh.uv_layers.active_index=index
            if render:
                mesh.uv_layers[render].active_render=True
        mesh.update()



class FLATFAB_OT_update_uv(Operator):
    bl_idname = "flatfab.update_uv"
    bl_label = "更新 UV"
    bl_description = "把当前整张 SVG 导出画布的排版坐标写入所有原始板件的 FlatFab_Layout UV"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"ERROR"}, "找不到输出 Collection")
            return {"CANCELLED"}

        flat_objects = generated_objects(collection)
        if not flat_objects:
            self.report({"ERROR"}, "输出 Collection 中没有本插件生成的对象")
            return {"CANCELLED"}

        try:
            context.view_layer.update()
            # UV always represents the complete current manufacturing layout.
            # Border/labels never enter this geometry calculation.
            _check_output(scene, flat_objects)
            # Match the export canvas even in bounding-box mode. UV rows
            # continue to map the original, uncompensated surface.
            object_data = _manufacturing_data(scene, flat_objects)
            page = compute_export_page(settings, object_data)
            saved=_uv_backup({_source(o) for o in flat_objects})
        except Exception as exc:
            self.report({"ERROR"}, f"无法计算 UV 画布：{exc}")
            return {"CANCELLED"}

        depsgraph = context.evaluated_depsgraph_get()
        updated = []
        failed = []
        rebuilt_projection = 0
        outside = 0
        helper_uvs = 0
        seen_sources = set()

        for flat_obj in flat_objects:
            source_name = _source_name(flat_obj)
            source_obj = bpy.data.objects.get(source_name) if source_name else None
            if source_obj is None:
                failed.append((flat_obj.name, f"找不到源物体：{source_name or '(空)'}"))
                continue
            if source_obj.type != "MESH":
                failed.append((source_name, "源物体不是 Mesh"))
                continue
            if source_obj.name in seen_sources:
                failed.append((source_name, "同一源物体对应多个展平零件，无法写入唯一 UV 位置"))
                continue
            seen_sources.add(source_obj.name)

            try:
                rows, rebuilt = get_projection_rows_for_uv(
                    flat_obj, source_obj, depsgraph, scene, settings
                )
                if rebuilt:
                    rebuilt_projection += 1
                bounds = write_layout_uv(source_obj, flat_obj, rows, scene, page)
                helper_uvs += update_union_helper_uvs(source_obj, flat_obj, rows, scene, page)
                if bounds[0] < -1.0e-6 or bounds[1] < -1.0e-6 or bounds[2] > 1.0 + 1.0e-6 or bounds[3] > 1.0 + 1.0e-6:
                    outside += 1
                updated.append(source_obj)
            except Exception as exc:
                failed.append((source_name, str(exc)))

        if failed or not updated:
            _restore_uv(saved)
            detail = "; ".join(f"{name}: {msg}" for name, msg in failed[:3])
            scene.flatfab_last_result = f"UV 更新失败。{detail}"
            self.report({"ERROR"}, scene.flatfab_last_result[:250])
            return {"CANCELLED"}

        msg = (
            f"已更新 {len(updated)} 个原始板件的 {UV_MAP_NAME} UV；"
            f"画布 {page['width']:.1f} × {page['height']:.1f} mm"
        )
        if rebuilt_projection:
            msg += f"；兼容重建 {rebuilt_projection} 个旧版投影"
        if helper_uvs:
            msg += f"；同步 {helper_uvs} 个插齿辅助体 UV"
        if outside:
            msg += f"；{outside} 个板件 UV 超出 0–1（对应当前页面越界）"
        msg += "。"
        scene.flatfab_last_result = msg
        if outside or page["overflow"]:
            self.report({"WARNING"}, msg[:250])
        else:
            self.report({"INFO"}, msg[:250])
        return {"FINISHED"}


class FLATFAB_OT_clear_layout(Operator):
    bl_idname = "flatfab.clear_layout"
    bl_label = "清空展平结果"
    bl_description = "删除输出 Collection 中由 FlatFab 生成的对象与板材预览"
    bl_options = {"REGISTER", "UNDO"}

    def invoke(self,context,event):
        return context.window_manager.invoke_confirm(self,event)

    def execute(self, context):
        settings = context.scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"INFO"}, "没有需要清理的输出 Collection")
            return {"FINISHED"}

        count = clear_generated(collection)
        remove_sheet_preview(collection)
        context.scene.flatfab_last_result = f"已清理 {count} 个展平对象。"
        self.report({"INFO"}, context.scene.flatfab_last_result)
        return {"FINISHED"}


class FLATFAB_OT_export_layout(Operator, ExportHelper):
    bl_idname = "flatfab.export_layout"
    bl_label = "导出制造文件"
    bl_description = "按当前设置导出 1:1 SVG / DXF / PDF"

    filename_ext = ".svg"
    filter_glob: StringProperty(default="*.svg;*.dxf;*.pdf", options={"HIDDEN"})

    def invoke(self, context, event):
        fmt = context.scene.flatfab_settings.export_format
        self.filename_ext = "." + fmt.lower()
        base = "flatfab_layout"
        if bpy.data.filepath:
            base = clean_name(os.path.splitext(bpy.path.basename(bpy.data.filepath))[0]) + "_flatfab"
        self.filepath = ensure_extension(os.path.join(bpy.path.abspath("//"), base), fmt)
        return ExportHelper.invoke(self, context, event)

    def check(self, context):
        fmt = context.scene.flatfab_settings.export_format
        desired = ensure_extension(self.filepath, fmt)
        if desired != self.filepath:
            self.filepath = desired
            return True
        return False

    def execute(self, context):
        scene = context.scene
        settings = scene.flatfab_settings
        collection = bpy.data.collections.get(settings.output_collection)
        if collection is None:
            self.report({"ERROR"}, "找不到输出 Collection")
            return {"CANCELLED"}

        objects = _export_targets(context)
        if not objects:
            self.report({"ERROR"}, "没有符合导出范围的 FlatFab 展平对象")
            return {"CANCELLED"}

        try:
            _check_output(scene, objects)
            data = _manufacturing_data(scene, objects)
            page = compute_export_page(settings, data)
            if page["overflow"]:
                raise RuntimeError("刀线越出页面，请检查边距和页面尺寸")
            if settings.export_format=="PDF" and any(part["aux"] for part in data):
                raise RuntimeError("当前包含独立标记线，请使用 SVG 或 DXF 保留加工图层")
            filepath = ensure_extension(self.filepath, settings.export_format)

            if settings.export_format == "SVG":
                export_svg(filepath, settings, data, page)
            elif settings.export_format == "DXF":
                export_dxf(filepath, settings, data, page)
            elif settings.export_format == "PDF":
                export_pdf(filepath, settings, data, page)
            else:
                raise RuntimeError("未知导出格式")

            self.filepath = filepath
            msg = (
                f"已导出 {len(data)} 个零件 → {os.path.basename(filepath)}；"
                f"页面 {page['width']:.1f} × {page['height']:.1f} mm"
            )
            if page["overflow"]:
                msg += "。警告：内容超出页面/板材可用范围"
                self.report({"WARNING"}, msg)
            else:
                self.report({"INFO"}, msg)
            scene.flatfab_last_result = msg
            return {"FINISHED"}
        except Exception as exc:
            self.report({"ERROR"}, f"导出失败：{exc}")
            return {"CANCELLED"}


# -----------------------------------------------------------------------------
# UI
# -----------------------------------------------------------------------------


_action_icons = None


# Green strokes on a transparent background. Coordinates run from the top left.
_ACTION_GLYPHS = {
    "new": ((8,3,8,13), (3,8,13,8)),
    "sync": ((3,6,12,6,10,3), (13,10,4,10,6,13)),
    "solid": ((3,7,8,4,13,7,8,10,3,7), (3,10,8,13,13,10)),
    "bevel": ((4,12,4,8,8,4,12,4), (8,12,12,8)),
    "round": ((4,12,4,8,5,6,6,5,8,4,12,4),),
    "hole": ((6,4,10,4,12,6,12,10,10,12,6,12,4,10,4,6,6,4),),
    "gauge": ((4,5,4,11,12,11,12,5), (8,5,8,8)),
    "join": ((5,4,3,4,3,12,5,12), (11,4,13,4,13,12,11,12), (6,8,10,8)),
    "batch": ((5,4,11,4), (3,8,13,8), (5,12,11,12)),
    "refresh": ((12,7,10,4,6,4,4,6,4,10,6,12,10,12,12,10), (12,4,12,7,9,7)),
    "flat": ((8,3,8,10), (5,7,8,10,11,7), (4,13,12,13)),
    "pack": ((4,4,12,4,12,12,4,12,4,4), (8,4,8,12), (8,8,12,8)),
    "export": ((8,10,8,3), (5,6,8,3,11,6), (4,10,4,12,12,12,12,10)),
}


def _init_action_icon():
    from bpy.utils import previews
    global _action_icons
    _action_icons = previews.new()
    size = 48
    for key, paths in _ACTION_GLYPHS.items():
        pixels = []
        segments = []
        for path in paths:
            points = list(zip(path[::2], path[1::2]))
            for (x,y),(a,b) in zip(points, points[1:]):
                dx,dy = a-x,b-y
                segments.append((x,y,dx,dy,dx*dx+dy*dy))
        for j in range(size):
            for i in range(size):
                u = 8 + (i + .5 - size/2) / 3.6
                v = 8 - (j + .5 - size/2) / 3.6
                stroke = False
                for x,y,dx,dy,length in segments:
                    t = max(0,min(1,((u-x)*dx+(v-y)*dy)/length))
                    if (u-x-t*dx)**2+(v-y-t*dy)**2 < .60:
                        stroke = True
                        break
                pixels.extend((.29,1,.55,1) if stroke else (0,0,0,0))
        icon = _action_icons.new(key)
        icon.image_size = (size,size)
        icon.image_pixels_float = pixels


def _primary(layout, operator, text, glyph):
    if _action_icons:
        return layout.operator(operator, text=text, icon_value=_action_icons[glyph].icon_id)
    return layout.operator(operator, text=text, icon="PLAY")


def _section(layout, key, title, icon, opened=False, note=""):
    header, body=layout.panel("flatfab_v3_"+key,default_closed=not opened)
    header.label(text=title,icon=icon)
    if note:
        hint=header.row()
        hint.alignment="RIGHT"
        hint.active=False
        hint.label(text=note)
    return body.column(align=True) if body is not None else None


def _duo(layout, settings, first, second, a=None, b=None):
    row=layout.row(align=True)
    for key,label in ((first,a),(second,b)):
        if label is None:
            row.prop(settings,key)
        else:
            row.prop(settings,key,text=label)
    return row


def _matching_records(scene, selected):
    p=scene.flatfab_settings
    query=p.record_search.strip().casefold()
    types=p.bl_rna.properties["joint_type"].enum_items
    for record in scene.flatfab_joints:
        names=_names(record)
        if p.record_selected and not selected.intersection(names):
            continue
        code=f"J{record.pair_number:03d}" if record.pair_number else ""
        mode=types[record.joint_type].name
        text=" ".join((code,mode,*names))
        if not query or query in text.casefold():
            yield record,code,mode,names


class FLATFAB_OT_focus_joint(Operator):
    bl_idname="flatfab.focus_joint"
    bl_label="选中两块原板并载入参数"
    bl_options={"UNDO"}
    joint_id: StringProperty()

    def execute(self,context):
        record=_find_joint_record(context.scene,self.joint_id)
        if not record or context.mode!="OBJECT":
            return {"CANCELLED"}
        a,b=_ends(record)
        if any(not obj or obj.name not in context.view_layer.objects or obj.hide_select
               or not obj.visible_get() for obj in (a,b)):
            self.report({"WARNING"},"原板缺失、隐藏或不可选，请先检查视图层")
            return {"CANCELLED"}
        bpy.ops.object.select_all(action="DESELECT")
        a.select_set(True)
        b.select_set(True)
        context.view_layer.objects.active=a
        _load_record(context,record)
        return {"FINISHED"}


ADDON_ID = __package__ or __name__


def _redraw_workflow(self, context):
    for window in context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()


class FLATFAB_Preferences(bpy.types.AddonPreferences):
    bl_idname = ADDON_ID

    interface_mode: EnumProperty(
        name="界面布局",
        items=(
            ("SINGLE", "单页工作流", "在同一个侧栏中连续显示全部功能，可逐组折叠", 1),
            ("TABS", "多页工作流", "通过板件、装配、排版、输出四个标签切换", 0),
        ),
        default="TABS", update=_redraw_workflow,
    )

    def draw(self, context):
        self.layout.label(text="制造侧栏 · 界面布局")
        self.layout.row(align=True).prop(self, "interface_mode", expand=True)



class FLATFAB_PT_main(Panel):
    bl_label = "FlatFab  ·  板件制造"
    bl_idname = "FLATFAB_PT_main"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "制造"

    def draw_header(self, context):
        addon = context.preferences.addons.get(ADDON_ID)
        if addon and addon.preferences:
            self.layout.prop(addon.preferences, "interface_mode", text="", icon="PREFERENCES", icon_only=True)

    def draw(self, context):
        layout=self.layout
        layout.use_property_decorate=False
        scene=context.scene
        settings=scene.flatfab_settings
        selected={obj.name for obj in _selected_plates(context)}
        collection=bpy.data.collections.get(settings.output_collection)
        flats=generated_objects(collection) if collection else []
        addon = context.preferences.addons.get(ADDON_ID)
        single = getattr(addon.preferences, "interface_mode", "TABS") == "SINGLE" if addon else False
        if not single:
            tabs=layout.row(align=True)
            tabs.scale_y=1.18
            tabs.prop(settings,"workflow",expand=True)
        row=layout.row(align=True)
        count=sum(bool(o.get(GENERATED_TAG)) and not o.get(SHEET_TAG) for o in context.selected_objects)
        selection=f"选中 {count} 件" if count and not selected else f"原板 {len(selected)}"
        row.label(text=f"{selection}  ·  连接 {len(scene.flatfab_joints)}  ·  展平 {len(flats)}",icon="MESH_CUBE")
        row=layout.row(align=True)
        row.prop(settings,"show_plate_names",toggle=True,icon="FONT_DATA")
        row.prop(settings,"show_hole_numbers",toggle=True,icon="MESH_CIRCLE")
        if context.mode!="OBJECT":
            layout.label(text="编辑板件请切回物体模式",icon="INFO")
        if single or settings.workflow=="PARTS":
            self.draw_parts(context,settings)
        if single or settings.workflow=="JOINTS":
            self.draw_joints(context,settings,selected)
        if single or settings.workflow=="LAYOUT":
            self.draw_layout(context,settings,flats)
        if single or settings.workflow=="OUTPUT":
            self.draw_output(context,settings,flats)
        if single or settings.workflow=="JOINTS":
            self.draw_records(context,settings,selected)
        if single or settings.workflow=="PARTS":
            self.draw_material_tools(settings)
        if scene.flatfab_last_result:
            info=_section(layout,"results","最近操作","INFO")
            if info is not None:
                import textwrap
                width=max(12,int(context.region.width/(15*context.preferences.system.ui_scale))-3)
                for line in textwrap.wrap(scene.flatfab_last_result,width):
                    info.label(text=line)

        if single or settings.workflow=="PARTS":
            _primary(layout, "flatfab.initialize", "初始化场景 · 10 cm 方板", "new")

    def draw_parts(self,context,settings):
        layout=self.layout
        box=_section(layout,"base","单位与实体化","MOD_SOLIDIFY",True,note="参数 mm")
        if box is not None:
            row=box.row(align=True)
            row.operator("flatfab.set_scene_unit",text="毫米").unit="MM"
            row.operator("flatfab.set_scene_unit",text="厘米").unit="CM"
            row=box.row(align=True)
            row.prop(settings,"solidify_thickness_mm",text="板厚")
            row.prop(settings,"solidify_offset",text="偏移")
            _primary(box, "flatfab.apply_solidify", "应用实体化", "solid")
        box=_section(layout,"corners","倒角与轮廓圆角","MOD_BEVEL",True)
        if box is not None:
            row=box.row(align=True)
            row.prop(settings,"bevel_mm",text="厚度倒角")
            if settings.bevel_mm == 0:
                row.operator("flatfab.bevel", text="移除倒角")
            else:
                _primary(row, "flatfab.bevel", "更新倒角", "bevel")
            box.separator(factor=.5)
            _duo(box,settings,"outline_radius_mm","outline_scope","平面半径","")
            _duo(box,settings,"outline_contacts","outline_margin","避让接触边","保护")
            row=box.row(align=True)
            _primary(row, "flatfab.outline", "更新轮廓圆角", "round").remove=False
            row.operator("flatfab.outline",text="",icon="X").remove=True

        box=_section(layout,"holes","孔组与螺母槽","MESH_CIRCLE")
        if box is not None:
            plates = _selected_plates(context)
            records = _hole_records(plates[0]) if len(plates)==1 else {}
            old = records.get(str(settings.hole_group))
            if records:
                grid=box.grid_flow(row_major=True,columns=3 if len(records)<=9 else 5,even_columns=True,align=True)
                for key in sorted(records,key=int):
                    pick=grid.operator("flatfab.holes",text="#"+key,depress=int(key)==settings.hole_group)
                    pick.action="LOAD"
                    pick.group_id=int(key)
            row=box.row(align=True)
            row.prop(settings,"hole_group")
            row.operator("flatfab.holes",text="",icon="ADD").action="NEW"
            row.operator("flatfab.holes",text="载入").action="LOAD"
            row.operator("flatfab.holes",text="",icon="TRASH").action="DELETE"
            if old and old.get("legacy_center","hole_origin" not in old) and settings.hole_origin=="CENTER" and settings.hole_kind!="NUT":
                box.label(text="沿用旧版中心坐标",icon="INFO")
            box.prop(settings,"hole_kind",text="")
            if settings.hole_kind=="NUT":
                _duo(box,settings,"nut_edge","nut_spec")
                start,end = ("左端","右端") if settings.nut_edge in "BT" else ("下端","上端")
                row=box.row(align=True)
                for value,label in (("START",start),("CENTER","中点"),("END",end),("CURSOR","游标")):
                    row.prop_enum(settings,"nut_origin",value,text=label)
                if settings.nut_origin=="CURSOR" and old and "cursor_local" in old:
                    box.operator("flatfab.holes",text="重新取点并更新").action="PICK"
                distance={"START":"距"+start[0],"END":"距"+end[0]}.get(settings.nut_origin,"沿边")
                _duo(box,settings,"nut_depth","hole_x","槽深",distance)
                _duo(box,settings,"hole_nx","hole_dx")
                if settings.nut_spec=="手动":
                    for field in ("nut_width","nut_height","nut_bore"):
                        box.prop(settings,field)
            else:
                if settings.hole_kind=="CUSTOM":
                    box.prop(settings,"hole_points",text="")
                else:
                    row = box.row(align=True)
                    circle = settings.hole_kind in {"CIRCLE","SINK"}
                    row.prop(settings,"hole_w",text="直径" if circle else "宽")
                    if not circle:
                        row.prop(settings,"hole_h")
                    if settings.hole_kind=="SINK":
                        box.prop(settings,"hole_mark")
                    if settings.hole_kind=="ROUND":
                        box.prop(settings,"hole_r")
                grid=box.column(align=True)
                for line in _HOLE_GRID:
                    row=grid.row(align=True)
                    for value,label in line:
                        row.prop_enum(settings,"hole_origin",value,text=label)
                origin=settings.hole_origin
                row=grid.row(align=True)
                row.prop_enum(settings,"hole_origin","CURSOR",text="3D 游标",icon="PIVOT_CURSOR")
                if origin=="CURSOR" and old and "cursor_local" in old:
                    row.operator("flatfab.holes",text="重新取点并更新").action="PICK"
                row=box.row(align=True)
                row.prop(settings,"hole_x",text={"L":"距左","R":"距右"}.get(origin[1],"横移") if len(origin)==2 else "横移")
                row.prop(settings,"hole_y",text={"B":"距下","T":"距上"}.get(origin[0],"纵移") if len(origin)==2 else "纵移")
                for x,y in [("hole_nx","hole_ny"),("hole_dx","hole_dy")]:
                    row=box.row(align=True)
                    row.prop(settings,x)
                    row.prop(settings,y)
                box.prop(settings,"hole_angle")
            action=box.row()
            action.enabled=len(plates)==1
            label="更新孔组" if old else "新增孔组"
            _primary(action, "flatfab.holes", label if action.enabled else "请选择一块原板", "refresh" if old else "hole").action="APPLY"


    def draw_material_tools(self,settings):
        layout=self.layout
        box=_section(layout,"stock","材料库","PRESET",note=f"{len(settings.stock_presets)} 组")
        if box is not None:
            if settings.stock_presets:
                box.prop_search(settings,"stock_pick",settings,"stock_presets",text="选用")
            row=box.row(align=True)
            row.prop(settings,"stock_name",text="名称")
            exists=settings.stock_presets.get(settings.stock_name.strip()) is not None
            row.operator("flatfab.stock",text="更新" if exists else "保存").action="SAVE"
            if exists:
                row.operator("flatfab.stock",text="",icon="FILE_REFRESH").action="LOAD"
                row.operator("flatfab.stock",text="",icon="TRASH").action="REMOVE"
            box.prop(settings,"stock_color")
            _duo(box,settings,"nominal_mm","solidify_thickness_mm","标称","实测")
            _duo(box,settings,"kerf_mm","joint_fit_mm","切缝","单侧余量")
            _duo(box,settings,"joint_tolerance_width_only","stock_kerf","仅宽度","按板补偿")
            _duo(box,settings,"stock_rotate","stock_mirror")
            row=box.row(align=True)
            row.operator("flatfab.set_stock",text="标记选中" if settings.stock_name.strip() else "清除标记")
            row.operator("flatfab.match_stock",text="按板厚匹配")
            if settings.stock_presets:
                row=box.row(align=True)
                row.prop(settings,"use_sheet_size",text="板材尺寸")
                if settings.use_sheet_size:
                    row.prop(settings,"multi_sheet",text="分张排版")
                if not _multi(settings):
                    box.label(text="混合板厚请启用分张排版",icon="INFO")
                else:
                    box.label(text="按材料、颜色、板厚分张",icon="INFO")
            box.operator("flatfab.stock_defaults",text="添加常用材料 · 12 组",icon="PRESET")
            row=box.row(align=True)
            row.operator("flatfab.stock_import",text="导入库",icon="IMPORT")
            row.operator("flatfab.stock_export",text=f"导出 {len(settings.stock_presets)} 组",icon="EXPORT")
            box.prop(settings,"show_rates",text="加工单价",emboss=False,icon="TRIA_DOWN" if settings.show_rates else "TRIA_RIGHT")
            if settings.show_rates:
                _duo(box,settings,"stock_price","cut_price")
                box.prop(settings,"engrave_price")
        block=_section(layout,"gauge","公差试片","DRIVER_DISTANCE")
        if block is not None:
            row = block.row(align=True)
            row.prop(settings,"gauge_step_mm")
            row.prop(settings,"gauge_range")
            row=block.row(align=True)
            if settings.gauge_range:
                row.prop(settings,"gauge_start")
                row.prop(settings,"gauge_end")
            else:
                row.prop(settings,"gauge_pairs",text="每侧")
            row=block.row(align=True)
            row.prop(settings,"gauge_radius")
            row.prop(settings,"gauge_tab")
            row=block.row(align=True)
            row.prop(settings,"gauge_choice")
            row.operator("flatfab.calibrate")
            widths = _gauge_widths(settings)
            if widths[0]<=0:
                block.label(text="请检查范围与步长，最多 128 槽",icon="ERROR")
            else:
                block.label(text=f"斜角端起  {widths[0]:g} – {widths[-1]:g} mm · {len(widths)} 槽")
            row = block.row(align=True)
            row.prop(settings,"gauge_depth_mm")
            _primary(row, "flatfab.gauge", "生成试片", "gauge")
            row = block.row(align=True)
            row.prop(settings,"gauge_labels")
            row.operator("flatfab.gauge_svg", text="试片 SVG", icon="EXPORT")
            if settings.use_kerf:
                block.label(text=f"导出补偿全宽 {settings.kerf_mm:g} mm", icon="INFO")


    def draw_joints(self,context,settings,selected):
        layout=self.layout
        scene=context.scene
        row=layout.row(align=True)
        _primary(row, "flatfab.sync_project", "同步工程", "sync")
        row.prop(settings,"sync_uv",text="含 UV")
        matches=_pair_records(scene,selected)
        box=_section(layout,"joint","参数化连接","MOD_BOOLEAN",True)
        if box is not None:
            if len(selected)!=2:
                box.label(text="选两块原板，或多选批量边插",icon="INFO")
            row = box.row(align=True)
            row.prop(settings, "joint_type", text="")
            current = next((r for r in matches if r.joint_type == settings.joint_type), None)
            if current:
                row.operator("flatfab.load_joint_params", text="", icon="FILE_REFRESH").joint_id = current.joint_id
            if len(matches) > 1 or (matches and not current):
                row=box.grid_flow(columns=2,even_columns=True,align=True)
                for r in matches:
                    label = settings.bl_rna.properties["joint_type"].enum_items[r.joint_type].name
                    row.operator("flatfab.load_joint_params", text=label).joint_id = r.joint_id
            if settings.joint_type not in {"H_CLASP","LATCH","WEDGE","SLIDE","KEY"}:
                row = box.row(align=True)
                row.prop(settings, "joint_tolerance_mm", text="公差")
                row.prop(settings, "joint_tolerance_width_only", text="仅宽度")
                if not settings.joint_tolerance_width_only:
                    box.prop(settings, "joint_fit_mm", text="槽深余量" if settings.joint_type == "EDGE_CONNECT" else "厚度单侧余量")
                row = box.row(align=True)
                row.prop(settings, "joint_round_slots")
                if settings.joint_round_slots:
                    row.prop(settings, "joint_radius_mm", text="半径")
            if settings.joint_type == "EDGE_INSERT":
                row = box.row(align=True)
                row.prop(settings, "joint_extension_mm", text="伸出")
                row.prop(settings, "joint_lead_mm", text="导角")
                box.prop(settings, "joint_allow_boundary_insert", text="允许贴边")
                box.separator(factor=0.4)
                box.row(align=True).prop(settings, "joint_tooth_mode", expand=True)
                if settings.joint_tooth_mode == "AVERAGE":
                    row = box.row(align=True)
                    row.prop(settings, "joint_average_input", text="")
                    if settings.joint_average_input == "COUNT":
                        row.prop(settings, "joint_tooth_count", text="齿数")
                    else:
                        row.prop(settings, "joint_tooth_width_mm", text="齿宽")
                elif settings.joint_tooth_mode == "POINT":
                    row = box.row(align=True)
                    row.prop(settings, "joint_tooth_count", text="齿数")
                    row.prop(settings, "joint_tooth_width_mm", text="齿宽")
                    box.prop(settings, "joint_point_edge_distance_mm")
                else:
                    for i, marker in enumerate(settings.joint_markers):
                        row = box.row(align=True)
                        row.label(text=f"标记 {i + 1}")
                        row.prop(marker, "gap_mm", text="间距")
                        row.prop(marker, "width_mm", text="宽度")
                        op = row.operator("flatfab.remove_joint_marker", text="", icon="X")
                        op.index = i
                    box.operator("flatfab.add_joint_marker", text="增加标记", icon="ADD")

            elif settings.joint_type == "KEY":
                row = box.row(align=True)
                row.prop(settings,"pin_width")
                row.prop(settings,"pin_depth")
                row = box.row(align=True)
                row.prop(settings,"pin_gap")
            elif settings.joint_type == "SLIDE":
                row = box.row(align=True)
                row.prop(settings,"rail_width")
                row.prop(settings,"rail_travel")
                row = box.row(align=True)
                row.prop(settings,"pin_gap")
                row.prop(settings,"joint_extension_mm")
            elif settings.joint_type == "WEDGE":
                row = box.row(align=True)
                row.prop(settings,"rail_width")
                row.prop(settings,"pin_gap")
                row = box.row(align=True)
                row.prop(settings,"lock_stock")
                row.prop(settings,"lock_length")
                row = box.row(align=True)
                row.prop(settings,"lock_height")
                row.prop(settings,"lock_taper")
                row = box.row(align=True)
                row.prop(settings,"lock_tip")
            elif settings.joint_type == "LATCH":
                row = box.row(align=True)
                row.prop(settings,"rail_width")
                row.prop(settings,"pin_gap")
                row = box.row(align=True)
                row.prop(settings,"lock_stock")
                row.prop(settings,"lock_length")
                row = box.row(align=True)
                row.prop(settings,"lock_height")
                row.prop(settings,"lock_head")
                row = box.row(align=True)
                row.prop(settings,"lock_tip")
            elif settings.joint_type == "CROSS":
                box.separator()
                row = box.row(align=True)
                row.prop(settings, "joint_cross_ratio", text="分割 %")
                row.prop(settings, "joint_cross_reverse", text="反向")

            elif settings.joint_type == "EDGE_CONNECT":
                box.separator()
                row = box.row(align=True)
                row.prop(settings, "joint_tooth_count", text="齿对数")
                row.prop(settings, "joint_edge_depth_mm", text="齿深")
                row = box.row(align=True)
                row.prop(settings, "joint_edge_wedge")
                if settings.joint_edge_wedge:
                    row.prop(settings, "joint_edge_wedge_ratio")

            elif settings.joint_type == "H_CLASP":
                box.separator()
                row = box.row(align=True)
                row.prop(settings, "joint_h_tongue_length_mm", text="舌长")
                row.prop(settings, "joint_h_total_length_mm", text="总长")
                row = box.row(align=True)
                row.prop(settings, "joint_h_count", text="扣数")
                row.prop(settings, "joint_h_chamfer_mm", text="倒角")
                box.prop(settings, "joint_h_reverse")

            else:
                box.separator()
                box.prop(settings, "joint_through_reverse")

            row = box.row(align=True)
            action = row.row(align=True)
            action.enabled = len(selected) == 2
            _primary(action, "flatfab.create_joint", "更新连接" if current else "生成连接", "refresh" if current else "join")
            if settings.joint_type == "EDGE_INSERT":
                batch = row.row(align=True)
                batch.enabled = len(selected) >= 2
                _primary(batch, "flatfab.create_edge_insert_batch", "批量边插", "batch")
            box.separator(factor=0.5)
            box.prop(settings, "ui_detection", icon="TRIA_DOWN" if settings.ui_detection else "TRIA_RIGHT",
                     emboss=False)
            if settings.ui_detection:
                box.prop(settings, "joint_detect_tolerance_mm")
                box.prop(settings, "joint_angle_tolerance_deg")

        box=_section(layout,"assembly","装配检查","VIEWZOOM")
        if box is not None:
            row=box.row(align=True)
            row.prop(settings,"travel_check",text="抽出距离")
            row.operator("flatfab.assembly",text="查干涉",icon="ZOOM_SELECTED")
            if settings.travel_check:
                _duo(box,settings,"travel_axis","travel_steps","方向","采样")
            _duo(box,settings,"min_web","min_hole","最窄留料","最小孔宽")
            if settings.findings and settings.findings!="[]":
                issues=json.loads(settings.findings)
                idx=settings.finding_index%len(issues)
                nav=box.row(align=True)
                nav.operator("flatfab.find_issue",text="",icon="TRIA_LEFT").delta=-1
                nav.operator("flatfab.find_issue",text=f"{idx+1}/{len(issues)} {issues[idx][2]}").delta=0
                nav.operator("flatfab.find_issue",text="",icon="TRIA_RIGHT").delta=1

    def draw_records(self,context,settings,selected):
        layout=self.layout
        scene=context.scene
        if not scene.flatfab_joints:
            return
        box=_section(layout,"records","连接记录","LINKED",note=str(len(scene.flatfab_joints)))
        if box is not None:
            row=box.row(align=True)
            row.prop(settings,"record_search",text="",icon="VIEWZOOM")
            row.prop(settings,"record_selected",text="仅选中",toggle=True)
            records=list(_matching_records(scene,selected))
            if not records:
                box.label(text="没有匹配的连接")
            for record,code,mode,names in records:
                row=box.row(align=True)
                row.operator("flatfab.focus_joint",text=" ".join(filter(None,(code,mode," ↔ ".join(names)))),
                             icon="RESTRICT_SELECT_OFF",emboss=False).joint_id=record.joint_id
                row=box.row(align=True)
                for op,label,icon in [("load_joint_params","载入","NONE"),("apply_joint_params","应用","NONE"),
                                      ("regenerate_joint","重算","NONE"),("clear_joint_geometry","","MOD_BOOLEAN"),
                                      ("delete_joint","","TRASH")]:
                    row.operator("flatfab."+op,text=label,icon=icon).joint_id=record.joint_id
                box.separator(factor=.4)
        box=_section(layout,"batch","全部连接管理","TOOL_SETTINGS")
        if box is not None:
            box.operator("flatfab.regenerate_all_joints",text="升级旧连接 · 全部重算",icon="FILE_REFRESH")
            row=box.row(align=True)
            row.operator("flatfab.clear_joint_geometry",text="清除全部几何")
            row.operator("flatfab.delete_all_joints",text="删除全部",icon="TRASH")

    def draw_layout(self,context,settings,flats):
        layout=self.layout
        box=_section(layout,"sheet","板材与间距","MESH_GRID",True)
        if box is not None:
            row=box.row(align=True)
            row.prop(settings,"use_sheet_size",text="按板材尺寸")
            if settings.use_sheet_size:
                row.prop(settings,"multi_sheet",text="多张排版")
                _duo(box,settings,"sheet_width_mm","sheet_height_mm","宽","高")
                _duo(box,settings,"sheet_margin_mm","gap_mm","边距","间距")
            else:
                _duo(box,settings,"row_width_mm","gap_mm","行宽","间距")
            if _multi(settings):
                _duo(box,settings,"contour_nesting","reuse_offcut","轮廓嵌套","优先余料")
                if settings.reuse_offcut:
                    _duo(box,settings,"offcut_w","offcut_h")
            else:
                box.prop(settings,"square_packing",text="自动估算方形行宽")
            _duo(box,settings,"sort_mode","allow_rotate_90","","允许旋转")
        box=_section(layout,"flatten","展平与更新","MODIFIER",True,note="1:1")
        if box is not None:
            _duo(box,settings,"use_modifiers","include_accessories","含修改器","带配件")
            box.prop(settings,"clear_before_build",text="重新展平时清空旧排版")
            box.prop(settings,"show_projection",text="投影与识别",emboss=False,icon="TRIA_DOWN" if settings.show_projection else "TRIA_RIGHT")
            if settings.show_projection:
                box.prop(settings,"projection_mode")
                _duo(box,settings,"angle_tolerance","plane_tolerance_mm","角差 °","面差")
                box.prop(settings,"long_side_horizontal",text="长边水平")
            action=box.row(align=True)
            _primary(action, "flatfab.flatten_selected", "展平", "flat").refresh = False
            _primary(action, "flatfab.flatten_selected", "原位更新", "refresh").refresh = True

            if flats:
                row=box.row(align=True)
                _primary(row, "flatfab.flatten_selected", "更新变化件", "refresh").changed_only=True
                _primary(row, "flatfab.flatten_selected", "更新全部", "sync").sync_all=True

        box=_section(layout,"pack","方向与重排","ORIENTATION_GLOBAL",True)
        if box is not None:
            row=box.row(align=True)
            row.operator("flatfab.select_layout",text="选中排版")
            row.operator("flatfab.rotate_selected_90",text="+90°").direction="CCW"
            row.operator("flatfab.rotate_selected_90",text="−90°").direction="CW"
            row=box.row(align=True)
            row.operator("flatfab.mirror_selected",text="镜像 X").axis="X"
            row.operator("flatfab.mirror_selected",text="镜像 Y").axis="Y"
            row=box.row(align=True)
            row.prop(settings,"use_lock_groups",text="锁组排版")
            if settings.use_lock_groups:
                row.prop(settings,"use_name_lock_groups",text="按名称识别")
                row=box.row(align=True)
                row.prop(settings,"lock_group_name",text="组")
                row.operator("flatfab.assign_lock_group",text="锁定")
                row.operator("flatfab.clear_lock_group",text="解除")
            row=box.row(align=True)
            row.operator("flatfab.repack_preserve", text="保留方向", icon="CON_LOCLIKE")
            _primary(row, "flatfab.repack", "自动重排", "pack")

            if flats or settings.use_sheet_size:
                row=box.row(align=True)
                row.operator("flatfab.update_sheet",text="更新边框")
            if settings.use_sheet_size:
                row.operator("flatfab.utilization",text="统计利用率")
                if settings.usage_report:
                    box.prop(settings,"show_usage",toggle=True)
                    if settings.show_usage:
                        for line in json.loads(settings.usage_report):
                            box.label(text=line)
            if flats:
                bounds=world_xy_bounds_mm(context.scene,flats)
                if bounds:
                    w,h=bounds[2]-bounds[0],bounds[3]-bounds[1]
                    box.label(text=f"排版范围  {w:.1f} × {h:.1f} mm")
        box=_section(layout,"manage","输出集合与清理","OUTLINER_COLLECTION")
        if box is not None:
            box.prop(settings,"output_collection")
            box.prop(settings,"prefix")
            box.operator("flatfab.clear_layout", icon="TRASH")

    def draw_output(self,context,settings,flats):
        layout=self.layout
        box=_section(layout,"format","页面与补偿","DOCUMENTS",True,note=f"{len(flats)} 件")
        if box is not None:
            box.row(align=True).prop(settings,"export_format",expand=True)
            _duo(box,settings,"export_scope","export_page_mode","","")
            if settings.export_page_mode=="SHEET":
                _duo(box,settings,"sheet_width_mm","sheet_height_mm","宽","高")
                if _multi(settings):
                    box.label(text="总览含板间距，分张请用 ZIP",icon="INFO")
            else:
                box.prop(settings,"export_margin_mm")
            _duo(box,settings,"use_kerf","kerf_mm","切缝补偿","全宽")
            if settings.use_kerf:
                box.prop(settings,"stock_kerf",text="读取各板材料切缝")
                box.label(text="加工软件中请关闭重复补偿",icon="INFO")
        box=_section(layout,"checks","检查与导出","EXPORT",True)
        if box is not None:
            _duo(box,settings,"min_hole","min_web","最小孔宽","最窄留料")
            row=box.row(align=True)
            row.operator("flatfab.preflight",text="检查刀线",icon="CHECKMARK")
            row.operator("flatfab.update_uv",text="更新 UV",icon="UV_DATA")
            row=box.row(align=True)
            row.operator("flatfab.bom",text="BOM 清单")
            row.prop(settings,"bill_group",text="合并同件")
            row=box.row(align=True)
            row.scale_y=1.12
            _primary(row, "flatfab.export_layout", ("总览 " if _multi(settings) else "导出 ")+settings.export_format, "export")
            if settings.use_sheet_size:
                _primary(row, "flatfab.batch_export", "分张 ZIP", "export")
        box=_section(layout,"labels","编号与雕刻","SORTALPHA")
        if box is not None:
            row = box.row(align=True)
            row.prop(settings,"number_prefix", text="前缀")
            row.operator("flatfab.number", icon="SORTALPHA")
            active = context.active_object
            if active and active.get(GENERATED_TAG):
                active = _source(active)
            if active and active.get(PART_CODE):
                box.label(text=f"{active[PART_CODE]}   {active.name}")
            row = box.row(align=True)
            row.prop(settings,"export_sheet_border", text="板材边框")
            row.prop(settings,"export_labels", text="零件标注")
            if settings.export_labels:
                box.prop(settings,"label_mode")
                box.prop(settings,"joint_labels")
                box.prop(settings,"label_size_mm")
                if settings.export_format == "PDF":
                    box.label(text="PDF 中文标签可能缺字", icon="INFO")

        box=_section(layout,"layers","加工图层与线宽","RENDERLAYERS")
        if box is not None:
            if settings.export_format in {"SVG","DXF"}:
                box.prop(settings,"split_cuts")
                if settings.split_cuts:
                    row = box.row(align=True)
                    if settings.export_format == "SVG":
                        row.prop(settings,"inner_color",text="内")
                        row.prop(settings,"outer_color",text="外")
                        box.prop(settings,"inner_width")
                    else:
                        row.prop(settings,"inner_aci",text="内色号")
                        row.prop(settings,"outer_aci",text="外色号")
            if settings.export_format!="PDF":
                box.prop(settings,"aux_show")
                if settings.aux_show:
                    box.prop(settings,"aux_layer")
                    layer=settings.aux_layer.lower()
                    row=box.row(align=True)
                    row.prop(settings,layer+("_aci" if settings.export_format=="DXF" else "_color"))
                    row.prop(settings,layer+"_width")
                    if layer!="sheet":
                        box.label(text="展平件局部坐标 · mm")
                        for a,b in [("aux_x","aux_y"),("aux_u","aux_v")]:
                            row=box.row(align=True)
                            row.prop(settings,a)
                            row.prop(settings,b)
                        row=box.row(align=True)
                        row.prop(settings,"aux_index")
                        row.operator("flatfab.line",text="写入").action="SAVE"
                        row.operator("flatfab.line",text="载入").action="LOAD"
                        row.operator("flatfab.line",text="",icon="X").action="REMOVE"
            box.prop(settings,"export_line_width_mm")



classes = (
    FLATFAB_OT_initialize,
    FLATFAB_OT_set_scene_unit,
    FLATFAB_OT_holes,
    FLATFAB_OT_outline,
    FLATFAB_OT_bevel,
    FLATFAB_OT_apply_solidify,
    FLATFAB_PG_JointMarker,
    FLATFAB_PG_JointRecord,
    FLATFAB_PG_Stock,
    FLATFAB_PG_Settings,
    FLATFAB_OT_stock_defaults,
    FLATFAB_OT_stock_export,
    FLATFAB_OT_stock_import,
    FLATFAB_OT_stock,
    FLATFAB_OT_calibrate,
    FLATFAB_OT_line,
    FLATFAB_OT_gauge,
    FLATFAB_OT_gauge_svg,
    FLATFAB_OT_add_joint_marker,
    FLATFAB_OT_remove_joint_marker,
    FLATFAB_OT_create_joint,
    FLATFAB_OT_create_edge_insert_batch,
    FLATFAB_OT_regenerate_joint,
    FLATFAB_OT_regenerate_all_joints,
    FLATFAB_OT_clear_joint_geometry,
    FLATFAB_OT_delete_joint,
    FLATFAB_OT_delete_all_joints,
    FLATFAB_OT_load_joint_params,
    FLATFAB_OT_apply_joint_params,
    FLATFAB_OT_flatten_selected,
    FLATFAB_OT_number,
    FLATFAB_OT_batch_export,
    FLATFAB_OT_bom,
    FLATFAB_OT_utilization,
    FLATFAB_OT_match_stock,
    FLATFAB_OT_set_stock,
    FLATFAB_OT_repack,
    FLATFAB_OT_repack_preserve,
    FLATFAB_OT_mirror_selected,
    FLATFAB_OT_rotate_selected_90,
    FLATFAB_OT_assign_lock_group,
    FLATFAB_OT_clear_lock_group,
    FLATFAB_OT_update_sheet,
    FLATFAB_OT_select_layout,
    FLATFAB_OT_find_issue,
    FLATFAB_OT_assembly,
    FLATFAB_OT_sync_project,
    FLATFAB_OT_preflight,
    FLATFAB_OT_update_uv,
    FLATFAB_OT_clear_layout,
    FLATFAB_OT_export_layout,
    FLATFAB_OT_focus_joint,
    FLATFAB_Preferences,
    FLATFAB_PT_main,
)


def register():
    global _label_handle
    for cls in classes:
        bpy.utils.register_class(cls)

    bpy.types.Scene.flatfab_settings = PointerProperty(type=FLATFAB_PG_Settings)
    bpy.types.Scene.flatfab_joints = CollectionProperty(type=FLATFAB_PG_JointRecord)
    bpy.types.Scene.flatfab_last_result = StringProperty(default="")
    bpy.app.handlers.load_post.append(_bind_legacy)
    if hasattr(bpy.data, "scenes"):
        _bind_legacy(None)
    if not bpy.app.background:
        _label_handle = bpy.types.SpaceView3D.draw_handler_add(_draw_plate_labels,(), "WINDOW","POST_PIXEL")
        _init_action_icon()
        bpy.app.handlers.load_post.append(_reset_selection)
        bpy.app.timers.register(_watch_selection, first_interval=0.1, persistent=True)


def unregister():
    global _action_icons, _label_handle
    if _label_handle is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_label_handle,"WINDOW")
        _label_handle = None
    if _action_icons is not None:
        from bpy.utils import previews
        previews.remove(_action_icons)
        _action_icons = None
    if bpy.app.timers.is_registered(_watch_selection):
        bpy.app.timers.unregister(_watch_selection)
    if _reset_selection in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_reset_selection)
    if _bind_legacy in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_bind_legacy)
    _reset_selection(None)
    if hasattr(bpy.types.Scene, "flatfab_last_result"):
        del bpy.types.Scene.flatfab_last_result
    if hasattr(bpy.types.Scene, "flatfab_joints"):
        del bpy.types.Scene.flatfab_joints
    if hasattr(bpy.types.Scene, "flatfab_settings"):
        del bpy.types.Scene.flatfab_settings

    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)

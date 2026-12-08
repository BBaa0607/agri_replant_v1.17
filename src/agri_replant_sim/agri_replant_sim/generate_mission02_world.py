#!/usr/bin/env python3
"""Generate Gazebo Sim (gz Harmonic) paddy field worlds from mission_02 parameters.

Key design choices:
1. Directly consumes ``experiments/mission_02`` parameters, metadata, and raw KML.
2. Treats the three dense north-south vertical strips in the raw KML
   (xf ~= 24.55, 49.25, 74.10 m) as raised internal paddy bunds (non-planting,
   non-landing barriers) and filters out all false-positive KML points inside
   those strips rather than treating them as missing seedlings.
3. Disables directional sun shadows (replanting-only workflow) and batches all
   rice seedlings into per-bay collision-free static OBJ meshes so Gazebo Sim
   maintains RTF ~= 1.0 even across the full 99 m x 49.5 m paddy field.
4. Follows the PX4 v1.17 ``PX4-gazebo-models`` world contract (no embedded base
   system plugins by default so PX4's ``server.config`` is never shadowed).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw
import yaml


KML_NS = {"kml": "http://www.opengis.net/kml/2.2"}
WGS84_A = 6_378_137.0
WGS84_E2 = 0.00669437999014


def wgs84_meters_per_degree(lat_deg: float) -> Tuple[float, float]:
    """Return (m_per_deg_lon, m_per_deg_lat) on the WGS-84 ellipsoid."""
    lat_rad = math.radians(lat_deg)
    sin_lat = math.sin(lat_rad)
    denom = 1.0 - WGS84_E2 * sin_lat * sin_lat
    n_rad = WGS84_A / math.sqrt(denom)
    m_rad = WGS84_A * (1.0 - WGS84_E2) / (denom ** 1.5)
    m_per_deg_lon = math.radians(1.0) * n_rad * math.cos(lat_rad)
    m_per_deg_lat = math.radians(1.0) * m_rad
    return m_per_deg_lon, m_per_deg_lat


def field_to_wgs84(
    xf_m: float,
    yf_m: float,
    base_lon_deg: float,
    base_lat_deg: float,
    dominant_row_angle_deg: float,
    enu_to_field_offset_m: Sequence[float],
) -> Tuple[float, float]:
    """Convert FIELD_LOCAL_ALIGNED (xf, yf) back to WGS-84 (lon_deg, lat_deg)."""
    dx, dy = float(enu_to_field_offset_m[0]), float(enu_to_field_offset_m[1])
    th = math.radians(-dominant_row_angle_deg)
    c, s = math.cos(th), math.sin(th)
    ux = xf_m - dx
    uy = yf_m - dy
    # Forward: xf = c*e - s*n + dx, yf = s*e + c*n + dy
    # Inverse: e = c*ux + s*uy, n = -s*ux + c*uy
    enu_e = c * ux + s * uy
    enu_n = -s * ux + c * uy
    m_per_deg_lon, m_per_deg_lat = wgs84_meters_per_degree(base_lat_deg)
    lon_deg = base_lon_deg + enu_e / m_per_deg_lon
    lat_deg = base_lat_deg + enu_n / m_per_deg_lat
    return lon_deg, lat_deg


def load_and_filter_kml_points(
    kml_path: Path,
    base_lon_deg: float,
    base_lat_deg: float,
    dominant_row_angle_deg: float,
    enu_to_field_offset_m: Sequence[float],
    internal_bunds: Sequence[dict],
) -> Tuple[np.ndarray, Dict[str, int]]:
    """Parse raw KML into FIELD_LOCAL_ALIGNED coordinates and filter out bund strips."""
    root = ET.parse(kml_path).getroot()
    m_per_deg_lon, m_per_deg_lat = wgs84_meters_per_degree(base_lat_deg)
    th = math.radians(-dominant_row_angle_deg)
    c, s = math.cos(th), math.sin(th)
    dx, dy = float(enu_to_field_offset_m[0]), float(enu_to_field_offset_m[1])

    kept: List[Tuple[float, float]] = []
    stats: Dict[str, int] = {"total_kml_points": 0, "filtered_bund_points": 0}
    for bund in internal_bunds:
        stats[f"filtered_{bund['name']}"] = 0

    for placemark in root.findall(".//kml:Placemark", KML_NS):
        coord = placemark.findtext(
            "kml:Point/kml:coordinates", default="", namespaces=KML_NS
        ).strip()
        if not coord:
            continue
        fields = coord.split(",")
        if len(fields) < 2:
            continue
        lon, lat = float(fields[0]), float(fields[1])
        stats["total_kml_points"] += 1
        enu_e = (lon - base_lon_deg) * m_per_deg_lon
        enu_n = (lat - base_lat_deg) * m_per_deg_lat
        xf = c * enu_e - s * enu_n + dx
        yf = s * enu_e + c * enu_n + dy

        inside_bund = False
        for bund in internal_bunds:
            x_lo, x_hi = bund["filter_xf_range_m"]
            if x_lo <= xf <= x_hi:
                stats[f"filtered_{bund['name']}"] += 1
                stats["filtered_bund_points"] += 1
                inside_bund = True
                break
        if not inside_bund:
            kept.append((xf, yf))

    stats["kept_missing_points"] = len(kept)
    return np.array(kept, dtype=np.float64), stats


def compute_paddy_bays(
    field_length_m: float, internal_bunds: Sequence[dict]
) -> List[Tuple[str, float, float]]:
    """Split [0, field_length_m] into paddy bays separated by internal bunds."""
    sorted_bunds = sorted(internal_bunds, key=lambda b: float(b["center_xf_m"]))
    bays: List[Tuple[str, float, float]] = []
    cursor = 0.0
    for idx, bund in enumerate(sorted_bunds, start=1):
        center = float(bund["center_xf_m"])
        half_w = 0.5 * float(bund["width_m"])
        bays.append((f"bay_{idx}", cursor, center - half_w))
        cursor = center + half_w
    bays.append((f"bay_{len(sorted_bunds) + 1}", cursor, field_length_m))
    return bays


def generate_textures(tex_dir: Path, seed: int) -> None:
    """Create local tileable PNG textures (no external Fuel network dependency)."""
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)

    # 1. Paddy wet mud + shallow standing water texture
    size = 512
    base = np.zeros((size, size, 3), dtype=np.float32)
    base[:, :, 0] = 66.0   # R
    base[:, :, 1] = 74.0   # G
    base[:, :, 2] = 56.0   # B
    # Multi-frequency smooth mud/water mottling
    coarse = rng.normal(0.0, 9.0, (64, 64, 1)).astype(np.float32)
    coarse_img = Image.fromarray(
        np.clip(coarse[:, :, 0] + 128.0, 0, 255).astype(np.uint8)
    ).resize((size, size), resample=Image.BILINEAR)
    coarse_arr = (np.asarray(coarse_img, dtype=np.float32) - 128.0)[:, :, None]
    fine = rng.normal(0.0, 4.0, (size, size, 3)).astype(np.float32)
    # Subtle horizontal row-tillage sheen
    y_grid = np.linspace(0.0, 8.0 * math.pi, size, dtype=np.float32)[:, None, None]
    ripple = 3.5 * np.sin(y_grid)
    paddy = np.clip(base + coarse_arr + fine + ripple, 0, 255).astype(np.uint8)
    Image.fromarray(paddy, mode="RGB").save(tex_dir / "paddy_water_mud.png")

    # 2. Bund compacted earthen ridge + sparse edge grass texture
    bund = np.zeros((size, size, 3), dtype=np.float32)
    bund[:, :, 0] = 126.0
    bund[:, :, 1] = 104.0
    bund[:, :, 2] = 72.0
    patch = rng.normal(0.0, 14.0, (64, 64)).astype(np.float32)
    patch_img = Image.fromarray(
        np.clip(patch + 128.0, 0, 255).astype(np.uint8)
    ).resize((size, size), resample=Image.BILINEAR)
    patch_arr = np.asarray(patch_img, dtype=np.float32) - 128.0
    grass_mask = (patch_arr > 8.0).astype(np.float32)[:, :, None]
    bund[:, :, 0] += patch_arr * 0.8
    bund[:, :, 1] += patch_arr * 0.9
    bund[:, :, 2] += patch_arr * 0.6
    # Subtle muted grass flecks on bund crest
    bund = bund * (1.0 - 0.35 * grass_mask) + np.array([78.0, 108.0, 56.0]) * (
        0.35 * grass_mask
    )
    bund += rng.normal(0.0, 5.5, (size, size, 3)).astype(np.float32)
    Image.fromarray(np.clip(bund, 0, 255).astype(np.uint8), mode="RGB").save(
        tex_dir / "bund_soil_grass.png"
    )

    # 3. Concrete farm road texture with expansion joints
    road = np.full((size, size, 3), [182.0, 184.0, 180.0], dtype=np.float32)
    road += rng.normal(0.0, 6.0, (size, size, 3)).astype(np.float32)
    road_img = Image.fromarray(np.clip(road, 0, 255).astype(np.uint8), mode="RGB")
    draw = ImageDraw.Draw(road_img)
    for pos in (0, 256):
        draw.line([(pos, 0), (pos, size - 1)], fill=(138, 140, 136), width=3)
        draw.line([(0, pos), (size - 1, pos)], fill=(138, 140, 136), width=3)
    road_img.save(tex_dir / "concrete_road.png")


def write_tiled_quad_obj(
    out_path: Path, size_x: float, size_y: float, tile_m: float = 4.0
) -> None:
    """Write a centered XY quad OBJ at z=0 with tiled UVs for crisp textures."""
    hx = 0.5 * size_x
    hy = 0.5 * size_y
    u_rep = max(1.0, size_x / tile_m)
    v_rep = max(1.0, size_y / tile_m)
    lines = [
        "# Tiled ground quad generated by agri_replant_sim",
        f"v {-hx:.4f} {-hy:.4f} 0.0000",
        f"v {hx:.4f} {-hy:.4f} 0.0000",
        f"v {hx:.4f} {hy:.4f} 0.0000",
        f"v {-hx:.4f} {hy:.4f} 0.0000",
        "vt 0.0000 0.0000",
        f"vt {u_rep:.4f} 0.0000",
        f"vt {u_rep:.4f} {v_rep:.4f}",
        f"vt 0.0000 {v_rep:.4f}",
        "vn 0.0000 0.0000 1.0000",
        "f 1/1/1 2/2/1 3/3/1",
        "f 1/1/1 3/3/1 4/4/1",
    ]
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_batched_rice_obj(
    out_path: Path,
    centers_xy: np.ndarray,
    base_z: float,
    plant_height_m: float,
    plant_height_jitter_m: float,
    canopy_radius_m: float,
    rng: np.random.Generator,
) -> int:
    """Batch rice seedlings into one static OBJ mesh.

    Each seedling is built from 3 outward-splayed leaves arranged at 120 deg
    intervals (double-sided for visibility from both nadir UAV views and
    oblique GUI views): 7 shared vertices and 6 triangles per plant.
    """
    n_plants = int(len(centers_xy))
    if n_plants == 0:
        out_path.write_text("# empty bay\n", encoding="utf-8")
        return 0

    heights = np.clip(
        plant_height_m + rng.uniform(-plant_height_jitter_m, plant_height_jitter_m, n_plants),
        0.08,
        0.50,
    )
    yaws = rng.uniform(0.0, 2.0 * math.pi, n_plants)
    radii = canopy_radius_m * rng.uniform(0.85, 1.15, n_plants)

    # Local 3-leaf fan template around origin:
    # vertex 0: root (0, 0, 0)
    # leaf k in {0, 1, 2}: two upper corners at angles (a_k - d_ang, a_k + d_ang)
    # so top-down view sees a clear 3-blade green rosette rather than zero-width lines.
    leaf_angles = np.array([0.0, 2.0 * math.pi / 3.0, 4.0 * math.pi / 3.0])
    half_blade_ang = math.radians(17.0)
    # Precompute unit offsets for 6 upper vertices
    ang_a = leaf_angles - half_blade_ang
    ang_b = leaf_angles + half_blade_ang

    # Vectorized vertex construction: (N, 7, 3)
    verts = np.empty((n_plants, 7, 3), dtype=np.float32)
    cx = centers_xy[:, 0].astype(np.float32)
    cy = centers_xy[:, 1].astype(np.float32)
    cz = np.full(n_plants, base_z, dtype=np.float32)

    verts[:, 0, 0] = cx
    verts[:, 0, 1] = cy
    verts[:, 0, 2] = cz

    for k in range(3):
        a1 = yaws + ang_a[k]
        a2 = yaws + ang_b[k]
        r1 = radii
        r2 = radii * 0.92
        h1 = heights
        h2 = heights * 0.88
        idx1 = 1 + 2 * k
        idx2 = 2 + 2 * k
        verts[:, idx1, 0] = cx + (r1 * np.cos(a1)).astype(np.float32)
        verts[:, idx1, 1] = cy + (r1 * np.sin(a1)).astype(np.float32)
        verts[:, idx1, 2] = cz + h1.astype(np.float32)
        verts[:, idx2, 0] = cx + (r2 * np.cos(a2)).astype(np.float32)
        verts[:, idx2, 1] = cy + (r2 * np.sin(a2)).astype(np.float32)
        verts[:, idx2, 2] = cz + h2.astype(np.float32)

    # Stream OBJ text efficiently
    flat_v = verts.reshape(-1, 3)
    with out_path.open("w", encoding="utf-8") as fh:
        fh.write(f"# Batched rice seedlings ({n_plants} plants)\n")
        fh.write("vn 0 0 1\n")
        # Write vertices in chunks
        chunk = 10_000
        for start in range(0, len(flat_v), chunk):
            sub = flat_v[start : start + chunk]
            fh.writelines(
                f"v {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in sub
            )
        # Faces: 6 double-sided triangles per plant (1-indexed)
        base_indices = np.arange(n_plants, dtype=np.int64) * 7 + 1
        for start in range(0, n_plants, chunk):
            b_sub = base_indices[start : start + chunk]
            lines = []
            for b in b_sub:
                lines.append(
                    f"f {b}//1 {b+1}//1 {b+2}//1\n"
                    f"f {b}//1 {b+2}//1 {b+1}//1\n"
                    f"f {b}//1 {b+3}//1 {b+4}//1\n"
                    f"f {b}//1 {b+4}//1 {b+3}//1\n"
                    f"f {b}//1 {b+5}//1 {b+6}//1\n"
                    f"f {b}//1 {b+6}//1 {b+5}//1\n"
                )
            fh.writelines(lines)
    return n_plants


def write_batched_discs_obj(
    out_path: Path,
    centers_xy: np.ndarray,
    z_m: float,
    radius_m: float,
    segments: int = 8,
) -> int:
    """Batch flat circular target markers (radius = drop tolerance) into one OBJ."""
    n_pts = int(len(centers_xy))
    if n_pts == 0:
        out_path.write_text("# empty markers\n", encoding="utf-8")
        return 0

    angles = np.linspace(0.0, 2.0 * math.pi, segments, endpoint=False)
    dx = (radius_m * np.cos(angles)).astype(np.float32)
    dy = (radius_m * np.sin(angles)).astype(np.float32)

    with out_path.open("w", encoding="utf-8") as fh:
        fh.write(f"# Batched missing-seedling target markers ({n_pts} points, r={radius_m}m)\n")
        fh.write("vn 0 0 1\n")
        for x, y in centers_xy:
            fh.write(f"v {x:.3f} {y:.3f} {z_m:.3f}\n")
            for k in range(segments):
                fh.write(f"v {x + dx[k]:.3f} {y + dy[k]:.3f} {z_m:.3f}\n")
        stride = segments + 1
        for i in range(n_pts):
            c_idx = i * stride + 1
            for k in range(segments):
                v1 = c_idx + 1 + k
                v2 = c_idx + 1 + ((k + 1) % segments)
                fh.write(f"f {c_idx}//1 {v1}//1 {v2}//1\n")
    return n_pts


def write_zone_overlays_obj(
    out_path: Path,
    zones: Sequence[dict],
    z_m: float,
    border_width_m: float,
    pad_size_m: float,
) -> None:
    """Batch Z1-Z5 rectangular outlines and depot H-pads into one OBJ mesh."""
    verts: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []

    def add_rect(x0: float, x1: float, y0: float, y1: float, z: float) -> None:
        base = len(verts) + 1
        verts.extend([
            (x0, y0, z),
            (x1, y0, z),
            (x1, y1, z),
            (x0, y1, z),
        ])
        faces.append((base, base + 1, base + 2))
        faces.append((base, base + 2, base + 3))

    bw = border_width_m
    for zone in zones:
        x0, x1 = float(zone["field_xf_m"][0]), float(zone["field_xf_m"][1])
        y0, y1 = float(zone["field_yf_m"][0]), float(zone["field_yf_m"][1])
        # 4 frame strips
        add_rect(x0, x1, y0, y0 + bw, z_m)
        add_rect(x0, x1, y1 - bw, y1, z_m)
        add_rect(x0, x0 + bw, y0 + bw, y1 - bw, z_m)
        add_rect(x1 - bw, x1, y0 + bw, y1 - bw, z_m)

        # Depot pad outline + H mark on concrete road
        dx, dy = float(zone["sim_depot_field_xy_m"][0]), float(zone["sim_depot_field_xy_m"][1])
        hs = 0.5 * pad_size_m
        pb = 0.08
        pz = 0.008
        add_rect(dx - hs, dx + hs, dy - hs, dy - hs + pb, pz)
        add_rect(dx - hs, dx + hs, dy + hs - pb, dy + hs, pz)
        add_rect(dx - hs, dx - hs + pb, dy - hs + pb, dy + hs - pb, pz)
        add_rect(dx + hs - pb, dx + hs, dy - hs + pb, dy + hs - pb, pz)
        # H strokes inside pad
        h_half = 0.28 * pad_size_m
        h_bar = 0.07
        add_rect(dx - h_half, dx - h_half + h_bar, dy - h_half, dy + h_half, pz)
        add_rect(dx + h_half - h_bar, dx + h_half, dy - h_half, dy + h_half, pz)
        add_rect(dx - h_half + h_bar, dx + h_half - h_bar, dy - 0.5 * h_bar, dy + 0.5 * h_bar, pz)

    with out_path.open("w", encoding="utf-8") as fh:
        fh.write("# Zone boundaries (Z1-Z5) and concrete road depot pads\n")
        fh.write("vn 0 0 1\n")
        for x, y, z in verts:
            fh.write(f"v {x:.3f} {y:.3f} {z:.3f}\n")
        for a, b, c in faces:
            fh.write(f"f {a}//1 {b}//1 {c}//1\n")


def build_missing_spatial_grid(
    missing_pts: np.ndarray, cell_size_m: float
) -> Dict[Tuple[int, int], List[Tuple[float, float]]]:
    """Build a lightweight 2D spatial hash grid (pure Python/NumPy, no SciPy ABI issues)."""
    grid: Dict[Tuple[int, int], List[Tuple[float, float]]] = {}
    if len(missing_pts) == 0 or cell_size_m <= 0.0:
        return grid
    inv = 1.0 / cell_size_m
    for x, y in missing_pts:
        key = (int(math.floor(x * inv)), int(math.floor(y * inv)))
        grid.setdefault(key, []).append((float(x), float(y)))
    return grid


def generate_rice_points_for_bay(
    bay_x0: float,
    bay_x1: float,
    field_width_m: float,
    row_spacing_m: float,
    plant_spacing_m: float,
    bund_margin_m: float,
    xy_jitter_m: float,
    missing_grid: Dict[Tuple[int, int], List[Tuple[float, float]]],
    missing_clear_radius_m: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Create grid of rice seedlings inside one paddy bay, clearing true missing points."""
    xs = np.arange(bay_x0 + bund_margin_m, bay_x1 - bund_margin_m + 1e-6, plant_spacing_m)
    ys = np.arange(bund_margin_m, field_width_m - bund_margin_m + 1e-6, row_spacing_m)
    if len(xs) == 0 or len(ys) == 0:
        return np.empty((0, 2), dtype=np.float64)

    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    if xy_jitter_m > 0.0:
        pts += rng.uniform(-xy_jitter_m, xy_jitter_m, pts.shape)
        pts[:, 0] = np.clip(pts[:, 0], bay_x0 + 0.04, bay_x1 - 0.04)
        pts[:, 1] = np.clip(pts[:, 1], 0.04, field_width_m - 0.04)

    if missing_grid and missing_clear_radius_m > 0.0:
        inv = 1.0 / missing_clear_radius_m
        r2 = missing_clear_radius_m * missing_clear_radius_m
        keep = np.ones(len(pts), dtype=bool)
        for idx, (px, py) in enumerate(pts):
            ix = int(math.floor(px * inv))
            iy = int(math.floor(py * inv))
            cleared = False
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    bucket = missing_grid.get((ix + ox, iy + oy))
                    if not bucket:
                        continue
                    for mx, my in bucket:
                        dx = px - mx
                        dy = py - my
                        if dx * dx + dy * dy < r2:
                            cleared = True
                            break
                    if cleared:
                        break
                if cleared:
                    break
            if cleared:
                keep[idx] = False
        pts = pts[keep]
    return pts


def write_asset_model_config(model_dir: Path) -> None:
    """Write Gazebo model.config + placeholder model.sdf so model:// URI resolves cleanly."""
    (model_dir / "model.config").write_text(
        """<?xml version="1.0"?>
<model>
  <name>mission02_paddy_assets</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>agri_replant_sim</name>
    <email>1852616424@qq.com</email>
  </author>
  <description>Procedural batched meshes and textures for the mission_02 paddy field world.</description>
</model>
""",
        encoding="utf-8",
    )
    (model_dir / "model.sdf").write_text(
        """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="mission02_paddy_assets">
    <static>true</static>
  </model>
</sdf>
""",
        encoding="utf-8",
    )


def format_vec(values: Sequence[float]) -> str:
    return " ".join(f"{float(v):g}" for v in values)


def build_box_link_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    material_xml: str,
    with_collision: bool = True,
) -> str:
    coll_xml = ""
    if with_collision:
        coll_xml = f"""
      <collision name="{name}_collision">
        <geometry>
          <box>
            <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>
          </box>
        </geometry>
      </collision>"""
    return f"""    <link name="{name}">
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>{coll_xml}
      <visual name="{name}_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <box>
            <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>
          </box>
        </geometry>
{material_xml}
      </visual>
    </link>"""


def build_world_sdf(
    world_name: str,
    cfg: dict,
    bays: Sequence[Tuple[str, float, float]],
    origin_shift_xy: Tuple[float, float],
    origin_lon_deg: float,
    origin_lat_deg: float,
    summary_comment: str,
    embed_standalone_plugins: bool = False,
    wind_speed_override: Tuple[float, float, float] | None = None,
) -> str:
    """Assemble the complete SDF 1.9 world string."""
    px4 = cfg["px4_contract"]
    phys = px4["physics"]
    sph = px4["spherical_coordinates"]
    light = cfg["lighting"]
    field = cfg["field"]
    crops = cfg["crops"]
    overlays = cfg["overlays"]
    wind = cfg["wind"]

    ox, oy = origin_shift_xy
    flen = float(field["length_along_row_m"])
    fwid = float(field["width_across_row_m"])
    paddy_z = float(field["paddy_surface_z_m"])
    road_z = float(field["road_surface_z_m"])
    outer_w = float(field["outer_bund"]["width_m"])
    outer_h = float(field["outer_bund"]["height_m"])
    road_w = float(field["concrete_road"]["width_m"])
    road_t = float(field["concrete_road"]["thickness_m"])
    ground_sx, ground_sy = field["outer_ground_size_m"]

    asset_uri = "model://mission02_paddy_assets"

    # Materials
    paddy_mat = f"""        <material>
          <ambient>0.75 0.78 0.72 1</ambient>
          <diffuse>0.85 0.88 0.82 1</diffuse>
          <specular>0.22 0.24 0.22 1</specular>
          <pbr>
            <metal>
              <albedo_map>{asset_uri}/materials/textures/paddy_water_mud.png</albedo_map>
              <roughness>0.38</roughness>
              <metalness>0.05</metalness>
            </metal>
          </pbr>
        </material>"""

    bund_mat = f"""        <material>
          <ambient>0.75 0.70 0.60 1</ambient>
          <diffuse>0.85 0.80 0.70 1</diffuse>
          <specular>0.04 0.04 0.04 1</specular>
          <pbr>
            <metal>
              <albedo_map>{asset_uri}/materials/textures/bund_soil_grass.png</albedo_map>
              <roughness>0.92</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>"""

    road_mat = f"""        <material>
          <ambient>0.78 0.78 0.76 1</ambient>
          <diffuse>0.86 0.86 0.84 1</diffuse>
          <specular>0.06 0.06 0.06 1</specular>
          <pbr>
            <metal>
              <albedo_map>{asset_uri}/materials/textures/concrete_road.png</albedo_map>
              <roughness>0.85</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>"""

    # Paddy bay visual links (tiled UV quad at z = paddy_z + 0.002 to avoid z-fighting with ground plane)
    bay_links: List[str] = []
    for bay_name, bx0, bx1 in bays:
        cx = 0.5 * (bx0 + bx1)
        cy = 0.5 * fwid
        bay_links.append(
            f"""    <link name="{bay_name}_surface">
      <pose>{cx:.4f} {cy:.4f} {paddy_z + 0.002:.4f} 0 0 0</pose>
      <visual name="{bay_name}_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>{asset_uri}/meshes/{bay_name}_ground.obj</uri>
          </mesh>
        </geometry>
{paddy_mat}
      </visual>
    </link>"""
        )

    # 3 internal vertical bunds (with collision; NOT missing points!)
    bund_links: List[str] = []
    for bund in field["internal_bunds"]:
        bname = bund["name"]
        bx = float(bund["center_xf_m"])
        bw = float(bund["width_m"])
        bh = float(bund["height_m"])
        bund_links.append(
            build_box_link_xml(
                bname,
                bx,
                0.5 * fwid,
                paddy_z + 0.5 * bh,
                bw,
                fwid,
                bh,
                bund_mat,
                with_collision=True,
            )
        )

    # 4 outer perimeter bunds surrounding [0, flen] x [0, fwid]
    bund_links.extend([
        build_box_link_xml(
            "outer_bund_west",
            -0.5 * outer_w,
            0.5 * fwid,
            paddy_z + 0.5 * outer_h,
            outer_w,
            fwid + 2.0 * outer_w,
            outer_h,
            bund_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "outer_bund_east",
            flen + 0.5 * outer_w,
            0.5 * fwid,
            paddy_z + 0.5 * outer_h,
            outer_w,
            fwid + 2.0 * outer_w,
            outer_h,
            bund_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "outer_bund_south",
            0.5 * flen,
            -0.5 * outer_w,
            paddy_z + 0.5 * outer_h,
            flen,
            outer_w,
            outer_h,
            bund_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "outer_bund_north",
            0.5 * flen,
            fwid + 0.5 * outer_w,
            paddy_z + 0.5 * outer_h,
            flen,
            outer_w,
            outer_h,
            bund_mat,
            with_collision=True,
        ),
    ])

    # Concrete roads outside the outer perimeter bund (top surface flush at road_z = 0.0 m)
    road_cz = road_z - 0.5 * road_t + 0.002
    total_x_span = flen + 2.0 * (outer_w + road_w)
    total_y_span = fwid + 2.0 * (outer_w + road_w)
    road_links = [
        build_box_link_xml(
            "concrete_road_west",
            -(outer_w + 0.5 * road_w),
            0.5 * fwid,
            road_cz,
            road_w,
            total_y_span,
            road_t,
            road_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "concrete_road_east",
            flen + outer_w + 0.5 * road_w,
            0.5 * fwid,
            road_cz,
            road_w,
            total_y_span,
            road_t,
            road_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "concrete_road_south",
            0.5 * flen,
            -(outer_w + 0.5 * road_w),
            road_cz,
            total_x_span,
            road_w,
            road_t,
            road_mat,
            with_collision=True,
        ),
        build_box_link_xml(
            "concrete_road_north",
            0.5 * flen,
            fwid + outer_w + 0.5 * road_w,
            road_cz,
            total_x_span,
            road_w,
            road_t,
            road_mat,
            with_collision=True,
        ),
    ]

    # Batched rice seedlings model (4 visual links, zero collision, zero shadows)
    rice_model_xml = ""
    if crops.get("enabled", True):
        rice_links = []
        for bay_name, _, _ in bays:
            rice_links.append(
                f"""      <visual name="{bay_name}_rice_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>{asset_uri}/meshes/{bay_name}_rice.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.20 0.50 0.16 1</ambient>
          <diffuse>0.24 0.58 0.18 1</diffuse>
          <specular>0.05 0.08 0.04 1</specular>
        </material>
      </visual>"""
            )
        rice_model_xml = f"""
    <model name="rice_seedlings">
      <static>true</static>
      <pose>{-ox:.4f} {-oy:.4f} 0 0 0 0</pose>
      <link name="seedlings_link">
{chr(10).join(rice_links)}
      </link>
    </model>"""

    # Optional overlay: true missing targets (excluding the 3 bund strips!)
    missing_model_xml = ""
    if overlays.get("show_missing_markers", True):
        missing_model_xml = f"""
    <model name="missing_target_markers">
      <static>true</static>
      <pose>{-ox:.4f} {-oy:.4f} 0 0 0 0</pose>
      <link name="markers_link">
        <visual name="missing_targets_visual">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <mesh>
              <uri>{asset_uri}/meshes/missing_targets.obj</uri>
            </mesh>
          </geometry>
          <material>
            <ambient>0.92 0.24 0.10 1</ambient>
            <diffuse>0.95 0.28 0.12 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>"""

    # Optional overlay: Z1-Z5 boundaries + concrete road depot pads
    zone_model_xml = ""
    if overlays.get("show_zone_boundaries", True):
        zone_model_xml = f"""
    <model name="zone_and_depot_overlays">
      <static>true</static>
      <pose>{-ox:.4f} {-oy:.4f} 0 0 0 0</pose>
      <link name="overlays_link">
        <visual name="zones_visual">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <mesh>
              <uri>{asset_uri}/meshes/zone_overlays.obj</uri>
            </mesh>
          </geometry>
          <material>
            <ambient>0.96 0.80 0.14 1</ambient>
            <diffuse>0.98 0.84 0.16 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>"""

    wind_enabled = bool(wind.get("enabled", False)) or (wind_speed_override is not None)
    wind_vel = wind_speed_override if wind_speed_override is not None else tuple(wind["linear_velocity_enu_mps"])

    # In Gazebo Sim, adding ANY <plugin> inside <world> overrides GZ_SIM_SERVER_CONFIG_PATH.
    # Therefore, whenever standalone plugins OR wind effects are embedded in the world,
    # we include the complete PX4-compatible core + sensor system plugin stack.
    plugins_xml = ""
    if embed_standalone_plugins or wind_enabled:
        plugins_xml += """
    <!-- Full Gazebo Sim + PX4 sensor system plugins (required whenever world embeds any plugin) -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer">
      <use_units_gauss>false</use_units_gauss>
      <use_earth_frame_ned>false</use_earth_frame_ned>
    </plugin>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>"""

    wind_xml = ""
    if wind_enabled:
        wind_xml = f"""
    <wind>
      <linear_velocity>{format_vec(wind_vel)}</linear_velocity>
    </wind>
    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>{float(wind['force_approximation_scaling_factor']):g}</force_approximation_scaling_factor>
      <horizontal>
        <magnitude>
          <time_for_rise>5.0</time_for_rise>
          <sin>
            <amplitude_percent>{float(wind['gust_amplitude_percent']):g}</amplitude_percent>
            <period>{float(wind['gust_period_s']):g}</period>
          </sin>
          <noise type="gaussian">
            <mean>0.0</mean>
            <stddev>{float(wind['noise_stddev_mps']):g}</stddev>
          </noise>
        </magnitude>
      </horizontal>
    </plugin>"""

    ov = light["overhead_light"]
    ground_cx = 0.5 * flen - ox
    ground_cy = 0.5 * fwid - oy

    sdf = f"""<?xml version="1.0" encoding="UTF-8"?>
<!--
{summary_comment}
-->
<sdf version="{px4['sdf_version']}">
  <world name="{world_name}">
    <physics type="{phys['type']}">
      <max_step_size>{float(phys['max_step_size']):g}</max_step_size>
      <real_time_factor>{float(phys['real_time_factor']):g}</real_time_factor>
      <real_time_update_rate>{int(phys['real_time_update_rate'])}</real_time_update_rate>
    </physics>

    <gravity>{format_vec(px4['gravity'])}</gravity>
    <magnetic_field>{format_vec(px4['magnetic_field'])}</magnetic_field>
    <atmosphere type="{px4['atmosphere_type']}"/>

    <spherical_coordinates>
      <surface_model>{sph['surface_model']}</surface_model>
      <world_frame_orientation>{sph['world_frame_orientation']}</world_frame_orientation>
      <latitude_deg>{origin_lat_deg:.8f}</latitude_deg>
      <longitude_deg>{origin_lon_deg:.8f}</longitude_deg>
      <elevation>{float(sph['elevation_m']):g}</elevation>
      <heading_deg>{float(sph.get('sdf_heading_deg', 0.0)):.4f}</heading_deg>
    </spherical_coordinates>

    <!-- Uniform shadowless scene lighting (sunlight angle/shadows intentionally disabled for replanting-only sim) -->
    <scene>
      <grid>{"true" if light["show_grid"] else "false"}</grid>
      <ambient>{format_vec(light['scene_ambient'])}</ambient>
      <background>{format_vec(light['scene_background'])}</background>
      <shadows>{"true" if light["cast_shadows"] else "false"}</shadows>
    </scene>

    <light name="uniform_overhead_light" type="directional">
      <pose>{ground_cx:.2f} {ground_cy:.2f} 120 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>{float(ov['intensity']):g}</intensity>
      <direction>{format_vec(ov['direction'])}</direction>
      <diffuse>{format_vec(ov['diffuse'])}</diffuse>
      <specular>{format_vec(ov['specular'])}</specular>
      <attenuation>
        <range>1000</range>
        <constant>1.0</constant>
        <linear>0.0</linear>
        <quadratic>0.0</quadratic>
      </attenuation>
    </light>{plugins_xml}{wind_xml}

    <!-- Base outer terrain plane providing continuous z=0 collision safety -->
    <model name="outer_terrain_plane">
      <static>true</static>
      <pose>{ground_cx:.4f} {ground_cy:.4f} {paddy_z:.4f} 0 0 0</pose>
      <link name="ground_link">
        <collision name="ground_collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{float(ground_sx):g} {float(ground_sy):g}</size>
            </plane>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>1.0</mu>
                <mu2>1.0</mu2>
              </ode>
            </friction>
          </surface>
        </collision>
        <visual name="ground_visual">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>{float(ground_sx):g} {float(ground_sy):g}</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.42 0.48 0.34 1</ambient>
            <diffuse>0.46 0.52 0.37 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Mission 02 four-bay paddy field, 3 raised internal bunds, outer bunds, and concrete farm roads -->
    <model name="mission02_paddy_structure">
      <static>true</static>
      <pose>{-ox:.4f} {-oy:.4f} 0 0 0 0</pose>
{chr(10).join(bay_links)}
{chr(10).join(bund_links)}
{chr(10).join(road_links)}
    </model>{rice_model_xml}{missing_model_xml}{zone_model_xml}
  </world>
</sdf>
"""
    return sdf


def find_workspace_root(start: Path) -> Path:
    for parent in [start, *start.parents]:
        if (parent / "experiments" / "mission_02").is_dir():
            return parent
    raise FileNotFoundError(
        "Cannot locate workspace root containing experiments/mission_02"
    )


def main() -> None:
    script_path = Path(__file__).resolve()
    pkg_root = script_path.parent.parent
    default_config = pkg_root / "config" / "mission02_world.yaml"

    parser = argparse.ArgumentParser(
        description="Generate mission_02 Gazebo Sim (gz) paddy field worlds and batched assets."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=default_config,
        help="Path to mission02_world.yaml",
    )
    parser.add_argument(
        "--workspace-root",
        type=Path,
        default=None,
        help="Path to agri_replant_ws root (auto-detected by default)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=pkg_root / "world",
        help="Directory to write generated .sdf world files",
    )
    parser.add_argument(
        "--models-dir",
        type=Path,
        default=pkg_root / "models",
        help="Directory to write generated local Gazebo model assets",
    )
    parser.add_argument(
        "--variants",
        nargs="+",
        default=["full", "Z1"],
        choices=["full", "Z1", "Z2", "Z3", "Z4", "Z5"],
        help="World origin variants to generate (full = whole paddy origin; Z1..Z5 = zone local origin)",
    )
    parser.add_argument(
        "--standalone-plugins",
        action="store_true",
        help="Embed basic gz-sim system plugins directly in SDF (NOT recommended for PX4 server.config)",
    )
    parser.add_argument(
        "--wind-mps",
        nargs=3,
        type=float,
        default=None,
        metavar=("VE", "VN", "VU"),
        help="Optional ENU wind linear velocity override (m/s) to enable WindEffects plugin",
    )
    args = parser.parse_args()

    ws_root = (
        args.workspace_root.resolve()
        if args.workspace_root is not None
        else find_workspace_root(script_path)
    )
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))

    metadata_path = ws_root / cfg["data_sources"]["metadata_json"]
    kml_path = ws_root / cfg["data_sources"]["raw_kml"]
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))

    sph = cfg["px4_contract"]["spherical_coordinates"]
    field = cfg["field"]
    crops = cfg["crops"]
    overlays = cfg["overlays"]

    # 1. Load raw KML and filter out the 3 internal vertical bund strips
    missing_pts, kml_stats = load_and_filter_kml_points(
        kml_path=kml_path,
        base_lon_deg=float(sph["base_lon_deg"]),
        base_lat_deg=float(sph["base_lat_deg"]),
        dominant_row_angle_deg=float(sph["dominant_row_angle_deg"]),
        enu_to_field_offset_m=sph["enu_to_field_offset_m"],
        internal_bunds=field["internal_bunds"],
    )
    missing_grid = build_missing_spatial_grid(
        missing_pts, float(crops["missing_clear_radius_m"])
    )

    # 2. Compute 4 paddy bays separated by the 3 internal bunds
    flen = float(field["length_along_row_m"])
    fwid = float(field["width_across_row_m"])
    bays = compute_paddy_bays(flen, field["internal_bunds"])

    # 3. Generate shared local textures & batched meshes inside models/mission02_paddy_assets
    model_dir = args.models_dir / "mission02_paddy_assets"
    mesh_dir = model_dir / "meshes"
    tex_dir = model_dir / "materials" / "textures"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    write_asset_model_config(model_dir)
    generate_textures(tex_dir, seed=int(crops["seed"]))

    rng = np.random.default_rng(int(crops["seed"]))
    bay_plant_counts: Dict[str, int] = {}
    for bay_name, bx0, bx1 in bays:
        write_tiled_quad_obj(
            mesh_dir / f"{bay_name}_ground.obj",
            size_x=bx1 - bx0,
            size_y=fwid,
            tile_m=4.0,
        )
        if crops.get("enabled", True):
            rice_xy = generate_rice_points_for_bay(
                bay_x0=bx0,
                bay_x1=bx1,
                field_width_m=fwid,
                row_spacing_m=float(field["row_spacing_m"]),
                plant_spacing_m=float(field["plant_spacing_m"]),
                bund_margin_m=float(crops["bund_margin_m"]),
                xy_jitter_m=float(crops["xy_jitter_m"]),
                missing_grid=missing_grid,
                missing_clear_radius_m=float(crops["missing_clear_radius_m"]),
                rng=rng,
            )
            count = write_batched_rice_obj(
                out_path=mesh_dir / f"{bay_name}_rice.obj",
                centers_xy=rice_xy,
                base_z=float(field["paddy_surface_z_m"]),
                plant_height_m=float(crops["plant_height_m"]),
                plant_height_jitter_m=float(crops["plant_height_jitter_m"]),
                canopy_radius_m=float(crops["canopy_radius_m"]),
                rng=rng,
            )
            bay_plant_counts[bay_name] = count

    if overlays.get("show_missing_markers", True):
        write_batched_discs_obj(
            out_path=mesh_dir / "missing_targets.obj",
            centers_xy=missing_pts,
            z_m=float(overlays["missing_marker_z_m"]),
            radius_m=float(overlays["missing_marker_radius_m"]),
        )

    if overlays.get("show_zone_boundaries", True):
        write_zone_overlays_obj(
            out_path=mesh_dir / "zone_overlays.obj",
            zones=metadata["zones"],
            z_m=float(overlays["zone_border_z_m"]),
            border_width_m=float(overlays["zone_border_width_m"]),
            pad_size_m=float(field["concrete_road"]["depot_pad_size_m"]),
        )

    # 4. Generate requested world SDF variants
    zones_by_id = {z["id"]: z for z in metadata["zones"]}
    args.output_dir.mkdir(parents=True, exist_ok=True)
    total_plants = sum(bay_plant_counts.values())

    for variant in args.variants:
        if variant == "full":
            world_name = "mission02_paddy"
            ox, oy = 0.0, 0.0
            origin_desc = "Whole mission_02 field origin (field_xf=0.0, field_yf=0.0)"
        else:
            zone = zones_by_id[variant]
            world_name = f"mission02_{variant.lower()}"
            ox = float(zone["field_xf_m"][0])
            oy = float(zone["field_yf_m"][0])
            origin_desc = (
                f"Zone {variant} ({zone['bay']} - {zone['name']}) local origin "
                f"(field_xf={ox:.1f}, field_yf={oy:.1f}); "
                f"sim_depot_local=({zone['sim_depot_local_xy_m'][0]:.2f}, "
                f"{zone['sim_depot_local_xy_m'][1]:.2f})"
            )

        origin_lon, origin_lat = field_to_wgs84(
            xf_m=ox,
            yf_m=oy,
            base_lon_deg=float(sph["base_lon_deg"]),
            base_lat_deg=float(sph["base_lat_deg"]),
            dominant_row_angle_deg=float(sph["dominant_row_angle_deg"]),
            enu_to_field_offset_m=sph["enu_to_field_offset_m"],
        )

        summary_comment = "\n".join([
            f"  Generated by agri_replant_sim/generate_mission02_world.py",
            f"  Variant: {variant} -> {origin_desc}",
            f"  Field size: {flen:.1f} m x {fwid:.1f} m (row_spacing={field['row_spacing_m']} m, plant_spacing={field['plant_spacing_m']} m)",
            f"  3 internal vertical bund strips modeled as raised bunds (NOT missing points):",
            f"    filtered KML points = {kml_stats['filtered_bund_points']} / {kml_stats['total_kml_points']}, kept true missing targets = {kml_stats['kept_missing_points']}",
            f"  Batched rice seedlings across 4 bays: {total_plants} ({bay_plant_counts})",
            f"  Lighting: shadowless uniform overhead light (sunlight angle disabled)",
        ])

        sdf_text = build_world_sdf(
            world_name=world_name,
            cfg=cfg,
            bays=bays,
            origin_shift_xy=(ox, oy),
            origin_lon_deg=origin_lon,
            origin_lat_deg=origin_lat,
            summary_comment=summary_comment,
            embed_standalone_plugins=args.standalone_plugins,
            wind_speed_override=tuple(args.wind_mps) if args.wind_mps is not None else None,
        )
        out_sdf = args.output_dir / f"{world_name}.sdf"
        out_sdf.write_text(sdf_text, encoding="utf-8")
        print(f"[OK] Wrote {out_sdf} (origin WGS-84: lat={origin_lat:.8f}, lon={origin_lon:.8f})")

    print(
        f"[SUMMARY] KML total={kml_stats['total_kml_points']}, "
        f"bund_filtered={kml_stats['filtered_bund_points']} "
        f"({kml_stats['filtered_internal_bund_1']}/"
        f"{kml_stats['filtered_internal_bund_2']}/"
        f"{kml_stats['filtered_internal_bund_3']}), "
        f"kept_missing={kml_stats['kept_missing_points']}, "
        f"batched_rice_plants={total_plants} {bay_plant_counts}"
    )


if __name__ == "__main__":
    main()

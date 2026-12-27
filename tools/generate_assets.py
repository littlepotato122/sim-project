#!/usr/bin/env python3
"""
Deterministic generator for Phase 1 local micro-scenario assets:
  1. Valid glTF 2.0 binary (.glb) models in data/models/:
       - uav_quadrotor.glb
       - micro_missile.glb
       - radar_truck.glb
       - defense_station.glb
  2. Two local high-resolution micro-scenario maps in data/maps/:
       - mountain_valley (DEM float32 + LandCover uint8 + ortho PNG + textured terrain GLB + meta JSON)
       - urban_campus    (DEM float32 + LandCover uint8 + buildings JSON + ortho PNG + terrain GLB + meta JSON)
  3. Default catalog (data/catalog/default_catalog.json)
  4. Two showcase scenarios (data/scenarios/)

All geometry uses ENU (+X East, +Y North, +Z Up) mapped cleanly to glTF Y-up (+X East, +Y Up, -Z North)
so Cesium's Transforms.eastNorthUpToFixedFrame(originEcef) places terrain with ZERO millimeter mismatch.
"""
import json
import math
import os
import struct
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data"
MODELS_DIR = DATA / "models"
MAPS_DIR = DATA / "maps"
CATALOG_DIR = DATA / "catalog"
SCENARIOS_DIR = DATA / "scenarios"

for d in (MODELS_DIR, MAPS_DIR, CATALOG_DIR, SCENARIOS_DIR):
    d.mkdir(parents=True, exist_ok=True)


# ---------------------------------------------------------------------------
# Pure-stdlib PNG writer (RGB 8-bit) so we don't depend on Pillow
# ---------------------------------------------------------------------------
def write_png_rgb(path: Path, width: int, height: int, rgb_bytes: bytes):
    def chunk(ctype: bytes, data: bytes) -> bytes:
        c = ctype + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)

    raw_rows = bytearray()
    stride = width * 3
    for y in range(height):
        raw_rows.append(0)  # filter type 0
        raw_rows.extend(rgb_bytes[y * stride:(y + 1) * stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


# ---------------------------------------------------------------------------
# Minimal valid glTF 2.0 (.glb) builder supporting multiple PBR primitives
# and optional embedded PNG baseColorTexture
# ---------------------------------------------------------------------------
class GlbBuilder:
    def __init__(self):
        self.bin_buf = bytearray()
        self.buffer_views = []
        self.accessors = []
        self.materials = []
        self.textures = []
        self.images = []
        self.meshes = []
        self.nodes = []

    def _pad4(self):
        rem = len(self.bin_buf) % 4
        if rem:
            self.bin_buf.extend(b"\x00" * (4 - rem))

    def _add_buffer_view(self, data: bytes, target=None) -> int:
        self._pad4()
        offset = len(self.bin_buf)
        self.bin_buf.extend(data)
        bv = {"buffer": 0, "byteOffset": offset, "byteLength": len(data)}
        if target is not None:
            bv["target"] = target
        self.buffer_views.append(bv)
        return len(self.buffer_views) - 1

    def add_material(self, name: str, rgba, metallic=0.2, roughness=0.65, emissive=None, png_bytes: bytes = None) -> int:
        pbr = {
            "baseColorFactor": list(rgba),
            "metallicFactor": metallic,
            "roughnessFactor": roughness,
        }
        if png_bytes is not None:
            bv = self._add_buffer_view(png_bytes)
            img_idx = len(self.images)
            self.images.append({"bufferView": bv, "mimeType": "image/png"})
            tex_idx = len(self.textures)
            self.textures.append({"source": img_idx})
            pbr["baseColorTexture"] = {"index": tex_idx}
        mat = {"name": name, "pbrMetallicRoughness": pbr, "doubleSided": True}
        if emissive is not None:
            mat["emissiveFactor"] = list(emissive)
        self.materials.append(mat)
        return len(self.materials) - 1

    def add_mesh(self, name: str, positions, normals, indices, material_idx: int, uvs=None, rotate_x_to_z_fwd: bool = True) -> int:
        if rotate_x_to_z_fwd:
            # Determinant +1 rotation: (+X fwd, +Y up, +Z right) -> (+X left, +Y up, +Z fwd)
            positions = [(-p[2], p[1], p[0]) for p in positions]
            normals = [(-n[2], n[1], n[0]) for n in normals]
        pos_data = bytearray()
        xs, ys, zs = [], [], []
        for p in positions:
            pos_data.extend(struct.pack("<3f", p[0], p[1], p[2]))
            xs.append(p[0]); ys.append(p[1]); zs.append(p[2])
        pos_bv = self._add_buffer_view(bytes(pos_data), 34962)
        pos_acc = len(self.accessors)
        self.accessors.append({
            "bufferView": pos_bv, "componentType": 5126, "count": len(positions),
            "type": "VEC3",
            "min": [min(xs), min(ys), min(zs)],
            "max": [max(xs), max(ys), max(zs)],
        })

        nrm_data = bytearray()
        for n in normals:
            nrm_data.extend(struct.pack("<3f", n[0], n[1], n[2]))
        nrm_bv = self._add_buffer_view(bytes(nrm_data), 34962)
        nrm_acc = len(self.accessors)
        self.accessors.append({
            "bufferView": nrm_bv, "componentType": 5126, "count": len(normals), "type": "VEC3",
        })

        idx_data = bytearray()
        for idx in indices:
            idx_data.extend(struct.pack("<I", idx))
        idx_bv = self._add_buffer_view(bytes(idx_data), 34963)
        idx_acc = len(self.accessors)
        self.accessors.append({
            "bufferView": idx_bv, "componentType": 5125, "count": len(indices), "type": "SCALAR",
        })

        attrs = {"POSITION": pos_acc, "NORMAL": nrm_acc}
        if uvs is not None:
            uv_data = bytearray()
            for u in uvs:
                uv_data.extend(struct.pack("<2f", u[0], u[1]))
            uv_bv = self._add_buffer_view(bytes(uv_data), 34962)
            uv_acc = len(self.accessors)
            self.accessors.append({
                "bufferView": uv_bv, "componentType": 5126, "count": len(uvs), "type": "VEC2",
            })
            attrs["TEXCOORD_0"] = uv_acc

        mesh_idx = len(self.meshes)
        self.meshes.append({
            "name": name,
            "primitives": [{
                "attributes": attrs,
                "indices": idx_acc,
                "material": material_idx,
            }]
        })
        self.nodes.append({"name": name, "mesh": mesh_idx})
        return mesh_idx

    def save(self, path: Path):
        self._pad4()
        gltf = {
            "asset": {"version": "2.0", "generator": "cuas-sim-platform-asset-gen"},
            "scene": 0,
            "scenes": [{"nodes": list(range(len(self.nodes)))}],
            "nodes": self.nodes,
            "meshes": self.meshes,
            "materials": self.materials,
            "accessors": self.accessors,
            "bufferViews": self.buffer_views,
            "buffers": [{"byteLength": len(self.bin_buf)}],
        }
        if self.textures:
            gltf["textures"] = self.textures
        if self.images:
            gltf["images"] = self.images

        json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
        json_pad = (4 - (len(json_bytes) % 4)) % 4
        json_bytes += b" " * json_pad

        total_len = 12 + 8 + len(json_bytes) + 8 + len(self.bin_buf)
        header = struct.pack("<III", 0x46546C67, 2, total_len)
        json_chunk = struct.pack("<II", len(json_bytes), 0x4E4F534A) + json_bytes
        bin_chunk = struct.pack("<II", len(self.bin_buf), 0x004E4942) + bytes(self.bin_buf)
        path.write_bytes(header + json_chunk + bin_chunk)


# ---------------------------------------------------------------------------
# Geometry primitives in glTF Y-up convention (+X forward, +Y up, -Z left)
# (Wait: Cesium glTF uses +X forward or +Z depending on model; we keep +X forward,
#  +Y up, +Z right — matching heading_offset_deg = 0 cleanly!)
# ---------------------------------------------------------------------------
def box_geom(cx, cy, cz, sx, sy, sz, rot_y_rad=0.0):
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    c, s = math.cos(rot_y_rad), math.sin(rot_y_rad)
    faces = [
        # (normal, 4 corners)
        ((1, 0, 0),  [(hx, -hy, -hz), (hx, -hy, hz), (hx, hy, hz), (hx, hy, -hz)]),
        ((-1, 0, 0), [(-hx, -hy, hz), (-hx, -hy, -hz), (-hx, hy, -hz), (-hx, hy, hz)]),
        ((0, 1, 0),  [(-hx, hy, -hz), (-hx, hy, hz), (hx, hy, hz), (hx, hy, -hz)]),
        ((0, -1, 0), [(-hx, -hy, hz), (-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz)]),
        ((0, 0, 1),  [(-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)]),
        ((0, 0, -1), [(hx, -hy, -hz), (-hx, -hy, -hz), (-hx, hy, -hz), (hx, hy, -hz)]),
    ]
    pos, nrm, idx = [], [], []
    base = 0
    for fn, corners in faces:
        rn = (fn[0] * c + fn[2] * s, fn[1], -fn[0] * s + fn[2] * c)
        for p in corners:
            rx = p[0] * c + p[2] * s + cx
            ry = p[1] + cy
            rz = -p[0] * s + p[2] * c + cz
            pos.append((rx, ry, rz))
            nrm.append(rn)
        idx.extend([base, base + 1, base + 2, base, base + 2, base + 3])
        base += 4
    return pos, nrm, idx


def cylinder_geom(cx, cy, cz, r_bot, r_top, length, axis="y", segs=20):
    pos, nrm, idx = [], [], []
    half = length * 0.5

    def to_world(u, v, w):
        if axis == "x":
            return (cx + w, cy + v, cz + u)
        if axis == "z":
            return (cx + u, cy + v, cz + w)
        return (cx + u, cy + w, cz + v)

    def n_world(u, v, w):
        l = math.sqrt(u * u + v * v + w * w) or 1.0
        if axis == "x":
            return (w / l, v / l, u / l)
        if axis == "z":
            return (u / l, v / l, w / l)
        return (u / l, w / l, v / l)

    # Side strip
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        slope = (r_bot - r_top) / max(length, 1e-4)
        base = len(pos)
        pos.extend([
            to_world(r_bot * c0, r_bot * s0, -half),
            to_world(r_bot * c1, r_bot * s1, -half),
            to_world(r_top * c1, r_top * s1, half),
            to_world(r_top * c0, r_top * s0, half),
        ])
        nrm.extend([
            n_world(c0, s0, slope),
            n_world(c1, s1, slope),
            n_world(c1, s1, slope),
            n_world(c0, s0, slope),
        ])
        idx.extend([base, base + 1, base + 2, base, base + 2, base + 3])

    # Caps
    if r_bot > 1e-4:
        center = len(pos)
        pos.append(to_world(0, 0, -half))
        nrm.append(n_world(0, 0, -1))
        ring = len(pos)
        for i in range(segs):
            a = 2.0 * math.pi * i / segs
            pos.append(to_world(r_bot * math.cos(a), r_bot * math.sin(a), -half))
            nrm.append(n_world(0, 0, -1))
        for i in range(segs):
            idx.extend([center, ring + (i + 1) % segs, ring + i])
    if r_top > 1e-4:
        center = len(pos)
        pos.append(to_world(0, 0, half))
        nrm.append(n_world(0, 0, 1))
        ring = len(pos)
        for i in range(segs):
            a = 2.0 * math.pi * i / segs
            pos.append(to_world(r_top * math.cos(a), r_top * math.sin(a), half))
            nrm.append(n_world(0, 0, 1))
        for i in range(segs):
            idx.extend([center, ring + i, ring + (i + 1) % segs])
    return pos, nrm, idx


def build_uav_quadrotor_glb(path: Path):
    g = GlbBuilder()
    m_dark = g.add_material("carbon", [0.14, 0.17, 0.22, 1.0], metallic=0.35, roughness=0.45)
    m_body = g.add_material("shell", [0.28, 0.34, 0.42, 1.0], metallic=0.4, roughness=0.4)
    m_batt = g.add_material("battery", [0.96, 0.45, 0.08, 1.0], metallic=0.1, roughness=0.5)
    m_rotor = g.add_material("rotor_disc", [0.85, 0.90, 0.95, 0.55], metallic=0.2, roughness=0.3)
    m_led = g.add_material("front_led", [0.95, 0.15, 0.25, 1.0], emissive=[0.9, 0.1, 0.2])

    p, n, i = box_geom(0, 0, 0, 0.65, 0.20, 0.42)
    g.add_mesh("body", p, n, i, m_body)
    p, n, i = box_geom(-0.04, 0.14, 0, 0.34, 0.13, 0.26)
    g.add_mesh("battery", p, n, i, m_batt)
    p, n, i = box_geom(0.35, -0.05, 0, 0.16, 0.12, 0.16)
    g.add_mesh("gimbal", p, n, i, m_dark)
    p, n, i = box_geom(0.36, 0.03, 0, 0.08, 0.05, 0.26)
    g.add_mesh("front_led", p, n, i, m_led)

    # 4 diagonal arms & motors & rotors
    for idx_a, (ax, az) in enumerate([(0.55, 0.55), (0.55, -0.55), (-0.55, 0.55), (-0.55, -0.55)]):
        yaw = math.atan2(az, ax)
        p, n, i = box_geom(ax * 0.5, 0.02, az * 0.5, 0.80, 0.06, 0.06, rot_y_rad=-yaw)
        g.add_mesh(f"arm_{idx_a}", p, n, i, m_dark)
        p, n, i = cylinder_geom(ax, 0.08, az, 0.08, 0.08, 0.10, "y", 14)
        g.add_mesh(f"motor_{idx_a}", p, n, i, m_dark)
        p, n, i = cylinder_geom(ax, 0.15, az, 0.34, 0.34, 0.02, "y", 20)
        g.add_mesh(f"rotor_{idx_a}", p, n, i, m_rotor)

    g.save(path)


def build_micro_missile_glb(path: Path):
    g = GlbBuilder()
    m_white = g.add_material("fuselage", [0.94, 0.96, 0.98, 1.0], metallic=0.25, roughness=0.35)
    m_red = g.add_material("nose", [0.92, 0.20, 0.16, 1.0], metallic=0.2, roughness=0.35)
    m_fin = g.add_material("fins", [0.22, 0.25, 0.30, 1.0], metallic=0.5, roughness=0.4)
    m_glow = g.add_material("nozzle_glow", [1.0, 0.65, 0.12, 1.0], emissive=[1.0, 0.55, 0.05])

    # Main cylinder along +X forward
    p, n, i = cylinder_geom(0.0, 0.0, 0.0, 0.075, 0.075, 1.35, "x", 18)
    g.add_mesh("body", p, n, i, m_white)
    # Conical nose along +X
    p, n, i = cylinder_geom(0.84, 0.0, 0.0, 0.075, 0.005, 0.34, "x", 18)
    g.add_mesh("nose", p, n, i, m_red)
    # Glowing tail plume nozzle
    p, n, i = cylinder_geom(-0.75, 0.0, 0.0, 0.03, 0.065, 0.18, "x", 14)
    g.add_mesh("nozzle", p, n, i, m_glow)
    # 4 cruciform tail fins
    p, n, i = box_geom(-0.56, 0.0, 0.0, 0.26, 0.44, 0.025)
    g.add_mesh("fins_v", p, n, i, m_fin)
    p, n, i = box_geom(-0.56, 0.0, 0.0, 0.26, 0.025, 0.44)
    g.add_mesh("fins_h", p, n, i, m_fin)
    # 4 forward canards
    p, n, i = box_geom(0.42, 0.0, 0.0, 0.14, 0.24, 0.02)
    g.add_mesh("canards_v", p, n, i, m_red)
    p, n, i = box_geom(0.42, 0.0, 0.0, 0.14, 0.02, 0.24)
    g.add_mesh("canards_h", p, n, i, m_red)

    g.save(path)


def build_radar_truck_glb(path: Path):
    g = GlbBuilder()
    m_olive = g.add_material("armor", [0.27, 0.35, 0.24, 1.0], metallic=0.25, roughness=0.7)
    m_dark = g.add_material("chassis", [0.12, 0.13, 0.15, 1.0], metallic=0.3, roughness=0.8)
    m_glass = g.add_material("glass", [0.16, 0.38, 0.56, 1.0], metallic=0.7, roughness=0.15)
    m_radar = g.add_material("radar_panel", [0.76, 0.82, 0.86, 1.0], metallic=0.45, roughness=0.35)
    m_pod = g.add_material("missile_pod", [0.36, 0.42, 0.30, 1.0], metallic=0.35, roughness=0.55)

    # Hull & cab (+X forward)
    p, n, i = box_geom(0.0, 1.15, 0.0, 6.4, 0.75, 2.45)
    g.add_mesh("chassis", p, n, i, m_dark)
    p, n, i = box_geom(2.05, 2.05, 0.0, 2.0, 1.55, 2.38)
    g.add_mesh("cab", p, n, i, m_olive)
    p, n, i = box_geom(3.06, 2.25, 0.0, 0.08, 0.65, 2.0)
    g.add_mesh("windshield", p, n, i, m_glass)
    p, n, i = box_geom(-1.05, 2.15, 0.0, 3.9, 1.55, 2.42)
    g.add_mesh("shelter", p, n, i, m_olive)

    # 6 wheels
    for idx_w, (wx, wz) in enumerate([
        (2.0, 1.22), (2.0, -1.22), (-0.4, 1.22), (-0.4, -1.22), (-2.1, 1.22), (-2.1, -1.22)
    ]):
        p, n, i = cylinder_geom(wx, 0.58, wz, 0.56, 0.56, 0.42, "z", 16)
        g.add_mesh(f"wheel_{idx_w}", p, n, i, m_dark)

    # Roof radar mast & angled panel
    p, n, i = cylinder_geom(-1.6, 3.45, 0.0, 0.22, 0.18, 1.15, "y", 14)
    g.add_mesh("mast", p, n, i, m_dark)
    p, n, i = box_geom(-1.6, 4.15, 0.0, 0.22, 0.95, 1.75)
    g.add_mesh("radar_array", p, n, i, m_radar)

    # Missile launch pod + EO turret
    p, n, i = box_geom(-0.1, 3.4, 0.68, 1.65, 0.62, 0.62)
    g.add_mesh("missile_pod", p, n, i, m_pod)
    p, n, i = cylinder_geom(0.15, 3.3, -0.65, 0.28, 0.28, 0.55, "y", 14)
    g.add_mesh("eo_turret", p, n, i, m_radar)

    g.save(path)


def build_defense_station_glb(path: Path):
    g = GlbBuilder()
    m_base = g.add_material("concrete", [0.42, 0.46, 0.52, 1.0], metallic=0.1, roughness=0.85)
    m_steel = g.add_material("steel", [0.22, 0.27, 0.34, 1.0], metallic=0.65, roughness=0.35)
    m_white = g.add_material("radome", [0.85, 0.89, 0.94, 1.0], metallic=0.2, roughness=0.3)
    m_lens = g.add_material("laser_lens", [0.06, 0.72, 0.88, 1.0], emissive=[0.04, 0.55, 0.75])

    p, n, i = box_geom(0, 0.9, 0, 3.6, 1.8, 3.6)
    g.add_mesh("pedestal", p, n, i, m_base)
    p, n, i = cylinder_geom(0, 2.45, 0, 1.1, 0.95, 1.3, "y", 18)
    g.add_mesh("turret_base", p, n, i, m_steel)
    p, n, i = box_geom(-0.6, 3.4, 0, 0.26, 1.1, 1.85)
    g.add_mesh("radar_panel", p, n, i, m_white)
    # HEL Laser director barrel + blue aperture
    p, n, i = cylinder_geom(0.65, 3.25, 0.35, 0.28, 0.24, 1.55, "x", 18)
    g.add_mesh("laser_barrel", p, n, i, m_steel)
    p, n, i = cylinder_geom(1.44, 3.25, 0.35, 0.22, 0.22, 0.06, "x", 18)
    g.add_mesh("laser_aperture", p, n, i, m_lens)
    # EO/IR gimbal head
    p, n, i = cylinder_geom(0.45, 3.25, -0.48, 0.24, 0.24, 0.55, "y", 16)
    g.add_mesh("eo_head", p, n, i, m_white)

    g.save(path)


# ---------------------------------------------------------------------------
# Terrain GLB builder directly from exact DEM grid heights (zero mismatch!)
# ENU (x=East, y=North, z=Up) -> glTF Y-up (gx=x, gy=z, gz=-y)
# ---------------------------------------------------------------------------
def build_terrain_glb(path: Path, origin_x, origin_y, cell_size, nx, ny, heights, ortho_png: bytes, base_offset_z=0.0):
    g = GlbBuilder()
    mat = g.add_material("terrain", [1.0, 1.0, 1.0, 1.0], metallic=0.0, roughness=0.95, png_bytes=ortho_png)

    positions, normals, uvs, indices = [], [], [], []

    def h_at(ix, iy):
        ix = max(0, min(nx - 1, ix))
        iy = max(0, min(ny - 1, iy))
        return heights[iy * nx + ix] - base_offset_z

    for iy in range(ny):
        v = 1.0 - iy / (ny - 1)  # image top=row 0 corresponds to max North (iy = ny-1)
        y_enu = origin_y + iy * cell_size
        for ix in range(nx):
            u = ix / (nx - 1)
            x_enu = origin_x + ix * cell_size
            z_enu = h_at(ix, iy)
            # Cesium M_default = Y_UP_TO_Z_UP * Z_UP_TO_X_UP maps glTF (gx, gy, gz) -> ENU (gz, gx, gy).
            # Writing (y_enu, z_enu, x_enu) (det = +1) maps cleanly to exact ENU (x_enu, y_enu, z_enu)!
            positions.append((y_enu, z_enu, x_enu))
            hx1 = h_at(ix + 1, iy)
            hx0 = h_at(ix - 1, iy)
            hy1 = h_at(ix, iy + 1)
            hy0 = h_at(ix, iy - 1)
            nx_e = -(hx1 - hx0) / (2.0 * cell_size)
            ny_e = -(hy1 - hy0) / (2.0 * cell_size)
            nz_e = 1.0
            ln = math.sqrt(nx_e * nx_e + ny_e * ny_e + nz_e * nz_e) or 1.0
            normals.append((ny_e / ln, nz_e / ln, nx_e / ln))
            uvs.append((u, v))

    for iy in range(ny - 1):
        for ix in range(nx - 1):
            a = iy * nx + ix
            b = a + 1
            c = a + nx
            d = c + 1
            indices.extend([a, b, d, a, d, c])

    g.add_mesh("terrain", positions, normals, indices, mat, uvs=uvs, rotate_x_to_z_fwd=False)
    g.save(path)


# ---------------------------------------------------------------------------
# Map 1: Alpine Mountain Valley (2 km x 2 km, 10 m DEM, winding highway)
# ---------------------------------------------------------------------------
def road_x_at_y(y_enu: float) -> float:
    return 95.0 * math.sin(y_enu / 280.0) + 35.0 * math.sin(y_enu / 120.0)


def generate_mountain_valley():
    nx, ny = 101, 101
    cell = 20.0  # 2 km x 2 km (-1000..+1000)
    origin_x, origin_y = -1000.0, -1000.0
    base_alt = 800.0

    heights = []
    land_cover = bytearray()

    def terrain_h(x, y):
        rx = road_x_at_y(y)
        dist = abs(x - rx)
        # Flat highway corridor width ~45m, rising smoothly into twin steep alpine ridges (~380m high)
        valley = 0.0
        if dist > 26.0:
            t = min(1.0, (dist - 26.0) / 520.0)
            ridge = 340.0 * (t ** 1.45)
            undul = (
                48.0 * math.sin(x * 0.008 + y * 0.005)
                + 28.0 * math.cos(x * 0.014 - y * 0.011)
                + 16.0 * math.sin(x * 0.029 + y * 0.023)
            ) * min(1.0, (dist - 26.0) / 140.0)
            valley = ridge + max(0.0, undul)
        slope_y = 0.018 * y  # gentle valley grade
        return base_alt + slope_y + valley

    for iy in range(ny):
        y = origin_y + iy * cell
        for ix in range(nx):
            x = origin_x + ix * cell
            h = terrain_h(x, y)
            heights.append(float(h))
            dist_road = abs(x - road_x_at_y(y))
            land_cover.append(0 if dist_road < 35.0 else 1)  # 0=OPEN_PLAIN, 1=MOUNTAIN_FOREST

    (MAPS_DIR / "mountain_valley_heights.f32").write_bytes(struct.pack(f"<{len(heights)}f", *heights))
    (MAPS_DIR / "mountain_valley_landcover.u8").write_bytes(bytes(land_cover))

    # Render crisp 512x512 hillshaded satellite-style ortho texture
    tw, th = 512, 512
    rgb = bytearray(tw * th * 3)
    sun = (-0.55, 0.45, 0.70)
    slen = math.sqrt(sum(c * c for c in sun))
    sun = tuple(c / slen for c in sun)

    for py in range(th):
        # py=0 is North (+1000)
        y = 1000.0 - (py / (th - 1)) * 2000.0
        rx = road_x_at_y(y)
        for px in range(tw):
            x = -1000.0 + (px / (tw - 1)) * 2000.0
            h = terrain_h(x, y)
            hx = (terrain_h(x + 8.0, y) - terrain_h(x - 8.0, y)) / 16.0
            hy = (terrain_h(x, y + 8.0) - terrain_h(x, y - 8.0)) / 16.0
            nlen = math.sqrt(hx * hx + hy * hy + 1.0)
            dot = (-hx * sun[0] - hy * sun[1] + sun[2]) / nlen
            shade = max(0.32, min(1.18, 0.35 + 0.85 * dot))

            dist_road = abs(x - rx)
            grain = math.sin(x * 0.27) * math.cos(y * 0.31) * 0.5 + math.sin((x + y) * 0.13) * 0.5

            if dist_road < 7.5:
                r, g, b = 78, 82, 86  # asphalt highway
                if dist_road < 0.85 and (int(y) % 24 < 12):
                    r, g, b = 228, 200, 90  # center dashed line
            elif dist_road < 18.0:
                r, g, b = 128, 122, 92  # gravel shoulder
            else:
                alt_rel = h - base_alt
                if alt_rel > 260.0:
                    r, g, b = 132, 130, 122  # alpine rock ridge
                elif alt_rel > 150.0:
                    r, g, b = 62 + int(grain * 10), 96 + int(grain * 12), 54 + int(grain * 8)  # pine slope
                else:
                    r, g, b = 78 + int(grain * 12), 114 + int(grain * 14), 60 + int(grain * 8)  # valley forest/meadow

            idx = (py * tw + px) * 3
            rgb[idx] = max(0, min(255, int(r * shade)))
            rgb[idx + 1] = max(0, min(255, int(g * shade)))
            rgb[idx + 2] = max(0, min(255, int(b * shade)))

    ortho_path = MAPS_DIR / "mountain_valley_ortho.png"
    write_png_rgb(ortho_path, tw, th, bytes(rgb))
    build_terrain_glb(
        MAPS_DIR / "mountain_valley_terrain.glb",
        origin_x, origin_y, cell, nx, ny, heights, ortho_path.read_bytes(), base_offset_z=0.0
    )

    meta = {
        "id": "mountain_valley",
        "name": "山区峡谷公路微场景",
        "origin_lla": {"lat_deg": 31.205, "lon_deg": 103.582, "alt_m": 0.0},
        "base_alt_m": base_alt,
        "dem": {
            "origin_x": origin_x, "origin_y": origin_y, "cell_size_m": cell,
            "nx": nx, "ny": ny,
            "heights_file": "mountain_valley_heights.f32",
            "land_cover_file": "mountain_valley_landcover.u8",
            "default_land_cover": "MOUNTAIN_FOREST",
        },
        "terrain_glb": "mountain_valley_terrain.glb",
        "ortho_png": "mountain_valley_ortho.png",
        "buildings": [],
    }
    (MAPS_DIR / "mountain_valley.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")


# ---------------------------------------------------------------------------
# Map 2: Urban Campus Keypoint with 3D Buildings (1.2 km x 1.2 km)
# ---------------------------------------------------------------------------
def generate_urban_campus():
    nx, ny = 61, 61
    cell = 20.0  # -600..+600
    origin_x, origin_y = -600.0, -600.0
    base_alt = 50.0

    heights = [float(base_alt) for _ in range(nx * ny)]
    land_cover = bytes([3] * (nx * ny))  # 3=URBAN
    (MAPS_DIR / "urban_campus_heights.f32").write_bytes(struct.pack(f"<{len(heights)}f", *heights))
    (MAPS_DIR / "urban_campus_landcover.u8").write_bytes(land_cover)

    # 12 campus buildings surrounding a central defense plaza at (0, 0)
    def rect(x, y, w, d):
        return [[x - w/2, y - d/2], [x + w/2, y - d/2], [x + w/2, y + d/2], [x - w/2, y + d/2]]

    buildings = [
        {"id": "tower_east_1", "name": "东翼科研楼A", "polygon_enu": rect(180, 90, 52, 34), "base_z": base_alt, "roof_z": base_alt + 48.0},
        {"id": "tower_east_2", "name": "东翼科研楼B", "polygon_enu": rect(270, -40, 44, 62), "base_z": base_alt, "roof_z": base_alt + 55.0},
        {"id": "hall_north",   "name": "北侧会展馆",   "polygon_enu": rect(10, 210, 88, 42), "base_z": base_alt, "roof_z": base_alt + 32.0},
        {"id": "block_ne",     "name": "东北公寓楼",   "polygon_enu": rect(220, 240, 46, 46), "base_z": base_alt, "roof_z": base_alt + 42.0},
        {"id": "block_nw",     "name": "西北办公楼",   "polygon_enu": rect(-210, 175, 58, 38), "base_z": base_alt, "roof_z": base_alt + 38.0},
        {"id": "block_west",   "name": "西侧实验中心", "polygon_enu": rect(-250, -30, 50, 68), "base_z": base_alt, "roof_z": base_alt + 34.0},
        {"id": "block_sw",     "name": "西南综合楼",   "polygon_enu": rect(-180, -230, 64, 40), "base_z": base_alt, "roof_z": base_alt + 30.0},
        {"id": "block_south",  "name": "南门数据中心", "polygon_enu": rect(40, -210, 74, 36), "base_z": base_alt, "roof_z": base_alt + 26.0},
        {"id": "block_se",     "name": "东南研发塔",   "polygon_enu": rect(250, -220, 48, 48), "base_z": base_alt, "roof_z": base_alt + 46.0},
        {"id": "gate_mid",     "name": "中轴遮蔽连廊", "polygon_enu": rect(115, 22, 26, 72), "base_z": base_alt, "roof_z": base_alt + 28.0},
        {"id": "annex_outer",  "name": "外环商务楼",   "polygon_enu": rect(410, 150, 58, 46), "base_z": base_alt, "roof_z": base_alt + 44.0},
        {"id": "annex_south",  "name": "南外环仓库",   "polygon_enu": rect(-390, 220, 60, 44), "base_z": base_alt, "roof_z": base_alt + 24.0},
    ]
    (MAPS_DIR / "urban_campus_buildings.json").write_text(
        json.dumps({"buildings": buildings}, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    tw, th = 512, 512
    rgb = bytearray(tw * th * 3)
    for py in range(th):
        y = 600.0 - (py / (th - 1)) * 1200.0
        for px in range(tw):
            x = -600.0 + (px / (tw - 1)) * 1200.0
            # Grid city roads, central plaza, park lawn patches
            if abs(x) < 16 or abs(y) < 16 or abs(abs(x) - 340) < 12 or abs(abs(y) - 310) < 12:
                r, g, b = 74, 80, 90
                if (abs(x) < 1.2 and int(y) % 24 < 12) or (abs(y) < 1.2 and int(x) % 24 < 12):
                    r, g, b = 222, 222, 210
            elif math.hypot(x, y) < 62:
                r, g, b = 152, 160, 170  # central concrete plaza
            elif (abs(x) < 130 and abs(y) < 130) or (x > 360 and y < -80):
                r, g, b = 78, 128, 76  # campus greenery
            else:
                r, g, b = 128, 134, 140  # paved city blocks

            idx = (py * tw + px) * 3
            rgb[idx] = r; rgb[idx + 1] = g; rgb[idx + 2] = b

    ortho_path = MAPS_DIR / "urban_campus_ortho.png"
    write_png_rgb(ortho_path, tw, th, bytes(rgb))
    build_terrain_glb(
        MAPS_DIR / "urban_campus_terrain.glb",
        origin_x, origin_y, cell, nx, ny, heights, ortho_path.read_bytes(), base_offset_z=0.0
    )

    meta = {
        "id": "urban_campus",
        "name": "城市园区楼宇遮挡微场景",
        "origin_lla": {"lat_deg": 30.658, "lon_deg": 104.065, "alt_m": 0.0},
        "base_alt_m": base_alt,
        "dem": {
            "origin_x": origin_x, "origin_y": origin_y, "cell_size_m": cell,
            "nx": nx, "ny": ny,
            "heights_file": "urban_campus_heights.f32",
            "land_cover_file": "urban_campus_landcover.u8",
            "default_land_cover": "URBAN",
        },
        "terrain_glb": "urban_campus_terrain.glb",
        "ortho_png": "urban_campus_ortho.png",
        "buildings_file": "urban_campus_buildings.json",
        "buildings": buildings,
    }
    (MAPS_DIR / "urban_campus.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")


# ---------------------------------------------------------------------------
# Default Catalog & 2 Showcase Scenarios
# ---------------------------------------------------------------------------
def generate_catalog_and_scenarios():
    catalog = [
        {
            "id": "uav_quad_small", "category": "uav", "model_type": "uav_multirotor",
            "name": "小型四旋翼无人机", "is_builtin": True, "glb_asset": "uav_quadrotor.glb",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 4.0, "min_pixel_size": 52},
            "params": {
                "speed_mps": 16.0, "max_accel_mps2": 6.0, "rcs_m2": 0.025,
                "visual_size_m": 0.55, "thermal_contrast_k": 14.0, "hardness_scale": 1.0,
                "battery_burn_j_cm2": 320.0, "fc_burn_j_cm2": 260.0, "prop_burn_j_cm2": 210.0,
                "rf_loss_dwell_s": 1.4
            }
        },
        {
            "id": "uav_quad_heavy", "category": "uav", "model_type": "uav_multirotor",
            "name": "重载多旋翼侦察机", "is_builtin": True, "glb_asset": "uav_quadrotor.glb",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 6.0, "min_pixel_size": 56},
            "params": {
                "speed_mps": 22.0, "max_accel_mps2": 5.5, "rcs_m2": 0.065,
                "visual_size_m": 1.15, "thermal_contrast_k": 18.0, "hardness_scale": 1.45,
                "battery_burn_j_cm2": 480.0, "fc_burn_j_cm2": 380.0, "prop_burn_j_cm2": 300.0,
                "rf_loss_dwell_s": 2.0
            }
        },
        {
            "id": "radar_xband_mobile", "category": "sensor", "model_type": "radar_eq",
            "name": "X波段车载反无雷达", "is_builtin": True, "glb_asset": "",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 1.0, "min_pixel_size": 48},
            "params": {
                "tx_power_w": 85.0, "freq_ghz": 9.5, "antenna_gain_db": 28.0,
                "bandwidth_hz": 5000000.0, "noise_figure_db": 4.2, "system_loss_db": 5.0,
                "max_range_m": 3200.0, "scan_interval_s": 0.15, "pfa": 1e-6,
                "doppler_notch_mps": 1.8, "mti_improvement_db": 30.0,
                "m_confirm": 3, "bda_loss_confirm_s": 1.4
            }
        },
        {
            "id": "eoir_hd_tracker", "category": "sensor", "model_type": "eoir_tracker",
            "name": "高清红外/光电跟瞄仪", "is_builtin": True, "glb_asset": "",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 1.0, "min_pixel_size": 48},
            "params": {
                "max_range_m": 2500.0, "focal_length_m": 0.16, "pixel_pitch_m": 1.2e-5,
                "thermal_ir": True, "base_jitter_mrad": 0.12, "mountain_jitter_mult": 4.5,
                "lock_scr_threshold": 1.8, "scan_interval_s": 0.05, "track_lock_confirm_s": 0.4
            }
        },
        {
            "id": "missile_cuas_micro", "category": "weapon", "model_type": "micro_missile",
            "name": "反无微型拦截导弹", "is_builtin": True, "glb_asset": "micro_missile.glb",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 2.4, "min_pixel_size": 44},
            "params": {
                "ammo": 4, "min_range_m": 120.0, "max_range_m": 2400.0,
                "launch_delay_s": 0.35, "reengage_cooldown_s": 2.4, "launch_speed_mps": 55.0,
                "boost_thrust_n": 460.0, "boost_time_s": 1.2, "sustain_thrust_n": 95.0,
                "sustain_time_s": 3.5, "mass_initial_kg": 2.8, "mass_burnout_kg": 1.7,
                "drag_k": 0.00075, "max_speed_mps": 420.0, "max_lateral_g": 26.0,
                "pn_gain": 4.0, "seeker_fov_half_deg": 48.0, "fuze_radius_m": 4.8,
                "lethal_radius_m": 6.5, "fragment_count": 220, "priority": 2
            }
        },
        {
            "id": "laser_hel_10kw", "category": "weapon", "model_type": "laser_hel",
            "name": "10kW 高能激光反无系统", "is_builtin": True, "glb_asset": "",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 1.0, "min_pixel_size": 48},
            "params": {
                "power_w": 10000.0, "wavelength_m": 1.064e-6, "aperture_d_m": 0.14,
                "beam_quality_m2": 1.35, "min_range_m": 30.0, "max_range_m": 1600.0,
                "base_jitter_mrad": 0.09, "priority": 1
            }
        },
        {
            "id": "rf_jammer_24g58g", "category": "weapon", "model_type": "rf_jammer",
            "name": "双频射频压制干扰站", "is_builtin": True, "glb_asset": "",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 1.0, "min_pixel_size": 48},
            "params": {
                "eirp_dbm": 54.0, "freq_ghz": 2.45, "ctrl_link_eirp_dbm": 27.0,
                "ctrl_link_range_m": 1500.0, "building_diffraction_loss_db": 18.0,
                "js_threshold_db": 8.0, "min_range_m": 10.0, "max_range_m": 2000.0,
                "soft_kill_mode": "HOVER_LOST_LINK", "priority": 0
            }
        },
        {
            "id": "truck_convoy_defender", "category": "platform", "model_type": "ground_route",
            "name": "伴随反无防空车", "is_builtin": True, "glb_asset": "radar_truck.glb",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 2.4, "min_pixel_size": 60},
            "params": {"speed_mps": 12.0, "mount_height_m": 3.5, "loop": True}
        },
        {
            "id": "station_urban_fixed", "category": "platform", "model_type": "static_platform",
            "name": "城市要地固定反无阵地", "is_builtin": True, "glb_asset": "defense_station.glb",
            "mesh_axis_fix": {"heading_offset_deg": 0, "pitch_offset_deg": 0, "roll_offset_deg": 0, "scale": 2.8, "min_pixel_size": 62},
            "params": {"mount_height_m": 2.0, "heading_deg": 0.0}
        }
    ]
    (CATALOG_DIR / "default_catalog.json").write_text(json.dumps(catalog, ensure_ascii=False, indent=2), encoding="utf-8")

    # Build mountain highway waypoints matching road_x_at_y(y)
    convoy_wps = [[round(road_x_at_y(y), 2), y] for y in range(-450, 501, 50)]

    sc1 = {
        "id": "mountain_convoy_missile",
        "name": "示例1：山区公路车队伴随拦截（微型导弹）",
        "scene_type": "mountain",
        "is_template": True,
        "description": "伴随防空车沿高山峡谷公路行进，雷达/光电联动跟踪沿山坡低空突防的四旋翼无人机（触发动平台多普勒合成与光电山区背景杂波退化），并由微型拦截导弹以 RK4+PN 制导实施近炸破片拦截。",
        "config": {
            "name": "示例1：山区公路车队伴随拦截（微型导弹）",
            "map_id": "mountain_valley",
            "epoch_utc": "2026-06-15T06:00:00Z",
            "max_duration_s": 35.0,
            "protected_center_enu": [0.0, 0.0, 800.0],
            "environment": {
                "wind_enu_mps": [2.5, -1.5, 0.0],
                "visibility_km": 10.0,
                "ambient_temp_c": 18.0,
                "is_daytime": True,
                "clutter_scale": 1.0
            },
            "defenders": [{
                "name": "1号伴随防空车",
                "platform_model_id": "truck_convoy_defender",
                "mover_type": "ground_route",
                "waypoints_enu": convoy_wps,
                "speed_mps": 12.0,
                "sensors": ["radar_xband_mobile", "eoir_hd_tracker"],
                "weapons": ["missile_cuas_micro"],
                "decision_maker": "rule_based_roe",
                "roe": {
                    "weapon_priority": ["micro_missile"],
                    "use_observed_bda": True,
                    "max_salvo_per_target": 2,
                    "reengage_cooldown_s": 2.4,
                    "bda_loss_confirm_s": 1.4,
                    "hold_fire": False,
                    "protected_radius_m": 250.0
                }
            }],
            "targets": [{
                "name": "红方突防四旋翼-01",
                "model_id": "uav_quad_small",
                "speed_mps": 18.0,
                "waypoints_agl": True,
                "waypoints_enu": [
                    [650.0, 420.0, 55.0],
                    [320.0, 180.0, 42.0],
                    [35.0, 0.0, 28.0],
                    [-40.0, -350.0, 35.0]
                ]
            }]
        }
    }

    sc2 = {
        "id": "urban_campus_laser_ew",
        "name": "示例2：城市园区楼宇遮挡反无（激光+射频干扰）",
        "scene_type": "urban",
        "is_template": True,
        "description": "城市中心广场固定反无阵地配置雷达、光电、10kW 高能激光与双频射频干扰站；来袭无人机沿高层建筑群缝隙穿行突防，实时验证 3D 建筑 BVH 对探测与激光光路的硬遮挡及软硬结合梯次拦截。",
        "config": {
            "name": "示例2：城市园区楼宇遮挡反无（激光+射频干扰）",
            "map_id": "urban_campus",
            "epoch_utc": "2026-06-15T10:30:00Z",
            "max_duration_s": 38.0,
            "protected_center_enu": [0.0, 0.0, 50.0],
            "environment": {
                "wind_enu_mps": [1.5, 1.0, 0.0],
                "visibility_km": 8.0,
                "ambient_temp_c": 26.0,
                "is_daytime": True,
                "clutter_scale": 1.0
            },
            "defenders": [{
                "name": "中心广场综合反无站",
                "platform_model_id": "station_urban_fixed",
                "mover_type": "static_platform",
                "pos_enu": [0.0, 0.0, 2.0],
                "sensors": ["radar_xband_mobile", "eoir_hd_tracker"],
                "weapons": ["rf_jammer_24g58g", "laser_hel_10kw"],
                "decision_maker": "rule_based_roe",
                "roe": {
                    "weapon_priority": ["rf_jammer", "laser_hel"],
                    "use_observed_bda": True,
                    "max_salvo_per_target": 2,
                    "reengage_cooldown_s": 2.0,
                    "bda_loss_confirm_s": 1.4,
                    "hold_fire": False,
                    "protected_radius_m": 160.0
                }
            }],
            "targets": [{
                "name": "红方穿楼无人机-01",
                "model_id": "uav_quad_small",
                "speed_mps": 14.0,
                "waypoints_agl": True,
                "waypoints_enu": [
                    [440.0, 45.0, 22.0],
                    [230.0, 35.0, 18.0],
                    [115.0, -50.0, 24.0],
                    [0.0, 0.0, 20.0]
                ]
            }]
        }
    }

    (SCENARIOS_DIR / "mountain_convoy_missile.json").write_text(json.dumps(sc1, ensure_ascii=False, indent=2), encoding="utf-8")
    (SCENARIOS_DIR / "urban_campus_laser_ew.json").write_text(json.dumps(sc2, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    build_uav_quadrotor_glb(MODELS_DIR / "uav_quadrotor.glb")
    build_micro_missile_glb(MODELS_DIR / "micro_missile.glb")
    build_radar_truck_glb(MODELS_DIR / "radar_truck.glb")
    build_defense_station_glb(MODELS_DIR / "defense_station.glb")
    generate_mountain_valley()
    generate_urban_campus()
    generate_catalog_and_scenarios()
    print("Generated assets successfully:")
    for p in sorted(DATA.rglob("*")):
        if p.is_file():
            print(f"  {p.relative_to(ROOT)} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
import argparse
import os
from pathlib import Path
import re
import zipfile
import urllib.request
import xml.etree.ElementTree as ET
import yaml
import numpy as np
import laspy
from scipy.interpolate import griddata
from PIL import Image
from pyproj import Transformer

Image.MAX_IMAGE_PIXELS = None

BASE_DIR = os.environ.get("SOLARROBOT_REPO_DIR", str(Path(__file__).resolve().parents[1]))
ATOM_NS = {"atom": "http://www.w3.org/2005/Atom"}
GEORSS_NS = {
    "atom": "http://www.w3.org/2005/Atom",
    "georss": "http://www.georss.org/georss",
}


def parse_georss_bbox(poly_text):
    vals = [float(v) for v in poly_text.strip().split()]
    lats = vals[0::2]
    lons = vals[1::2]
    return min(lats), max(lats), min(lons), max(lons)


def download_and_extract(url, zip_path, out_dir):
    if not os.path.exists(zip_path):
        print(f"  Stahuji: {url}")
        urllib.request.urlretrieve(url, zip_path)
    with zipfile.ZipFile(zip_path, "r") as z:
        z.extractall(out_dir)


def fetch_dmr5g_tiles(cx, cy, half_size, gis_dir):
    """Najde a stahne vsechny dlazdice DMR 5G (ETRS89/TM33N) zasahujici do vyrezu."""
    service_url = "https://atom.cuzk.gov.cz/getservicefeed.ashx?service=DMR5G-ETRS89"
    root = ET.fromstring(urllib.request.urlopen(service_url).read())

    # Dlazdice DMR 5G v ETRS89/TM33N maji velikost 2000 x 2000 m (nazev obsahuje E_N v km, napr. 608_5426)
    e_min = int(np.floor((cx - half_size - 10) / 2000.0)) * 2
    e_max = int(np.floor((cx + half_size + 10) / 2000.0)) * 2
    n_min = int(np.floor((cy - half_size - 10) / 2000.0)) * 2
    n_max = int(np.floor((cy + half_size + 10) / 2000.0)) * 2

    needed_keys = set()
    for e_km in range(e_min, e_max + 1, 2):
        for n_km in range(n_min, n_max + 1, 2):
            needed_keys.add(f"{e_km}_{n_km}")

    print(f"Hledam DMR 5G dlazdice pro kody: {sorted(needed_keys)}")
    laz_paths = []

    for entry in root.findall("atom:entry", ATOM_NS):
        title = entry.find("atom:title", ATOM_NS).text or ""
        matched_key = next((k for k in needed_keys if k in title), None)
        if not matched_key:
            continue

        dataset_url = None
        for link in entry.findall("atom:link", ATOM_NS):
            href = link.attrib.get("href", "")
            if "getdatasetfeed" in href or link.attrib.get("type") == "application/atom+xml":
                dataset_url = href
                break
        if not dataset_url:
            continue

        sub_root = ET.fromstring(urllib.request.urlopen(dataset_url).read())
        for sub_entry in sub_root.findall("atom:entry", ATOM_NS):
            for link in sub_entry.findall("atom:link", ATOM_NS):
                href = link.attrib.get("href", "")
                if href.lower().endswith(".zip"):
                    zip_path = os.path.join(gis_dir, f"dmr5g_{matched_key}.zip")
                    download_and_extract(href, zip_path, gis_dir)

    for fname in os.listdir(gis_dir):
        if fname.lower().endswith(".laz"):
            laz_paths.append(os.path.join(gis_dir, fname))

    if not laz_paths:
        raise RuntimeError("Nepodarilo se stahnout zadny .laz soubor DMR 5G pro zadane souradnice.")
    return sorted(set(laz_paths))


def fetch_and_mosaic_ortho(cx, cy, half_size, gis_dir, out_png_path):
    """Stahne 1..4 mapove listy ortofota (ETRS89/TM33N) a slozi presny vyrez."""
    to_wgs = Transformer.from_crs("EPSG:3045", "EPSG:4326", always_xy=True)
    # Rohy vyrezu v WGS84 (lon, lat)
    corners_etrs = [
        (cx - half_size, cy - half_size),
        (cx + half_size, cy - half_size),
        (cx - half_size, cy + half_size),
        (cx + half_size, cy + half_size),
    ]
    lons, lats = zip(*(to_wgs.transform(x, y) for x, y in corners_etrs))
    req_lat_min, req_lat_max = min(lats), max(lats)
    req_lon_min, req_lon_max = min(lons), max(lons)

    service_url = "https://atom.cuzk.gov.cz/getservicefeed.ashx?service=ORTOFOTO"
    root = ET.fromstring(urllib.request.urlopen(service_url).read())

    tile_idx = 0
    for entry in root.findall("atom:entry", ATOM_NS):
        poly_el = entry.find("georss:polygon", GEORSS_NS)
        if poly_el is None or not poly_el.text:
            continue
        p_lat_min, p_lat_max, p_lon_min, p_lon_max = parse_georss_bbox(poly_el.text)
        # Kontrola pruniku bounding boxu listu a vyrezu
        if p_lat_max < req_lat_min or p_lat_min > req_lat_max or p_lon_max < req_lon_min or p_lon_min > req_lon_max:
            continue

        title = entry.find("atom:title", ATOM_NS).text or f"tile_{tile_idx}"
        dataset_url = None
        for link in entry.findall("atom:link", ATOM_NS):
            href = link.attrib.get("href", "")
            if "getdatasetfeed" in href or link.attrib.get("type") == "application/atom+xml":
                dataset_url = href
                break
        if not dataset_url:
            continue

        print(f"Nalezen mapovy list ortofota: {title}")
        sub_root = ET.fromstring(urllib.request.urlopen(dataset_url).read())
        for sub_entry in sub_root.findall("atom:entry", ATOM_NS):
            for link in sub_entry.findall("atom:link", ATOM_NS):
                href = link.attrib.get("href", "")
                if href.lower().endswith(".zip"):
                    zip_path = os.path.join(gis_dir, f"ortho_{tile_idx}.zip")
                    download_and_extract(href, zip_path, gis_dir)
                    tile_idx += 1

    # Nacteni vsech stazenych JPG + TM33N JGW a slozeni vysledneho platna 1024x1024
    out_res = 1024
    canvas = Image.new("RGB", (out_res, out_res), (120, 130, 110))
    out_px_size = (2.0 * half_size) / out_res

    jgw_files = [f for f in os.listdir(gis_dir) if f.lower().endswith(".jgw")]
    matched_tiles = 0

    for jf in jgw_files:
        jgw_path = os.path.join(gis_dir, jf)
        with open(jgw_path, "r") as f:
            vals = [float(line.strip()) for line in f if line.strip()]
        px_w, _, _, px_h, x0, y0 = vals

        # Filtrujeme pouze JGW v ETRS89/TM33N (Easting 200k..800k, Northing 5300k..5700k)
        if not (200000 < x0 < 850000 and 5300000 < y0 < 5700000):
            continue

        # Najdeme odpovidajici JPG
        base_prefix = jf.split(".")[0]
        jpg_candidates = [
            f for f in os.listdir(gis_dir)
            if f.startswith(base_prefix) and f.lower().endswith(".jpg")
        ]
        if not jpg_candidates:
            continue

        img = Image.open(os.path.join(gis_dir, jpg_candidates[0]))
        tile_e_min = x0
        tile_e_max = x0 + img.width * px_w
        tile_n_max = y0
        tile_n_min = y0 + img.height * px_h  # px_h je zaporne

        # Prunik v metrech ETRS89
        inter_e_min = max(cx - half_size, tile_e_min)
        inter_e_max = min(cx + half_size, tile_e_max)
        inter_n_min = max(cy - half_size, tile_n_min)
        inter_n_max = min(cy + half_size, tile_n_max)

        if inter_e_min >= inter_e_max or inter_n_min >= inter_n_max:
            continue

        # Vyrez ze zdrojoveho JPG
        src_left = int(round((inter_e_min - x0) / px_w))
        src_right = int(round((inter_e_max - x0) / px_w))
        src_top = int(round((inter_n_max - y0) / px_h))
        src_bottom = int(round((inter_n_min - y0) / px_h))

        # Cilova oblast na platne 1024x1024
        dst_left = int(round((inter_e_min - (cx - half_size)) / out_px_size))
        dst_right = int(round((inter_e_max - (cx - half_size)) / out_px_size))
        dst_top = int(round(((cy + half_size) - inter_n_max) / out_px_size))
        dst_bottom = int(round(((cy + half_size) - inter_n_min) / out_px_size))

        if src_right > src_left and src_bottom > src_top and dst_right > dst_left and dst_bottom > dst_top:
            patch = img.crop((src_left, src_top, src_right, src_bottom)).resize(
                (dst_right - dst_left, dst_bottom - dst_top), Image.Resampling.LANCZOS
            )
            canvas.paste(patch, (dst_left, dst_top))
            matched_tiles += 1

    if matched_tiles == 0:
        raise RuntimeError("Nepodarilo se slozit ortofoto pro zadane souradnice.")

    canvas.save(out_png_path)
    print(f"Ortofoto ulozeno ({matched_tiles} mapovych listu): {out_png_path}")


def main():
    parser = argparse.ArgumentParser(description="Generuje kompletni Gazebo svet z dat CUZK kolem stredoveho bodu.")
    parser.add_argument("--name", required=True, help="Nazev lokality (napr. pohorelice, litomerice)")
    parser.add_argument("--lat", type=float, help="Zemepisna sirka WGS84 (napr. 48.983)")
    parser.add_argument("--lon", type=float, help="Zemepisna delka WGS84 (napr. 16.512)")
    parser.add_argument("--easting", type=float, help="ETRS89/TM33N Easting v metrech")
    parser.add_argument("--northing", type=float, help="ETRS89/TM33N Northing v metrech")
    parser.add_argument("--size", type=float, default=200.0, help="Velikost ctvercoveho vyrezu v metrech (vychozi 200)")
    args = parser.parse_args()

    if args.lat is not None and args.lon is not None:
        to_etrs = Transformer.from_crs("EPSG:4326", "EPSG:3045", always_xy=True)
        cx, cy = to_etrs.transform(args.lon, args.lat)
    elif args.easting is not None and args.northing is not None:
        cx, cy = args.easting, args.northing
    else:
        raise ValueError("Zadejte bud --lat a --lon, nebo --easting a --northing.")

    half_size = args.size / 2.0
    site = re.sub(r"[^a-zA-Z0-9_-]", "_", args.name.lower())

    gis_dir = os.path.join(BASE_DIR, "datasets", "gis", site)
    worlds_dir = os.path.join(BASE_DIR, "worlds")
    config_dir = os.path.join(BASE_DIR, "config")
    os.makedirs(gis_dir, exist_ok=True)
    os.makedirs(worlds_dir, exist_ok=True)
    os.makedirs(config_dir, exist_ok=True)

    print(f"=== Generuji lokalitu '{site}' (ETRS89/TM33N: E={cx:.2f}, N={cy:.2f}, {args.size}x{args.size} m) ===")

    # 1. Stazeni a spojeni DMR 5G (.laz)
    laz_paths = fetch_dmr5g_tiles(cx, cy, half_size, gis_dir)
    xs_list, ys_list, zs_list = [], [], []
    for lp in laz_paths:
        las = laspy.read(lp)
        lx, ly, lz = np.array(las.x), np.array(las.y), np.array(las.z)
        mask = (
            (lx >= cx - half_size - 10) & (lx <= cx + half_size + 10) &
            (ly >= cy - half_size - 10) & (ly <= cy + half_size + 10)
        )
        if np.any(mask):
            xs_list.append(lx[mask])
            ys_list.append(ly[mask])
            zs_list.append(lz[mask])

    x_crop = np.concatenate(xs_list)
    y_crop = np.concatenate(ys_list)
    z_crop = np.concatenate(zs_list)
    print(f"Nacteno {len(z_crop)} bodu DMR 5G ve vyrezu.")

    # 2. Interpolace mrizky 257x257 pro 3D OBJ mesh (Ogre2 + DART kompatibilni)
    grid_n = 257
    gx = np.linspace(cx - half_size, cx + half_size, grid_n)
    gy = np.linspace(cy - half_size, cy + half_size, grid_n)
    GX, GY = np.meshgrid(gx, gy)

    GZ = griddata((x_crop, y_crop), z_crop, (GX, GY), method="linear")
    nan_mask = np.isnan(GZ)
    if np.any(nan_mask):
        GZ[nan_mask] = griddata((x_crop, y_crop), z_crop, (GX[nan_mask], GY[nan_mask]), method="nearest")

    z_min = float(GZ.min())
    z_max = float(GZ.max())
    arr = GZ - z_min  # lokalni Z zacina na 0.0 m

    # 3. Stazeni a orez Ortofota
    ortho_filename = f"{site}_ortho.png"
    ortho_path = os.path.join(worlds_dir, ortho_filename)
    fetch_and_mosaic_ortho(cx, cy, half_size, gis_dir, ortho_path)

    # 4. Vytvoreni .mtl a .obj s presnymi normalami vrcholu (vn) pro DART kolize
    obj_filename = f"{site}_terrain.obj"
    mtl_filename = f"{site}_terrain.mtl"
    obj_path = os.path.join(worlds_dir, obj_filename)
    mtl_path = os.path.join(worlds_dir, mtl_filename)

    with open(mtl_path, "w") as f:
        f.write("newmtl ortho_mat\nKa 1.0 1.0 1.0\nKd 1.0 1.0 1.0\nKs 0.0 0.0 0.0\n")
        f.write(f"map_Kd {ortho_filename}\n")

    local_xs = np.linspace(-half_size, half_size, grid_n)
    local_ys = np.linspace(-half_size, half_size, grid_n)
    dz_dy, dz_dx = np.gradient(arr, local_ys[1] - local_ys[0], local_xs[1] - local_xs[0])
    nx, ny, nz = -dz_dx, -dz_dy, np.ones_like(arr)
    norm = np.sqrt(nx**2 + ny**2 + nz**2)
    nx /= norm
    ny /= norm
    nz /= norm

    with open(obj_path, "w") as f:
        for r in range(grid_n):
            for c in range(grid_n):
                f.write(f"v {local_xs[c]:.4f} {local_ys[r]:.4f} {arr[r, c]:.4f}\n")
                f.write(f"vt {c / (grid_n - 1):.5f} {r / (grid_n - 1):.5f}\n")
                f.write(f"vn {nx[r, c]:.4f} {ny[r, c]:.4f} {nz[r, c]:.4f}\n")
        for r in range(grid_n - 1):
            for c in range(grid_n - 1):
                i1 = r * grid_n + c + 1
                i2 = i1 + 1
                i3 = (r + 1) * grid_n + c + 1
                i4 = i3 + 1
                f.write(f"f {i1}/{i1}/{i1} {i2}/{i2}/{i2} {i4}/{i4}/{i4}\n")
                f.write(f"f {i1}/{i1}/{i1} {i4}/{i4}/{i4} {i3}/{i3}/{i3}\n")

    # 5. Generovani 20 cilovych bodu vrtu (mrizka 4x5 kolem stredu)
    targets = []
    target_id = 1
    for row in range(4):
        for col in range(5):
            tx = -22.5 + col * 11.25
            ty = -18.0 + row * 12.0
            tz = float(griddata((GX.ravel(), GY.ravel()), arr.ravel(), (cx + tx, cy + ty), method="linear"))
            targets.append({
                "id": f"DRILL_{target_id:02d}",
                "x": round(tx, 3),
                "y": round(ty, 3),
                "z": round(tz, 3),
                "yaw": 0.0,
            })
            target_id += 1

    targets_yaml = {
        "site_name": site,
        "crs": "ETRS89 / TM33N (EPSG:3045)",
        "origin_easting": round(float(cx), 3),
        "origin_northing": round(float(cy), 3),
        "origin_elevation_msl": round(z_min, 3),
        "targets": targets,
    }
    targets_path = os.path.join(config_dir, "drilling_targets.yaml")
    with open(targets_path, "w") as f:
        yaml.safe_dump(targets_yaml, f, sort_keys=False)

    # 6. Sestaveni SDF sveta pro Gazebo Harmonic
    markers_sdf = ""
    for t in targets:
        markers_sdf += f"""
    <model name="{t['id']}">
      <static>true</static>
      <pose>{t['x']} {t['y']} {t['z'] + 0.15} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.25</radius><length>0.30</length></cylinder></geometry>
          <material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>"""

    sdf_path = os.path.join(worlds_dir, f"{site}_worksite.sdf")
    sdf_content = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{site}_worksite">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>1.0 1.0 1.0 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="cuzk_terrain">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <mesh><uri>{obj_filename}</uri></mesh>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>0.85</mu>
                <mu2>0.85</mu2>
              </ode>
            </friction>
            <contact>
              <ode>
                <kp>1000000.0</kp>
                <kd>10000.0</kd>
                <min_depth>0.002</min_depth>
              </ode>
            </contact>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <mesh><uri>{obj_filename}</uri></mesh>
          </geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <pbr>
              <metal>
                <albedo_map>{ortho_filename}</albedo_map>
                <roughness>0.9</roughness>
                <metalness>0.0</metalness>
              </metal>
            </pbr>
          </material>
        </visual>
      </link>
    </model>
    {markers_sdf}
  </world>
</sdf>
"""
    with open(sdf_path, "w") as f:
        f.write(sdf_content)

    center_z = float(griddata((GX.ravel(), GY.ravel()), arr.ravel(), (cx, cy), method="linear"))
    print(f"\nHOTOVO!")
    print(f"  Svet Gazebo:   {sdf_path}")
    print(f"  3D teren:      {obj_path} (prevyseni: {z_max - z_min:.2f} m)")
    print(f"  20 cilu vrtu:  {targets_path}")
    print(f"  Doporucena vyska spawnu robota ve stredu [0, 0]: -z {center_z + 0.5:.2f}")


if __name__ == "__main__":
    main()

import glob, os, yaml
from pathlib import Path
import numpy as np
import laspy
from scipy.interpolate import griddata
from PIL import Image

BASE_DIR = os.environ.get("SOLARROBOT_REPO_DIR", str(Path(__file__).resolve().parents[1]))
gis_dir = os.path.join(BASE_DIR, "datasets", "gis", "pohorelice")
laz_files = glob.glob(os.path.join(gis_dir, "*.laz"))
if not laz_files:
    raise FileNotFoundError("Nenalezen zadny .laz soubor ve slozce pohorelice!")

laz_path = laz_files[0]
print(f"Nacitam mracno bodu: {laz_path}")
las = laspy.read(laz_path)

x_all = np.array(las.x)
y_all = np.array(las.y)
z_all = np.array(las.z)

# Vyrez 200 x 200 m ve stredu dlazdice
cx = 0.5 * (x_all.min() + x_all.max())
cy = 0.5 * (y_all.min() + y_all.max())
half_size = 100.0  # 200 x 200 m

mask = (
    (x_all >= cx - half_size - 5) & (x_all <= cx + half_size + 5) &
    (y_all >= cy - half_size - 5) & (y_all <= cy + half_size + 5)
)
x_crop, y_crop, z_crop = x_all[mask], y_all[mask], z_all[mask]

# Rasterizace na 513 x 513 px (Gazebo vyzaduje 2^n + 1)
grid_n = 513
gx = np.linspace(cx - half_size, cx + half_size, grid_n)
gy = np.linspace(cy - half_size, cy + half_size, grid_n)
GX, GY = np.meshgrid(gx, gy)

GZ = griddata((x_crop, y_crop), z_crop, (GX, GY), method='linear')
# Doplneni pripadnych okraju metodou nearest
nan_mask = np.isnan(GZ)
if np.any(nan_mask):
    GZ[nan_mask] = griddata((x_crop, y_crop), z_crop, (GX[nan_mask], GY[nan_mask]), method='nearest')

# Normalizace vysky Z na rozsah od 0 m
z_min = float(GZ.min())
z_max = float(GZ.max())
z_span = max(z_max - z_min, 0.1)  # pojistka pro uplnou rovinu

# Ulozeni 16-bit PNG (Y osa v obrazku jde shora dolu -> flipud)
GZ_norm = np.clip((GZ - z_min) / z_span, 0.0, 1.0)
img_16bit = (np.flipud(GZ_norm) * 65535).astype(np.uint16)

worlds_dir = os.path.join(BASE_DIR, "worlds")
config_dir = os.path.join(BASE_DIR, "config")
os.makedirs(worlds_dir, exist_ok=True)
os.makedirs(config_dir, exist_ok=True)

hm_path = os.path.join(worlds_dir, "pohorelice_heightmap.png")
Image.fromarray(img_16bit, mode="I;16").save(hm_path)
print(f"Heightmap ulozena: {hm_path} (prevyseni: {z_span:.2f} m)")

# Generovani 20 cilovych bodu vrtu (mrizka 4 x 5, rozestup 15 m kolem stredu)
targets = []
target_id = 1
for row in range(4):
    for col in range(5):
        tx = -22.5 + col * 11.25  # -22.5 az +22.5 m
        ty = -18.0 + row * 12.0   # -18.0 az +18.0 m
        # Interpolace presne vysky terenu v danem bode
        tz = float(griddata((GX.ravel(), GY.ravel()), (GZ - z_min).ravel(), (cx + tx, cy + ty), method='linear'))
        targets.append({
            "id": f"DRILL_{target_id:02d}",
            "x": round(tx, 3),
            "y": round(ty, 3),
            "z": round(tz, 3),
            "yaw": 0.0
        })
        target_id += 1

targets_yaml = {
    "crs": "ETRS89 / TM33N (EPSG:3045)",
    "origin_easting": round(float(cx), 3),
    "origin_northing": round(float(cy), 3),
    "origin_elevation_msl": round(z_min, 3),
    "targets": targets
}
with open(os.path.join(config_dir, "drilling_targets.yaml"), "w") as f:
    yaml.safe_dump(targets_yaml, f, sort_keys=False)

# Generovani SDF sveta pro Gazebo Harmonic vcetne 20 vizualnich znacek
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

sdf_content = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="pohorelice_worksite">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.85 0.85 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="cuzk_terrain">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <heightmap>
              <uri>file://{hm_path}</uri>
              <size>200 200 {z_span:.4f}</size>
              <pos>0 0 0</pos>
            </heightmap>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <heightmap>
              <uri>file://{hm_path}</uri>
              <size>200 200 {z_span:.4f}</size>
              <pos>0 0 0</pos>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>
    {markers_sdf}
  </world>
</sdf>
"""

sdf_path = os.path.join(worlds_dir, "pohorelice_worksite.sdf")
with open(sdf_path, "w") as f:
    f.write(sdf_content)

print(f"Svet Gazebo ulozen: {sdf_path}")
print(f"Vygenerovano 20 cilovych bodu vrtu v: {os.path.join(config_dir, 'drilling_targets.yaml')}")

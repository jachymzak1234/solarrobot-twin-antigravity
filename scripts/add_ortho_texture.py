import os, re, yaml, zipfile, urllib.request
from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image

BASE_DIR = os.environ.get("SOLARROBOT_REPO_DIR", str(Path(__file__).resolve().parents[1]))
config_path = os.path.join(BASE_DIR, "config", "drilling_targets.yaml")
gis_dir = os.path.join(BASE_DIR, "datasets", "gis", "pohorelice")
worlds_dir = os.path.join(BASE_DIR, "worlds")
os.makedirs(gis_dir, exist_ok=True)

with open(config_path, "r") as f:
    meta = yaml.safe_load(f)

cx = float(meta["origin_easting"])
cy = float(meta["origin_northing"])
half_size = 100.0  # 200 x 200 m vyrez

print(f"Hledam ortofoto pro stred ETRS89/TM33N: E={cx}, N={cy}")

# 1. Nacteni hlavniho Atom feedu pro Ortofoto CR
ns = {"atom": "http://www.w3.org/2005/Atom"}
service_url = "https://atom.cuzk.gov.cz/getservicefeed.ashx?service=ORTOFOTO"
root = ET.fromstring(urllib.request.urlopen(service_url).read())

# Najdeme mapovy list (klad SM5), jehoz GeoRSS polygon / box obaluje bod (cx, cy)
georss_ns = {"georss": "http://www.georss.org/georss", "atom": "http://www.w3.org/2005/Atom"}
target_feed = None

# Zjednoduseni: Atom ORTOFOTO ma v georss:polygon souradnice v WGS84 (lat lon).
# Pro Pohorelice (E~609000, N~5426000) je to cca lat 48.98, lon 16.51.
for entry in root.findall("atom:entry", ns):
    poly_el = entry.find("georss:polygon", georss_ns)
    if poly_el is not None and poly_el.text:
        coords = [float(v) for v in poly_el.text.strip().split()]
        lats = coords[0::2]
        lons = coords[1::2]
        if min(lats) <= 48.99 and max(lats) >= 48.97 and min(lons) <= 16.53 and max(lons) >= 16.49:
            for link in entry.findall("atom:link", ns):
                href = link.attrib.get("href", "")
                if "getdatasetfeed" in href or link.attrib.get("type") == "application/atom+xml":
                    target_feed = href
                    print("Nalezen mapovy list ortofota:", entry.find("atom:title", ns).text)
                    break
    if target_feed:
        break

if not target_feed:
    raise RuntimeError("Nepodarilo se najit mapovy list ortofota pro Pohorelice.")

# 2. Stazeni ZIP archivu z vnoreneho feedu
sub_root = ET.fromstring(urllib.request.urlopen(target_feed).read())
zip_url = None
for entry in sub_root.findall("atom:entry", ns):
    for link in entry.findall("atom:link", ns):
        href = link.attrib.get("href", "")
        if ".zip" in href.lower():
            zip_url = href
            break
    if zip_url:
        break

zip_path = os.path.join(gis_dir, "ortofoto_pohorelice.zip")
print("Stahuji ortofoto ZIP:", zip_url)
urllib.request.urlretrieve(zip_url, zip_path)

with zipfile.ZipFile(zip_path, "r") as z:
    z.extractall(gis_dir)

# 3. Nacteni JPEG a georeferencniho souboru pro ETRS89/TM33 (obvykle *_33.jgw nebo *.jgw)
jpg_files = [f for f in os.listdir(gis_dir) if f.lower().endswith(".jpg")]
jgw_files = [f for f in os.listdir(gis_dir) if f.lower().endswith(".jgw")]

# Preferujeme JGW s oznacenim 33 (ETRS89/TM33) nebo zkontrolujeme souradnice v souboru
chosen_jgw = None
for jf in jgw_files:
    with open(os.path.join(gis_dir, jf), "r") as f:
        lines = [float(line.strip()) for line in f.readlines() if line.strip()]
        # V ETRS89/TM33N ma Pohorelice Easting kolem 609000 a Northing kolem 5426000
        if 500000 < lines[4] < 700000 and 5300000 < lines[5] < 5600000:
            chosen_jgw = os.path.join(gis_dir, jf)
            jgw_params = lines
            break

if not chosen_jgw:
    raise RuntimeError("Nenalezen georeferencni .jgw soubor pro ETRS89/TM33N!")

jpg_path = os.path.join(gis_dir, jpg_files[0])
print(f"Pouzivam snimek {jpg_path} a georeferenci {chosen_jgw}")

# World file (.jgw) parametry: A (pixel size X), D, B, E (pixel size Y, zaporne), C (X stredu leveho horniho px), F (Y stredu leveho horniho px)
px_w, _, _, px_h, x0, y0 = jgw_params

img = Image.open(jpg_path)
# Vypocet pixelovych souradnic vyrezu [cx - 100, cy + 100] az [cx + 100, cy - 100]
left = int(round((cx - half_size - x0) / px_w))
right = int(round((cx + half_size - x0) / px_w))
top = int(round((cy + half_size - y0) / px_h))
bottom = int(round((cy - half_size - y0) / px_h))

# Osetreni okraju obrazku
left = max(0, min(img.width - 1, left))
right = max(left + 1, min(img.width, right))
top = max(0, min(img.height - 1, top))
bottom = max(top + 1, min(img.height, bottom))

cropped = img.crop((left, top, right, bottom)).resize((1024, 1024), Image.Resampling.LANCZOS)
ortho_out = os.path.join(worlds_dir, "pohorelice_ortho.jpg")
cropped.save(ortho_out, quality=92)
print(f"Orizle ortofoto ulozeno: {ortho_out}")

# 4. Aktualizace worlds/pohorelice_worksite.sdf o texturu
sdf_path = os.path.join(worlds_dir, "pohorelice_worksite.sdf")
with open(sdf_path, "r") as f:
    sdf = f.read()

texture_block = f"""<visual name="visual">
          <geometry>
            <heightmap>
              <use_terrain_paging>false</use_terrain_paging>
              <texture>
                <diffuse>file://{ortho_out}</diffuse>
                <normal>file://{ortho_out}</normal>
                <size>200</size>
              </texture>
              <blend>
                <min_height>0</min_height>
                <fade_dist>5</fade_dist>
              </blend>"""

sdf_updated = re.sub(
    r'<visual name="visual">\s*<geometry>\s*<heightmap>',
    texture_block,
    sdf,
    count=1
)

with open(sdf_path, "w") as f:
    f.write(sdf_updated)

print("Svet pohorelice_worksite.sdf byl uspesne aktualizovan o texturu ortofota!")

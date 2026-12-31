AGENTS.md — Projektový kontext a instrukce pro AI agenty (solarrobot_twin_project)Tento soubor slouží jako jediný zdroj pravdy (Single Source of Truth) pro všechny AI agenty (Antigravity, Cursor, Gemini, Claude Code) pracující na repozitáři solarrobot_twin_project (ÚTIA AV ČR — Digital Twin pro autonomní pásovou vrtnou soupravu pro výstavbu fotovoltaických elektráren).1. Závazná pravidla a konvence pro AI agentyUmístění skriptů (scripts/):Veškeré nové pomocné skripty (Python .py, Bash .sh, PowerShell .ps1 pro zpracování GIS, konverzi dat, generování světů nebo testování) MUSÍ být ukládány výhradně do složky scripts/.Do kořenového adresáře repozitáře nevytvářejte žádné dočasné ani pomocné soubory (v kořeni zůstává pouze hlavní spouštěč bringup_sim.sh, README.md a AGENTS.md).Fázovaný vývoj (Phase 1 Scope):Aktuálně dokončujeme Fázi 1 (Core Simulator & Synthetic Sensors): 2D kinematika smykového řízení (skid-steer), navigace po reálném terénu z ČÚZK mezi 20 cílovými body vrtů, stavový automat vrtání a publikace syntetických dat (Ground Truth, GNSS, IMU, Machine State).Mimo rozsah Fáze 1 (odloženo do modulu 06 EXTEND): detailní hydraulická fyzika, interakce vrtáku s horninou (vrtný výplach), fyzikální pásy a aktivní simulace kamer/LiDARu v Gazebu.Jazyk a standardy:Kód, komentáře v kódu, názvy proměnných, ROS 2 témata a konfigurační soubory pište anglicky (podle REP 103: metrické jednotky v metrech, radiánech, kilogramech; osy +X dopředu, +Y doleva, +Z nahoru).Komunikace s uživatelem probíhá v češtině.2. Vývojové prostředí a softwarový stackHostitelský OS: Windows 11 (D:\solarrobot_twin_project\)Vývojové prostředí: WSL2 — Ubuntu 24.04 LTS (/mnt/d/solarrobot_twin_project/)ROS Middleware: ROS 2 Jazzy Jalisco (colcon, ros_gz_sim, ros_gz_bridge, robot_state_publisher, xacro)Simulátor: Gazebo Harmonic (gz-sim 8.x, vykreslovací engine Ogre2, fyzikální engine DART / ODE)Python prostředí: Python 3.12 (systémové balíčky + laspy[lazrs], scipy, numpy, Pillow, pyyaml, rosbags)3. Reálná adresářová struktura repozitářesolarrobot_twin_project/
├── AGENTS.md                           # Tento kontextový dokument pro AI agenty
├── README.md                           # Základní přehled projektu
├── bringup_sim.sh                      # Hlavní spouštěcí skript simulace (Gazebo + bridge + spawn)
├── assets/
│   ├── meshes/
│   │   ├── collision/
│   │   │   └── DDM_220_basic_model.stl # Zjednodušený kolizní model (export v mm -> scale 0.001)
│   │   └── visual/
│   │       └── DDM_220_basic_model.stl # Vizuální 3D model z Autodesk Fusion (export v mm)
│   └── urdf/
│       └── ddm220.urdf.xacro           # Hlavní popis robota, senzorových rámců a DiffDrive pluginu
├── config/
│   ├── drilling_targets.yaml           # Souřadnice počátku ETRS89/TM33N a 20 cílových bodů vrtů (DRILL_01..20)
│   ├── machine_params.yaml             # Potvrzené (confirmed) a odhadnuté (assumed) parametry ROCCO DDM-220
│   ├── scenario_seeds.yaml             # Seedy pro reprodukovatelnost syntetického šumu a výpadků
│   └── sensor_params.yaml              # Parametry šumu, biasu a frekvencí pro GNSS a IMU
├── datasets/
│   ├── downloads_unsorted/
│   │   └── download_all.7z
│   ├── gis/
│   │   └── pohorelice/                 # Geodata ČÚZK pro k. ú. Pohořelice nad Jihlavou (724343)
│   │       ├── 608_5426.laz            # Výškový model DMR 5G (LAZ, ETRS89/TM33N, dlaždice 2x2 km)
│   │       ├── 724343.xml              # INSPIRE katastrální parcely (CP, GML 3.2.1)
│   │       ├── WRTO24.2024.POHO22.jpg  # Ortofoto ČR (320 MP mapový list Pohořelice 2-2)
│   │       ├── WRTO24.2024.POHO22.TM33N.jgw # Georeference ortofota pro ETRS89/TM33N
│   │       ├── WRTO24.2024.POHO22.TM34N.jgw
│   │       ├── WRTO24.2024.POHO22.jgw
│   │       ├── cp_724343/              # Rozbalená katastrální data
│   │       ├── dmr5g_pohorelice.zip
│   │       └── ortofoto_pohorelice.zip
│   ├── manifests/                      # Metadata, licence a schémata datasetů
│   ├── raw/                            # Původní ROS 1 .bag soubory (RELLIS-3D + ROOAD)
│   ├── raw_converted/                  # Zkonvertované ROS 2 Jazzy bagy (.mcap) + Ground Truth CSV
│   └── samples/                        # Malé testovací vzorky
├── docs/
│   ├── coordinate_frames.md            # Definice TF stromu a souřadnicových konvencí
│   ├── data_dictionary.md              # Datový slovník vstupů, výstupů a zpráv
│   └── references/                     # Specifikace výrobce, fotografie DDM-220, koncept ÚTIA v0.1
├── scripts/                            # VEŠKERÉ POMOCNÉ SKRIPTY PATŘÍ SEM
│   ├── add_ortho_texture.py            # Stažení, ořez a napojení ortofota z ČÚZK
│   ├── build_cuzk_world.py             # Převod DMR 5G (.laz) na terén + generování 20 bodů vrtů
│   └── convert_all.ps1                 # Dávková konverze ROS 1 bagů na ROS 2 MCAP
├── sim_recordings/                     # Video záznamy ze simulátoru (.mp4)
├── src/                                # Zdrojové ROS 2 balíčky
│   ├── data_export/                    # Rosbag2 recordéry a CSV exportéry
│   ├── environment/                    # Načítání staveniště a cílů
│   ├── sensor_models/                  # Syntetické GNSS (NavSatFix) a IMU (Imu) uzly
│   ├── task_logic/                     # Stavový automat vrtání (IDLE -> TRAVEL -> ALIGN -> ANCHOR -> DRILL -> VERIFY -> COMPLETE)
│   ├── validation/                     # Evaluační metriky a akceptační testy
│   └── vehicle_model/                  # CAD zdroje (body.f3d, body.stl, body.stp) a kinematika
├── tests/                              # Automatizované testy
└── worlds/                             # Gazebo Harmonic světy a terénní assety
    ├── flat_normal.png                 # Neutrální normálová mapa
    ├── pohorelice_heightmap.png        # 16-bit PNG výšková mapa (513x513 px, převýšení 2.32 m)
    ├── pohorelice_ortho.jpg            # Oříznuté ortofoto 200x200 m (JPEG)
    ├── pohorelice_ortho.png            # Oříznuté ortofoto 200x200 m (PNG pro PBR albedo_map)
    ├── pohorelice_terrain.mtl          # Původní MTL soubor
    ├── pohorelice_terrain.obj          # UV-mapovaná 3D síť terénu s normálami vrcholů (vn)
    ├── pohorelice_worksite.sdf         # Hlavní Gazebo svět s terénem Pohořelice, PBR texturou a 20 značkami vrtů
    └── simple_plane.sdf                # Základní ověřovací svět s rovnou plochou
4. Specifikace vozidla (AYT Birlik Enerji ROCCO DDM-220)Parametry v config/machine_params.yaml jsou striktně rozděleny na confirmed (z technického listu výrobce) a assumed (odhadnuté pro kinematickou simulaci):Hmotnost (confirmed): 5250.0 kgŠířka stroje (confirmed): 2.20 m (2200 mm)Délka pásového podvozku (confirmed): 2.70 m (2700 mm, celková odhadovaná délka těla 4.05 m)Rozchod pásů (assumed): 1.85 m (šířka pásu 0.35 m, efektivní koeficient smyku při zatáčení 1.15)Kinematické limity (assumed):Max. lineární rychlost: 0.85 m/s (~3,0 km/h)Max. lineární zrychlení / zpomalení: 0.50 m/s² / 0.80 m/s²Max. úhlová rychlost / zrychlení: 0.40 rad/s (~23 °/s) / 0.35 rad/s²Vrtná věž (confirmed): délka lafety 5.00 m, standardní hloubka vrtu 2.50 m, průměr vrtu 16–22 cm.URDF / Gazebo reprezentace (assets/urdf/ddm220.urdf.xacro):Mesh DDM_220_basic_model.stl byl exportován z Autodesk Fusion v milimetrech $\rightarrow$ v URDF se používá scale="0.001 0.001 0.001" a výškový offset z="+0.325" vůči base_link.Pásový podvozek je v Fázi 1 aproximován virtuálním 4kolovým podvozkem s pluginem gz-sim-diff-drive-system (wheel_separation=1.85, wheel_radius=0.22).Senzorové rámy gnss_link a imu_link jsou připojeny pevnými (fixed) jointy k base_link jako bezhmotné souřadnicové uzly.Aktivní ROS 2 ↔ Gazebo bridge témata: /cmd_vel (geometry_msgs/msg/Twist), /odom (nav_msgs/msg/Odometry), /tf (tf2_msgs/msg/TFMessage), /clock (rosgraph_msgs/msg/Clock).5. Geoprostorová data a terén (ČÚZK $\rightarrow$ Gazebo)Testovací lokalita: k. ú. Pohořelice nad Jihlavou (kód k. ú. 724343, jižní Morava — otevřená rovinatá až mírně zvlněná zemědělská plocha vhodná pro FVE).Souřadnicový systém (CRS): ETRS89 / TM33N (EPSG:3045). Tento systém používáme jako primární standard pro celý projekt (přímá kompatibilita s GNSS/WGS84 bez zkreslení z lokálního S-JTSK).Počátek lokálního světa [0, 0, 0] (config/drilling_targets.yaml):origin_easting: 609000.0 morigin_northing: 5426999.99 morigin_elevation_msl: 193.825 m n. m. (výřez staveniště 200 × 200 m, celkové převýšení terénu 2.32 m).Cílové body vrtů (config/drilling_targets.yaml):Vygenerována pravidelná mřížka 4 × 5 bodů (DRILL_01 až DRILL_20) v rozmezí x ∈ [-22.5, +22.5] m, y ∈ [-18.0, +18.0] m s přesnou výškou z interpolovanou z terénu. V pohorelice_worksite.sdf jsou vizualizovány jako statické červené válce bez kolizí.6. Kritické technické poznatky a pasti ze simulátoru (Critical Gotchas)Při dalším vývoji v tomto prostředí dodržujte tato ověřená řešení, jinak dojde k pádům nebo chybám vykreslování:Ogre2 v Gazebo Harmonic vykresluje <heightmap> s externí texturou šedě:V Gazebo Harmonic (Ogre2) selhává mapování externího obrázku na <heightmap> přes disk WSL2 (/mnt/d/...).Ověřené řešení: Terén je převeden na standardní 3D síť worlds/pohorelice_terrain.obj (257 × 257 vrcholů) s UV souřadnicemi (vt) a texturou připojenou přímo v SDF přes moderní PBR materiál:<pbr><metal><albedo_map>file:///mnt/d/solarrobot_twin_project/worlds/pohorelice_ortho.png</albedo_map></metal></pbr>
Soubor .obj nesmí obsahovat řádky mtllib ani usemtl (jinak Assimp přebije PBR materiál z SDF a povrch opět zešedne).Fyzikální engine DART/ODE spadne, pokud .obj mesh nemá normály vrcholů (vn):Při generování kolizního .obj meshe musí mít každý vrchol definovanou normálu vn a každá ploška musí používat formát f v/vt/vn. Bez toho DART vyhodí chybu does not have a normal count that matches its vertex count a simulátor spadne na ODE INTERNAL ERROR.ČÚZK Atom služby a 320 MP ortofota:ČÚZK Atom katalog má dvě úrovně XML feedů (getservicefeed.ashx $\rightarrow$ getdatasetfeed.ashx $\rightarrow$ .zip). Přímé stahování z první úrovně vrátí jen HTML/XML stránku.Letecké snímky ČÚZK (WRTO24...jpg) mají rozlišení ~320 MP. Před otevřením v Pythonu (Pillow) je nutné nastavit Image.MAX_IMAGE_PIXELS = None, jinak dojde k DecompressionBombError.Gazebo VideoRecorder a sdílený disk WSL2 (/mnt/d):Při nahrávání videa přímo v GUI Gazeba zapisuje simulátor dočasný soubor ign_recording.mp4 do aktuálního pracovního adresáře. Pokud se video ukládá napříč oddíly (/mnt/c $\rightarrow$ /home), přejmenování selže (Unable to rename file). Vždy spouštějte simulaci z /mnt/d/solarrobot_twin_project a videa ukládejte do sim_recordings/ na stejném disku D:.Externí datasety (RELLIS-3D, ROOAD, Zenodo 12759014):Všech 29 historických ROS 1 bagů z Texas A&M (23× RELLIS-3D + 6× ROOAD) je již převedeno do ROS 2 Jazzy formátu .mcap v datasets/raw_converted/ (spolu s RTK Ground Truth CSV). Slouží pro offline testování odometrie/VIO a segmentace v lokálním souřadnicovém rámci odom.Dataset ze Zenoda (https://zenodo.org/records/12759014) obsahuje data z hlubinného vrtání s vrtným výplachem — fyzikálně neodpovídá mělkému vrtání solárních pilotů na sucho, proto jej v Fázi 1 vědomě nepoužíváme (slouží pouze jako reference pro časové přechody stavů v modulu 06 EXTEND).7. Okamžité další kroky vývoje (Roadmap pro agenty)Syntetické senzorové uzly (src/sensor_models/):Implementovat ROS 2 uzel publikující sensor_msgs/msg/NavSatFix (5–10 Hz na téma /gnss/fix) přepočítaný z lokálních souřadnic odom vůči počátku ETRS89/TM33N (609000.0, 5426999.99, 193.825), s přepínatelnými režimy NORMAL, DEGRADED a UNAVAILABLE (dle config/sensor_params.yaml a scenario_seeds.yaml).Implementovat ROS 2 uzel publikující sensor_msgs/msg/Imu (100 Hz na téma /imu/data) s konfigurovatelným bílým šumem a biasem.Stavový automat a autonomní navigace (src/task_logic/):Implementovat řídicí uzel, který postupně projede všech 20 bodů z config/drilling_targets.yaml a pro každý bod provede cyklus stavů: IDLE $\rightarrow$ TRAVEL $\rightarrow$ ALIGN $\rightarrow$ ANCHOR $\rightarrow$ DRILL (časovaná simulace vrtání) $\rightarrow$ VERIFY $\rightarrow$ COMPLETE (s ošetřením FAULT) a publikuje stav stroje na /machine_state (10 Hz + při každé změně stavu).Export a validace (src/data_export/, src/validation/):Zaznamenat kompletní demonstrační průjezd (všech 20 vrtů) do rosbag2 (.mcap) a vyexportovat srovnávací CSV logy (Ground Truth vs. Synthetic Sensors vs. Estimated State).
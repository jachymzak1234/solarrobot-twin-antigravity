Solar Robot Digital Twin

Digital twin and simulation environment for an autonomous tracked drilling rig used in solar park construction and pile/anchor installation.

Developed at UTIA (Institute of Information Theory and Automation, Czech Academy of Sciences) based on UTIA Research Concept v0.1.

1. Project Overview

The objective of this project is to build a controllable virtual drilling machine and worksite simulator to:

Simulate: Generic tracked diesel drilling machine (ROCCO DDM-220), real Czech worksite terrain (ČÚZK DMR 5G + aerial orthophoto), and 20 target drilling locations.

Generate Repeatable Data: Time-stamped ground truth, synthetic GNSS (normal, degraded, denied), IMU, and machine state streams in ROS 2 (rosbag2 / .mcap and CSV).

Test Autonomy: Benchmark sensor fusion, off-road skid-steer path following, and task state management prior to physical machine deployment.

For AI Agents & Contributors: See AGENTS.md for full architectural context, simulator rendering/physics workarounds, and repository conventions (all utility scripts must be placed in scripts/).

2. Current Implementation Status (Phase 1)

[x] Repository & Tooling Baseline: Initialized on Ubuntu 24.04 LTS (WSL2), ROS 2 Jazzy Jalisco, and Gazebo Harmonic.

[x] 3D Vehicle Model (ROCCO DDM-220): Parametric Xacro/URDF model (assets/urdf/ddm220.urdf.xacro) with Fusion 360 visual/collision meshes (DDM_220_basic_model.stl), 2D skid-steer DiffDrive plugin, and ROS 2 ↔ Gazebo bridge (/cmd_vel, /odom, /tf, /clock).

[x] Real Czech Worksite Environment (Pohořelice): Integrated ČÚZK DMR 5G elevation data (LAZ) and aerial orthophoto (POHO22, ETRS89 / TM33N, EPSG:3045) into a textured 3D terrain mesh (worlds/pohorelice_worksite.sdf) with 20 interpolated drilling target markers (config/drilling_targets.yaml).

[x] Offline Benchmark Datasets: Batch-migrated 29 legacy ROS 1 bags (23× RELLIS-3D + 6× ROOAD) into ROS 2 Jazzy .mcap format (datasets/raw_converted/) paired with RTK Ground Truth CSVs.

[ ] Synthetic Sensor Nodes (src/sensor_models/): Configurable /gnss/fix (NavSatFix) and /imu/data (Imu) publishers with noise/dropout injection.

[ ] Autonomous Navigation & Task State Machine (src/task_logic/): Automated traversal across all 20 drilling targets (IDLE $\rightarrow$ TRAVEL $\rightarrow$ ALIGN $\rightarrow$ ANCHOR $\rightarrow$ DRILL $\rightarrow$ VERIFY $\rightarrow$ COMPLETE).

3. Quick Start (Running the Simulation)

Launch Gazebo Harmonic with the Pohořelice worksite terrain, orthophoto texture, 20 drilling target markers, robot_state_publisher, and ROS 2 bridge:

cd /mnt/d/solarrobot_twin_project
bash bringup_sim.sh


To drive the rig manually in a second terminal:

ros2 run teleop_twist_keyboard teleop_twist_keyboard


4. Machine Baseline: ROCCO DDM-220

The provisional mechanical and hydraulic reference is the AYT Birlik Enerji ROCCO DDM-220 tracked drilling rig:

Operating Weight: 5,250 kg (confirmed)

Overall Width: 2,200 mm (confirmed)

Pallet Length: 2,700 mm (confirmed)

Calculated Body Length: ~4,050 mm (~1.5× pallet length, assumed)

Track Gauge: 1.85 m (assumed, virtual 4-wheel skid-steer approximation in Phase 1)

Boom Length: 5,000 mm (mast stroke for 2,500 mm standard drill depth, 16–22 cm drill diameter, confirmed)

Engine: Deutz BF 4 M 1013C / 126 kW (170 HP) @ 2200 RPM (confirmed)

Hydraulics: Danfoss 100cc / 250 bar pump with proportional walk valve (confirmed)

See docs/references/AYT_BE_ROCCO_DDM_220_specs.png and config/machine_params.yaml.

5. Software & Simulation Baseline

Layer

Selection

Role

Operating System

Ubuntu 24.04 LTS (WSL2)

Standard reproducible development environment

Middleware

ROS 2 Jazzy Jalisco

Sensor topics, coordinate frames, ros_gz_bridge, autonomy interfaces

Simulator

Gazebo Harmonic (gz-sim 8)

DART/ODE physics, Ogre2 PBR rendering, skid-steer kinematics

Robot Description

URDF / Xacro / SDF 1.8

Machine geometry (scale="0.001" from mm STL), visual & collision meshes

GIS & Data Tooling

Python 3.12 (laspy, scipy, Pillow, rosbags)

ČÚZK LAZ/Orthophoto processing, ROS 1 $\rightarrow$ MCAP conversion, validation

6. Repository Structure

solarrobot_twin_project/
├── AGENTS.md                           # Detailed technical context & gotchas for AI agents
├── README.md                           # Project overview and quick start guide
├── bringup_sim.sh                      # Main Gazebo + ROS 2 bridge launch script
├── assets/
│   ├── meshes/
│   │   ├── collision/                  # Collision STL geometry (DDM_220_basic_model.stl)
│   │   └── visual/                     # Visual STL meshes exported from Autodesk Fusion
│   └── urdf/
│       └── ddm220.urdf.xacro           # Parametric robot description & DiffDrive plugin
├── config/
│   ├── drilling_targets.yaml           # ETRS89/TM33N origin & 20 target drill points (DRILL_01..20)
│   ├── machine_params.yaml             # Confirmed & assumed ROCCO DDM-220 parameters
│   ├── scenario_seeds.yaml             # Deterministic random seeds for noise/dropout tests
│   └── sensor_params.yaml              # Noise, bias, and rate settings for GNSS and IMU
├── datasets/
│   ├── gis/pohorelice/                 # ČÚZK DMR 5G (.laz), INSPIRE parcels (.xml), Orthophoto (.jpg/.jgw)
│   ├── manifests/                      # Licensing audits, schemas, provenance
│   ├── raw/                            # Legacy ROS 1 .bag archives (RELLIS-3D + ROOAD)
│   ├── raw_converted/                  # Migrated ROS 2 Jazzy .mcap recordings + Ground Truth CSVs
│   └── samples/                        # Small deterministic test samples
├── docs/
│   ├── references/                     # Manufacturer datasheets, concept PDFs, licensing audits
│   ├── coordinate_frames.md            # TF hierarchy & ETRS89/TM33N conventions
│   └── data_dictionary.md              # Input/output message and log specifications
├── scripts/                            # All utility, GIS processing, and conversion scripts
│   ├── add_ortho_texture.py            # ČÚZK orthophoto download, crop, and PBR texture setup
│   ├── build_cuzk_world.py             # ČÚZK DMR 5G (.laz) to terrain + 20 drilling targets generator
│   └── convert_all.ps1                 # Batch ROS 1 .bag to ROS 2 .mcap converter
├── sim_recordings/                     # MP4 screen/Gazebo simulation captures
├── src/                                # ROS 2 source packages
│   ├── data_export/                    # CSV and rosbag2 exporters
│   ├── environment/                    # Site terrain & drilling targets loader
│   ├── sensor_models/                  # Synthetic GNSS & IMU noise/dropout nodes
│   ├── task_logic/                     # Drilling mission state machine
│   ├── validation/                     # Evaluation metrics and acceptance tests
│   └── vehicle_model/                  # CAD sources (body.f3d, body.stl, body.stp) & kinematics
├── tests/                              # Automated test suites
└── worlds/                             # Gazebo SDF worlds & generated terrain assets
    ├── pohorelice_worksite.sdf         # Main Pohořelice worksite with PBR orthophoto & 20 markers
    ├── pohorelice_terrain.obj          # UV-mapped 3D terrain mesh with vertex normals (vn)
    ├── pohorelice_ortho.png            # 200x200 m cropped aerial orthophoto texture
    ├── pohorelice_heightmap.png        # 16-bit elevation map from ČÚZK DMR 5G
    └── simple_plane.sdf                # Flat verification world


7. Coordinate Conventions

Transform hierarchy follows ROS REP 103 (+X forward, +Y left, +Z up) and REP 105:

map -> odom -> base_link -> {imu_link, gnss_link}


Geodetic Reference: ETRS89 / TM33N (EPSG:3045).

Worksite Tangent Origin (pohorelice_worksite): E0 = 609000.0 m, N0 = 5426999.99 m, H0 = 193.825 m MSL (200 × 200 m site tile, 2.32 m total elevation span).

Local Metric Frame: All simulation positions in map are metric offsets (x, y, z) relative to (E0, N0, H0).

For full documentation, see docs/coordinate_frames.md, docs/data_dictionary.md, and AGENTS.md.
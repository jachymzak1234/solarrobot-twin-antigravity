# Coordinate Frames & Transformation Conventions

Document version: 0.1  
Project: Solar Robot Digital Twin (`solarrobot_twin_project`)  
Reference: UTIA research concept v0.1

---

## 1. Overview of the Coordinate Frame Tree

In compliance with standard robotics conventions (ROS REP 103 and REP 105), the simulation uses a hierarchical transformation tree:

```
[earth / ETRS89-TM33N] (Geodetic / Projected CRS)
         │
         ▼  (Local ENU Tangent Projection)
      [map]
         │
         ▼  (Drift-compensated / global localization transform)
      [odom]
         │
         ▼  (Continuous wheel/track odometry, dead-reckoning)
    [base_link]
         ├── [imu_link]     (Sensor mounting pose)
         ├── [gnss_link]    (Antenna phase center pose)
         └── [tool_link]    (Drilling mast/tool reference - planned)
```

### Frame Definitions

| Frame ID | Meaning / Role | Origin & Orientation | Drift / Jump Characteristics |
| :--- | :--- | :--- | :--- |
| **`map`** | Fixed worksite reference frame. Local Cartesian metric frame (East-North-Up). | Fixed at the designated worksite origin point $(x_0, y_0, z_0)$. $X$ = East, $Y$ = North, $Z$ = Up. | Continuous, discrete jumps allowed when global pose update (e.g., RTK-GNSS) occurs. |
| **`odom`** | Continuous local motion frame. | Origin initialized to machine startup location. $X$ = forward at start, $Z$ = up against gravity. | Smooth and continuous; subject to cumulative dead-reckoning drift over time. |
| **`base_link`**| Rigid machine chassis reference. | Geometrical center of track footprint projected onto the ground plane (or axle centerline). $X$ = forward, $Y$ = left, $Z$ = up. | Moves with the drilling rig body. |
| **`imu_link`** | IMU sensor mounting frame. | Rigidly attached to `base_link`. Captures angular velocity ($\omega$) and linear acceleration ($a$). | Static transform relative to `base_link`. |
| **`gnss_link`**| GNSS RTK antenna phase center. | Rigidly attached to top mast / cabin roof. Provides noisy geodetic / local position. | Static transform relative to `base_link` (lever arm offsets). |
| **`tool_link`**| Drilling mast & tool tip reference. | Drill head / tip of auger. Orientation tracks mast tilt and plunge depth. | Dynamic transform relative to `base_link` during alignment/drilling. |

---

## 2. Axis and Unit Standards

- **Axis convention**: Right-handed Cartesian system:
  - **X**: Forward (or East in global worksite frame)
  - **Y**: Left (or North in global worksite frame)
  - **Z**: Up (perpendicular to surface / against gravity vector)
- **Units**: Standard SI units:
  - Distance: meters ($m$)
  - Angles: radians ($rad$)
  - Linear velocity: meters per second ($m/s$)
  - Angular velocity: radians per second ($rad/s$)
  - Timestamp: seconds ($s$) and nanoseconds ($ns$) (POSIX epoch or simulated time)

---

## 3. Geospatial Reference System: ETRS89 / TM33N

When connecting simulated worksite targets to real-world geospatial surveys (e.g. solar park CAD/GIS drawings):

### Definition
- **Geodetic Datum**: **ETRS89** (European Terrestrial Reference System 1989), realization of GRS80 ellipsoid.
- **Map Projection**: **TM33N** / UTM zone 33N (Transverse Mercator, central meridian 15°E).
- **EPSG Code**: **EPSG:3045** (or **EPSG:25833**).

### Separation of Geographic & Local Metric Coordinates
1. **Never perform local robot path planning directly in lat/lon or raw large-offset projected coordinates:**
   - Raw projected Easting/Northing coordinates are large numbers (e.g., $E \approx 400\,000\,\text{m}, N \approx 5\,500\,000\,\text{m}$). Using them directly causes single-precision floating-point degradation in physics engines and visualization tools.
2. **Worksite Tangent Frame (`map` Origin):**
   - The simulation designates a local worksite reference origin $(E_0, N_0, H_0)$ in ETRS89 / TM33N.
   - All simulation positions $(x, y, z)_{\text{map}}$ are expressed relative to this origin:
     $$x_{\text{map}} = E - E_0$$
     $$y_{\text{map}} = N - N_0$$
     $$z_{\text{map}} = H - H_0$$
3. **Survey Validation:**
   - Always confirm site CRS with the site surveying contractor before ingesting target tables or GeoJSON/GeoPackage files.

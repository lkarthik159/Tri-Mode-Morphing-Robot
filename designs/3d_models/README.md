# 3D Models (`STL` / `STEP`)

> **Placeholder Directory:** This directory will hold the `.stl` and `.step` CAD files required for 3D printing the Tri-Mode Morphing Robot's structural and mounting components, including the robot chassis, leg segments, motor mounts, and sensor housings.

## Required Parts List

- **Central Hexagonal Chassis** (1×) — Main structural hub housing the electronics bay, battery compartment, and leg attachment points.
- **Coxa Brackets** (6×) — Hip joint brackets connecting the central chassis to each leg's femur servo/actuator.
- **Femur Arms** (6×) — Upper leg segments linking the coxa joint to the knee/tibia actuator.
- **Tibia Shafts** (6×) — Lower leg segments supporting walking stance and morphing ground contact.
- **LiDAR Turret Mount** (1×) — Top-plate mounting bracket for the 2D/3D LiDAR scanner.
- **Nose Pod Housing** (1×) — Front enclosure for forward-facing cameras, depth sensors, or ToF modules.
- **Motor Mounts** (Set) — Brackets securing drive motors and morphing actuators to the frame/legs.
- **Wheel Holders** (Set) — Hubs/forks supporting wheel assemblies for wheeled locomotion mode.

## Parts & Print Estimates

| Part Name | Qty | Recommended Material | Est. Print Time (per unit) | Est. Total Print Time | Notes |
| :--- | :---: | :--- | :---: | :---: | :--- |
| Central Hexagonal Chassis | 1 | PETG / ABS / Carbon-Fiber Nylon | ~6h 30m | ~6h 30m | High infill (40–60%) for structural rigidity |
| Coxa Brackets | 6 | PETG / Carbon-Fiber PETG | ~1h 15m | ~7h 30m | Print with thicker walls (4+ perimeters) |
| Femur Arms | 6 | PETG / Nylon | ~1h 45m | ~10h 30m | High torsional load; orient layers along arm |
| Tibia Shafts | 6 | PETG / TPU (tips) + PETG | ~1h 30m | ~9h 00m | Optional TPU footpads for grip |
| LiDAR Turret Mount | 1 | PLA+ / PETG | ~1h 20m | ~1h 20m | Rigid mount to minimize scan vibration |
| Nose Pod Housing | 1 | PLA+ / PETG | ~2h 15m | ~2h 15m | Includes cutouts for front sensor array |
| Motor Mounts | 6 | PETG / ABS | ~45m | ~4h 30m | Heat-resistant material recommended near motors |
| Wheel Holders | 4–6 | PETG / Nylon | ~1h 00m | ~4h 00m–6h 00m | Reinforced hub interfaces |

## File Naming Convention (Planned)

- `stl/` — Ready-to-slice meshes (`.stl`)
- `step/` — Editable neutral CAD files (`.step` / `.stp`)

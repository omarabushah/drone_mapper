# Drone Mapper Simulation - High Level Design (HLD)

## Project Overview

The Drone Mapper Simulation is a C++ implementation of an autonomous 3D building mapper. The drone uses lidar sensors, position tracking, and movement controllers to systematically explore and map indoor environments represented as sparse 3D matrices.

## Architecture Overview

### Core Components

```
┌─────────────────────────────────────────────────────────────┐
│                       Main Program                           │
│  - Loads config files                                        │
│  - Initializes drone and maps                                │
│  - Executes mission and calculates scoring                   │
└───────────────┬─────────────────────────────────────────────┘
                │
                ├─── ConfigParser ─────────────────────┐
                │     (File I/O, old-type LidarConfig)  │
                │                                       │
                ├─── Drone (Autonomous Agent) ──────────┤
                │     ├── BFS Exploration               │
                │     ├── scan_surroundings()           │
                │     ├── PosAdapter  ──► IPositionSensor│
                │     ├── MapAdapter  ──► IMap3D         │
                │     └── MockLidarSensor               │
                │                                       │
                ├─── Support Components ────────────────┤
                │     ├── PositionSensor                │
                │     └── MovementDriver                │
                │         ├── Collision Detection       │
                │         └── Path Validation           │
                │                                       │
                └─── BuildingMap (Sparse 3D Matrix) ────┘
                     ├── Cell Storage (std::map)
                     ├── Boundary Checking
                     └── Resolution Quantization
```

### Interface Boundary

The lidar subsystem uses the `cpp_course` interface hierarchy from the
reference library. The rest of the codebase (movement, mapping, config)
uses the old strong-type system (`Distance`, `Height`, `Angle`). Two
lightweight adapter classes inside `Drone` bridge the two worlds.

```
     cpp_course namespace              drone_mapper (old types)
  ┌──────────────────────┐           ┌──────────────────────┐
  │  IPositionSensor     │◄──────────│  PosAdapter          │
  │  IMap3D              │◄──────────│  MapAdapter          │
  │  ILidarSensor        │           └──────────────────────┘
  │  MockLidarSensor     │                    ▲ wraps
  │  LidarConfig         │           ┌────────┴─────────────┐
  │  LidarHit / Results  │           │  PositionSensor      │
  │  PhysicalLength      │           │  BuildingMap         │
  │  Orientation         │           └──────────────────────┘
  └──────────────────────┘
```

## Class Diagram (UML)

```
                    ┌──────────────────────────────┐
                    │  <<interface>>               │
                    │  cpp_course::ILidarSensor    │
                    ├──────────────────────────────┤
                    │ + scan(Orientation): Results │
                    └──────────────┬───────────────┘
                                   │ implements
                    ┌──────────────▼───────────────┐
                    │  cpp_course::MockLidarSensor  │
                    ├──────────────────────────────┤
                    │ - config_: LidarConfig        │
                    │ - map_: IMap3D&               │
                    │ - pos_sensor_: IPositionSensor│
                    ├──────────────────────────────┤
                    │ + scan(Orientation): Results  │
                    │ + config(): LidarConfig       │
                    │ - traceBeam(Orientation)      │
                    └──────────────────────────────┘

  ┌───────────────────────┐         ┌─────────────────────────┐
  │ <<interface>>         │         │ <<interface>>            │
  │ cpp_course::IMap3D    │         │ cpp_course::             │
  ├───────────────────────┤         │   IPositionSensor        │
  │ + get(Position3D): int│         ├─────────────────────────┤
  └──────────┬────────────┘         │ + position(): Position3D │
             │ implements           │ + heading(): Orientation  │
  ┌──────────▼────────────┐         └───────────┬─────────────┘
  │  MapAdapter           │                     │ implements
  │  (drone.cpp anon ns)  │         ┌───────────▼─────────────┐
  ├───────────────────────┤         │  PosAdapter              │
  │ - map_: BuildingMap&  │         │  (drone.cpp anon ns)     │
  └──────────┬────────────┘         ├─────────────────────────┤
             │ wraps                │ - sensor_: PositionSensor│
  ┌──────────▼────────────┐         └───────────┬─────────────┘
  │  BuildingMap          │                     │ wraps
  ├───────────────────────┤         ┌───────────▼─────────────┐
  │ - config: MissionConfig│        │  PositionSensor          │
  │ - cells: map<Pos, int>│         ├─────────────────────────┤
  ├───────────────────────┤         │ - current_state:DroneState│
  │ + set(pos, val): bool │         ├─────────────────────────┤
  │ + get(pos): int       │         │ + get_position()         │
  │ + find_occupied_near()│         │ + set_position()         │
  └───────────────────────┘         └─────────────────────────┘

  ┌──────────────────────────────────────────────────────────┐
  │  Drone                                                    │
  ├──────────────────────────────────────────────────────────┤
  │ - drone_config_: DroneConfig                             │
  │ - mission_config_: MissionConfig                         │
  │ - drone_map_: BuildingMap&                               │
  │ - reference_map_: BuildingMap&                           │
  │ - position_sensor_: PositionSensor                       │
  │ - movement_driver_: MovementDriver                       │
  │ - pos_adapter_: unique_ptr<IPositionSensor>   (PosAdapter)│
  │ - map_adapter_: unique_ptr<IMap3D>            (MapAdapter)│
  │ - lidar_sensor_: MockLidarSensor                         │
  ├──────────────────────────────────────────────────────────┤
  │ + execute_mission(): bool                                 │
  │ + get_position(): DroneState                              │
  │ - scan_surroundings()   ← calls lidar, writes drone_map_ │
  │ - bfs_exploration()                                       │
  │ - navigate_to(target)                                     │
  └──────────────────────────────────────────────────────────┘
```

## Main Flow (Sequence Diagram)

```
Program       Config    BuildingMap    Drone   MockLidar   Movement
  │             │            │           │         │           │
  ├─parse configs────────────────────────────────────────────►
  │             │            │           │         │           │
  ├─load ref map┼────────────►           │         │           │
  │             │            │           │         │           │
  ├─create Drone┼────────────────────────►         │           │
  │             │            │           │ new PosAdapter       │
  │             │            │           │ new MapAdapter       │
  │             │            │           │ new MockLidarSensor  │
  │             │            │           │                      │
  ├─execute_mission──────────────────────►                      │
  │             │            │           │                      │
  │   ┌─────────────────BFS loop─────────┤                      │
  │   │         │            │           ├─scan(Orientation)──►│
  │   │         │            │           │◄──ScanResults────────│
  │   │         │            │           │                      │
  │   │         │            │ convert hits (dist+angle → pos)  │
  │   │         │            ├◄─set(pos,1)┤                     │
  │   │         │            │           │                      │
  │   │         │            │           │◄─rotate/advance/elevate►
  │   └─────────────────────────────────►                      │
  │             │            │           │                      │
  ├─write output┼────────────►           │                      │
  ├─calculate score          │           │                      │
  └─write errors─────────────────────────────────────────────►
```

## Design Considerations

### 1. cpp_course Interface Adoption
- **Why**: Align with the reference `example_mock_lidar` library for interoperability and clean dependency inversion
- **Implementation**: `lidar_sensor.h` declares the abstract `ILidarSensor`/`LidarConfig`/`LidarHit` types in `cpp_course` namespace; `lidar_sensor.cpp` implements `MockLidarSensor`
- **Benefit**: The lidar component can be swapped for a real sensor by substituting a different `ILidarSensor` implementation

### 2. Adapter Pattern for Type Bridging
- **Why**: `MockLidarSensor` requires `cpp_course::IMap3D` and `cpp_course::IPositionSensor`; the rest of the project uses old `BuildingMap`/`PositionSensor` types; rewriting everything at once would be too disruptive
- **Implementation**: `PosAdapter` and `MapAdapter` (anonymous namespace, `drone.cpp`) wrap the old types and implement the cpp_course interfaces; `Drone` owns them via `unique_ptr` and their lifetime is tied to `position_sensor_` and `reference_map_`
- **Invariant**: Adapters are declared after the objects they reference in `Drone`'s member list so they are destroyed first and constructed last

### 3. Real mp-units v2 Types
- **Why**: Compile-time dimensional analysis prevents unit confusion (cm vs m, degrees vs radians)
- **Implementation**: `PhysicalLength`, `Orientation`, `HorizontalAngle`, `Altitude`, `Position3D` from `cpp_course/Units.h`; old code still uses `Distance`/`Height`/`Angle` wrappers — conversion happens in the adapters
- **Benefit**: The lidar ray-march and scan arithmetic are verified by the type checker; mixing axes or units is a compile error

### 4. Sparse 3D Map
- **Why**: Buildings are mostly empty; dense arrays waste memory
- **Implementation**: `std::map<Position, int>` with resolution-based quantization
- **Trade-off**: O(log n) lookup vs O(1) for dense arrays; acceptable given typical map sizes

### 5. BFS Exploration
- **Why**: Deterministic, complete coverage without randomness
- **Implementation**: Queue-based with a visited-position set; XY-only neighbours (lidar height sweep covers vertical space per waypoint)
- **Guarantee**: All reachable positions are visited within the BFS budget

### 6. Collision Detection
- **Why**: Prevent simulation failures and unrealistic movement
- **Implementation**: Path sampling against `BuildingMap`; drone radius creates a safety buffer
- **Conservative**: Prefers false-positive obstacle detection over clipping walls

### 7. Error Handling
- **Why**: No `exit()` calls allowed
- **Implementation**: `ErrorHandler` singleton; recoverable errors use defaults, unrecoverable errors propagate to `main`

## Key Algorithms

### Lidar Beam Generation (MockLidarSensor)

```
Circle 0: 1 beam at (scan_orientation + sensor_heading)
Circle N: 4^N beams evenly spaced around a cone

For circle i, beam j:
  theta = 360° * j / beams_on_circle(i)
  radius = i * circle_spacing / 2
  h_offset = radius * cos(theta)
  v_offset = radius * sin(theta)
  beam_angle = scan_orientation
             + atan2(h_offset, beam_length_min)  [horizontal]
             + atan2(v_offset, beam_length_min)  [altitude]

Ray march: step 0.1 cm from origin to beam_length_max
  hit at d < beam_length_min  → return distance = 0 (too close)
  hit at d ≥ beam_length_min  → return distance = d
  no hit                      → beam not included in ScanResults
```

### scan_surroundings → BuildingMap Update

```
for horiz in [0°, 45°, ..., 315°]:
  for alt in [-45°, -30°, -15°, 0°, 15°, 30°, 45°]:
    hits = lidar_sensor_.scan(Orientation{horiz, alt})
    for each hit where distance > 0:
      world_horiz = hit.angle.horizontal + drone.xy_angle
      world_alt   = hit.angle.altitude
      hit_pos = drone.pos + spherical_to_cartesian(world_horiz, world_alt, distance)
      drone_map_.set(hit_pos, 1)
```

### BFS Exploration

```
queue.push(start_position)
visited.insert(start_position)

while queue not empty:
    current = queue.front()
    navigate_to(current)
    scan_surroundings()
    for each XY neighbour not in visited:
        if neighbour not OOB and not confirmed wall:
            queue.push(neighbour)
            visited.insert(neighbour)
```

## Testing

### GTest Suite (`tests/`, 38 tests)

| File | Test Suite | What is covered |
|------|-----------|-----------------|
| `test_lidar.cpp` | `LidarConfig` | Field storage, zero-default |
| | `MockLidarSensor` | Empty map, hit/miss, range limits, too-close (distance=0), scan orientation offset, returned angle is relative, sensor heading rotates world frame, beam-circle count |
| `test_adapters.cpp` | `PosAdapter` | X/Y/Z cm→`Position3D`, angle→`HorizontalAngle`, altitude fixed at 0 |
| | `MapAdapter` | occupied→1, empty→0, unmapped→0, OOB→0, coordinate round-trip |
| `test_building_map.cpp` | `BuildingMap` | Unmapped→−1, OOB→−2, set/get round-trips, overwrite, OOB set returns false, `get_all_cells`, `find_occupied_near` |

Run with:
```bash
cmake --build build --target drone_tests
./build/drone_tests
```

### Scoring Validation
- Compare drone map with reference map after a full mission
- Score = `(correctly mapped cells / total reference cells) * 100`

## Build System

CMake with `FetchContent` — no system package installation required:

| Dependency | Version | How fetched |
|------------|---------|-------------|
| mp-units   | v2.5.0  | FetchContent (GitHub) |
| fmt        | 10.2.1  | FetchContent (GitHub) |
| GoogleTest | v1.15.2 | FetchContent (GitHub) |

Requires GCC 12+ (C++20 concepts). On systems with only GCC 11, extract
GCC 12 from the Ubuntu package without root:

```bash
mkdir gcc12_debs && cd gcc12_debs
apt-get download gcc-12 g++-12 libgcc-12-dev libstdc++-12-dev cpp-12 gcc-12-base libgcc-s1 libstdc++6
for deb in *.deb; do dpkg-deb --extract "$deb" ../gcc12_local; done

cat > ../gcc12_local/g++12-wrapper.sh << 'EOF'
#!/bin/bash
exec /path/to/gcc12_local/usr/bin/g++-12 \
  -B/path/to/gcc12_local/usr/lib/gcc/x86_64-linux-gnu/12 \
  "$@"
EOF
chmod +x ../gcc12_local/g++12-wrapper.sh
```

Configure and build:
```bash
cmake -B build -S . -G "Unix Makefiles" \
    -DCMAKE_CXX_COMPILER=~/gcc12_local/g++12-wrapper.sh \
    -DMP_UNITS_API_CONTRACTS=NONE
cmake --build build -j$(nproc)
cmake --build build --target drone_tests && ./build/drone_tests
```

## Code Organization

```
drone_mapper/
├── CMakeLists.txt           - CMake build (FetchContent for all deps)
├── Makefile                 - Legacy make build (requires vcpkg)
├── cmake/
│   ├── patch_mp_units_gcc11.cmake  - CMake shim for GCC-11 patch
│   └── patch_mp_units_gcc11.py    - GCC-11 compatibility patcher
├── src/
│   ├── types.h              - Old strong types (Distance, Height, Angle, …)
│   ├── error_handler.h      - ErrorHandler singleton
│   ├── building_map.h/cpp   - Sparse 3D map (implements IMap3D via MapAdapter)
│   ├── lidar_sensor.h       - cpp_course::ILidarSensor abstract interface
│   ├── lidar_sensor.cpp     - cpp_course::MockLidarSensor implementation
│   ├── position_sensor.h/cpp- PositionSensor (wrapped by PosAdapter)
│   ├── movement_driver.h/cpp- Movement with collision detection
│   ├── drone.h/cpp          - Autonomous agent; owns PosAdapter & MapAdapter
│   ├── config.h/cpp         - File parsers for configs
│   └── main.cpp             - Entry point, I/O, scoring
└── tests/
    ├── test_lidar.cpp       - MockLidarSensor & LidarConfig unit tests
    ├── test_adapters.cpp    - PosAdapter & MapAdapter conversion tests
    └── test_building_map.cpp- BuildingMap unit tests
```

## File Formats

### drone_config.txt
```
drone_radius: 10
max_rotate: 45
max_advance: 30
max_elevate: 30
lidar_z_min: 20
lidar_z_max: 120
lidar_d_spacing: 2.5
lidar_fovc: 3
```

### mission_config.txt
```
min_x: 0
max_x: 1000
min_y: 0
max_y: 1000
min_height: 0
max_height: 500
start_x: 500
start_y: 500
start_height: 100
start_angle: 0
resolution_xy: 2
resolution_z: 2
```

### map_input.txt / map_output.txt
```
# X Y Z value
0 0 100 0
50 50 100 1
100 100 100 1
...
```

## Known Limitations & Future Work

### Current
- `PositionSensor` and `BuildingMap` are not yet refactored to implement `IPositionSensor`/`IMap3D` directly — they are bridged via adapters in `Drone`
- Config parser still produces the old `LidarConfig` type; `Drone` converts it to `cpp_course::LidarConfig` internally
- No battery management or recharging stations
- Single-resolution exploration grid (no adaptive refinement)

### Potential Improvements
- Make `PositionSensor` implement `IPositionSensor` and `BuildingMap` implement `IMap3D` directly, removing the adapter layer
- Migrate `ConfigParser` to emit `cpp_course::LidarConfig` directly
- A* pathfinding for more efficient navigation
- Octree spatial partitioning for larger maps
- Multi-threaded lidar ray-casting

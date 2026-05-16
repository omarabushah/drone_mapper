# Drone Mapper Simulation - High Level Design (HLD)

## Project Overview

The Drone Mapper Simulation is a C++ implementation of an autonomous 3D building mapper. The drone uses lidar sensors, position tracking, and movement controllers to systematically explore and map indoor environments represented as sparse 3D matrices.

## Architecture Overview

### Core Components

```
┌─────────────────────────────────────────────────────────┐
│                    Main Program                          │
│  - Loads config files                                   │
│  - Initializes drone and map                            │
│  - Executes mission                                     │
│  - Calculates scoring                                   │
└───────────────┬─────────────────────────────────────────┘
                │
                ├─── ConfigParser ────────────────────┐
                │     (File I/O)                       │
                │                                      │
                ├─── Drone (Autonomous Agent) ────────┤
                │     ├── BFS Exploration             │
                │     ├── Command Execution           │
                │     └── Navigation Logic            │
                │                                      │
                ├─── Mock Sensors & Hardware ────────┤
                │     ├── LidarSensor                 │
                │     │   ├── Beam Geometry (Circles) │
                │     │   └── Ray-casting             │
                │     ├── PositionSensor              │
                │     └── MovementDriver              │
                │         ├── Collision Detection    │
                │         └── Path Validation        │
                │                                      │
                └─── BuildingMap (Sparse 3D Matrix)──┘
                     ├── Cell Storage (std::map)
                     ├── Boundary Checking
                     └── Resolution Quantization
```

## Class Diagram (UML)

```
┌──────────────────────────┐
│     BuildingMap          │
├──────────────────────────┤
│ - config: MissionConfig  │
│ - cells: map<Position,   │
│          int>            │
├──────────────────────────┤
│ + set(pos, value): bool  │
│ + get(pos): int          │
│ + mark_unmappable(pos)   │
└──────────────────────────┘
          △
          │ uses
          │
┌─────────┴─────────────────────────┬────────────────────────┐
│                                    │                        │
┌────────────────────┐   ┌──────────────────────┐  ┌──────────────────┐
│  PositionSensor    │   │ MovementDriver       │  │  LidarSensor     │
├────────────────────┤   ├──────────────────────┤  ├──────────────────┤
│ - current_state:   │   │ - drone_config       │  │ - config:        │
│   DroneState       │   │ - pos_sensor         │  │   LidarConfig    │
├────────────────────┤   │ - building_map       │  │ - mock_map       │
│ + get_position()   │   ├──────────────────────┤  ├──────────────────┤
│ + set_position()   │   │ + rotate(): bool     │  │ + scan():        │
└────────────────────┘   │ + advance(): bool    │  │   LidarScan      │
          △              │ + elevate(): bool    │  │ + get_beam_count │
          │              │ - is_path_safe()    │  │ - trace_beam()   │
          │              │ - is_position_safe()│  │ - get_beam_dir() │
          │              └──────────────────────┘  └──────────────────┘
          │
       composed
          │
┌─────────┴───────────────────────────┐
│         Drone                        │
├─────────────────────────────────────┤
│ - config: DroneConfig               │
│ - lidar_config: LidarConfig         │
│ - mission_config: MissionConfig     │
│ - position_sensor: PositionSensor   │
│ - movement_driver: MovementDriver   │
│ - lidar_sensor: LidarSensor         │
│ - building_map: BuildingMap&        │
│ - visited_positions: set<Position>  │
│ - exploration_queue: queue<Pos>     │
├─────────────────────────────────────┤
│ + execute_mission(): bool           │
│ + get_position(): DroneState        │
│ - bfs_exploration(): void           │
│ - scan_surroundings(): void         │
│ - navigate_to(target): bool         │
│ - queue_neighbors(pos): void        │
└─────────────────────────────────────┘
```

## Main Flow (Sequence Diagram)

```
Program          Config    BuildingMap    Drone     Lidar    Movement
  │                │            │           │         │         │
  ├──parse configs─────────────────────────────────────────────►
  │                │            │           │         │         │
  ├──load ref map──┼────────────►           │         │         │
  │                │            │           │         │         │
  ├──create drone──┼────────────────────────►         │         │
  │                │            │           │         │         │
  ├──execute_mission───────────────────────►         │         │
  │                │            │           ├─scan──►         │
  │                │            │           │◄─hits──┤         │
  │                │            ├◄─set──────┤         │         │
  │                │            │           │◄─rotate─────────►
  │                │            │           │◄─advance────────►
  │                │            │           │◄─elevate────────►
  │                │            │           │         │         │
  ├─BFS loop continues until complete─────┤         │         │
  │                │            │           │         │         │
  ├──write output──┼────────────►           │         │         │
  │                │            │           │         │         │
  ├──calculate score            │           │         │         │
  │                │            │           │         │         │
  └──write errors──────────────────────────────────────────────┘
```

## Design Considerations

### 1. Strong Types (mp-units)
- **Why**: Prevents unit confusion (cm vs m vs degrees)
- **Implementation**: Position, Distance, Height, Angle as `quantity<>` types
- **Benefit**: Compile-time safety, clear API contracts

### 2. Sparse 3D Map
- **Why**: Buildings are mostly empty; dense arrays waste memory
- **Implementation**: `std::map<Position, int>` with position quantization
- **Trade-off**: Slower lookup than 3D arrays, but minimal memory for sparse environments

### 3. Mock Sensors
- **Why**: Allows simulation without hardware
- **Implementation**: Lidar traces rays through reference map; sensors have no noise
- **Extensibility**: Can add realistic noise/errors in future assignments

### 4. BFS Exploration
- **Why**: Deterministic, complete exploration without randomness
- **Implementation**: Queue-based with visited position tracking
- **Guarantee**: Will explore all reachable positions

### 5. Collision Detection
- **Why**: Prevent simulation failures and unrealistic drone behavior
- **Implementation**: Sphere collision around drone center; path sampling
- **Conservative**: Drone radius creates safety buffer

### 6. Error Handling
- **Why**: PDF mandates no `exit()` calls
- **Implementation**: ErrorHandler singleton with recoverable/unrecoverable error modes
- **Recovery**: Bad config values replaced with sensible defaults

## Testing Approach

### Unit Testing (Manual)
1. **BuildingMap**: Verify cell storage, quantization, boundary checking
2. **Lidar Geometry**: Validate beam circle calculations against expected patterns
3. **Collision Detection**: Test sphere-map intersection with known obstacles
4. **Movement**: Verify path safety checks prevent collisions

### Integration Testing
1. **Small Environment**: 2x2 meter room, verify complete coverage
2. **Multiple Rooms**: Connected spaces, verify navigation between rooms
3. **Vertical Exploration**: Test elevation with multi-level buildings
4. **Config Errors**: Test recoverable error handling with malformed files

### Scoring Validation
- Compare drone map with reference map
- Score formula: `(correct_cells / total_reference_cells) * 100`
- Check for both false positives and false negatives

## Key Algorithms

### Lidar Beam Generation
1. Circle 0: 1 central beam (straight forward)
2. Circle N: 4^N beams arranged on a circle at radius N×d_spacing
3. All beams originate from same point; converge at z_min distance
4. 3D direction calculated with XY orientation and height angle

### BFS Exploration
```
queue.push(start_position)
visited.insert(start_position)

while queue not empty:
    current = queue.front()
    navigate_to(current)
    scan_surroundings()
    
    for each neighbor not in visited:
        queue.push(neighbor)
        visited.insert(neighbor)
```

### Collision Detection
```
is_safe(pos):
    sphere = create_sphere(pos, drone_radius)
    for each sample_point in sphere:
        if map[sample_point] == OCCUPIED:
            return false
    return true
```

## Known Limitations & Future Improvements

### Current Limitations (Exercise 1)
- Assumes single resolution (no multi-resolution support)
- Simple grid-based exploration (not optimal path planning)
- Lidar returns hits on all beams (no realistic blind spots in Exercise 1)
- No battery management (Exercise 2 feature)
- No recharging stations (Exercise 2 feature)

### Potential Optimizations
- A* pathfinding instead of simple navigation
- Octree spatial partitioning for larger maps
- Adaptive beam density based on environment
- Multi-threaded lidar ray-casting
- Compressed map file format

## Code Organization

```
src/
├── types.h              - mp-units definitions and data structures
├── error_handler.h      - Global error management
├── building_map.h/cpp   - Sparse 3D matrix with quantization
├── lidar_sensor.h/cpp   - Beam geometry and ray-casting
├── position_sensor.h/cpp - Position tracking (perfect mock)
├── movement_driver.h/cpp - Movement with collision detection
├── drone.h/cpp          - Autonomous agent with BFS
├── config.h/cpp         - File parsers for configs
└── main.cpp             - Program entry, I/O, and scoring

Makefile                 - Build system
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

## Conclusion

This design provides a modular, testable architecture for the drone mapper simulation. The separation of concerns (sensors, movement, mapping) allows for easy extension in future assignments, while the strong types and error handling ensure robust, maintainable code.

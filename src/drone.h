#pragma once

#include "types.h"
#include "position_sensor.h"
#include "movement_driver.h"
#include "building_map.h"
#include <cpp_course/MockLidarSensor.h>
#include <memory>
#include <queue>
#include <set>
#include <map>
#include <vector>

class Drone {
public:
    Drone(const DroneConfig& drone_config,
          const LidarConfig& lidar_config,
          const MissionConfig& mission_config,
          BuildingMap& drone_map,
          BuildingMap& reference_map);

    bool execute_mission();
    DroneState get_position() const;
    bool is_mission_complete() const { return mission_complete_; }

private:
    // Declaration order matches initialization order in the constructor.
    DroneConfig   drone_config_;
    MissionConfig mission_config_;
    BuildingMap&  drone_map_;
    BuildingMap&  reference_map_;

    PositionSensor position_sensor_;
    MovementDriver movement_driver_;

    // Adapters bridge the old PositionSensor/BuildingMap types to the
    // cpp_course interfaces that MockLidarSensor requires. They must be
    // declared after the objects they reference so they are destroyed first.
    std::unique_ptr<cpp_course::IPositionSensor> pos_adapter_;
    std::unique_ptr<cpp_course::IMap3D>           map_adapter_;

    cpp_course::MockLidarSensor lidar_sensor_;

    bool                    mission_complete_;
    std::queue<Position>    exploration_queue_;
    std::set<Position>      visited_positions_;
    int                     scan_count_;

    void scan_surroundings();
    bool navigate_to(const Position& target);
    bool navigate_direct(const Position& target);
    std::vector<Position> find_bfs_path(const Position& from, const Position& to) const;
    void queue_neighbors(const Position& current);
    void bfs_exploration();
    Position quantize_to_step(const Position& pos, double step) const;
    Position quantize_position(const Position& pos) const;
    double exploration_step() const;
    double distance_between(const Position& a, const Position& b) const;
};

#ifndef CONFIG_H
#define CONFIG_H

#include "types.h"
#include <string>

/**
 * Configuration file parsers.
 * Handles:
 * - drone_config.txt: Drone capabilities
 * - mission_config.txt: Mission parameters
 * - map_input.txt: Building map for simulation
 */

class ConfigParser {
public:
    /**
     * Parse drone configuration file.
     * Format:
     *   drone_radius: <cm>
     *   max_rotate: <degrees>
     *   max_advance: <cm>
     *   max_elevate: <cm>
     *   lidar_z_min: <cm>
     *   lidar_z_max: <cm>
     *   lidar_d_spacing: <cm>
     *   lidar_fovc: <int>
     */
    static bool parse_drone_config(const std::string& filepath,
                                   DroneConfig& drone_config,
                                   LidarConfig& lidar_config);

    /**
     * Parse mission configuration file.
     * Format:
     *   min_x: <cm>
     *   max_x: <cm>
     *   min_y: <cm>
     *   max_y: <cm>
     *   min_height: <cm>
     *   max_height: <cm>
     *   start_x: <cm>
     *   start_y: <cm>
     *   start_height: <cm>
     *   start_angle: <degrees> (optional, default 0)
     *   resolution_xy: <int> (decimal places)
     *   resolution_z: <int> (decimal places)
     */
    static MissionConfig parse_mission_config(const std::string& filepath);

    /**
     * Parse building map file (input file for simulation).
     * Format:
     *   X Y Z value
     *   X Y Z value
     *   ...
     * Where X, Y, Z are in cm and value is 0 (empty) or 1 (occupied)
     * Uses the mission config to validate ranges.
     */
    static bool parse_map_file(const std::string& filepath, 
                               class BuildingMap& map,
                               const MissionConfig& mission_config);
};

#endif // CONFIG_H

#include "config.h"
#include "building_map.h"
#include "error_handler.h"
#include <fstream>
#include <sstream>
#include <cstdlib>

// Helper function to parse key-value lines
static bool parse_line(const std::string& line, std::string& key, std::string& value) {
    size_t colon_pos = line.find(':');
    if (colon_pos == std::string::npos) {
        return false;
    }
    key = line.substr(0, colon_pos);
    value = line.substr(colon_pos + 1);
    
    // Trim whitespace
    key.erase(0, key.find_first_not_of(" \t"));
    key.erase(key.find_last_not_of(" \t") + 1);
    value.erase(0, value.find_first_not_of(" \t"));
    value.erase(value.find_last_not_of(" \t") + 1);
    
    return !key.empty() && !value.empty();
}

bool ConfigParser::parse_drone_config(const std::string& filepath,
                                        DroneConfig& drone_config,
                                        LidarConfig& lidar_config) {
    // Initialize defaults
    drone_config.drone_radius = Distance{10};
    drone_config.max_rotate = Angle{45};
    drone_config.max_advance = Distance{30};
    drone_config.max_elevate = Distance{30};

    lidar_config.z_min = Distance{20};
    lidar_config.z_max = Distance{120};
    lidar_config.d_spacing = Distance{2.5};
    lidar_config.fovc = 3;
    
    std::ifstream file(filepath);
    
    if (!file.is_open()) {
        ErrorHandler::instance().add_recoverable_error(
            "Cannot open drone_config.txt - using defaults");
        return false;
    }

    std::string line;
    int line_num = 0;

    while (std::getline(file, line)) {
        ++line_num;
        
        // Skip empty lines and comments
        if (line.empty() || line[0] == '#') continue;

        std::string key, value;
        if (!parse_line(line, key, value)) {
            continue;
        }

        try {
            if (key == "drone_radius") {
                drone_config.drone_radius = Distance{std::stod(value)};
            } else if (key == "max_rotate") {
                drone_config.max_rotate = Angle{std::stod(value)};
            } else if (key == "max_advance") {
                drone_config.max_advance = Distance{std::stod(value)};
            } else if (key == "max_elevate") {
                drone_config.max_elevate = Distance{std::stod(value)};
            } else if (key == "lidar_z_min") {
                lidar_config.z_min = Distance{std::stod(value)};
            } else if (key == "lidar_z_max") {
                lidar_config.z_max = Distance{std::stod(value)};
            } else if (key == "lidar_d_spacing") {
                lidar_config.d_spacing = Distance{std::stod(value)};
            } else if (key == "lidar_fovc") {
                lidar_config.fovc = std::stoi(value);
            }
        } catch (const std::exception& e) {
            ErrorHandler::instance().add_recoverable_error(
                "Line " + std::to_string(line_num) + " in drone_config.txt: Invalid value for " + key);
        }
    }

    file.close();
    return true;
}

MissionConfig ConfigParser::parse_mission_config(const std::string& filepath) {
    MissionConfig config{};
    // Set defaults
    config.start_angle = Angle{0};
    config.resolution_xy = 1;
    config.resolution_z = 1;
    config.min_x = Distance{0};
    config.max_x = Distance{1000};
    config.min_y = Distance{0};
    config.max_y = Distance{1000};
    config.min_height = Height{0};
    config.max_height = Height{500};
    config.start_position = {Distance{500}, Distance{500}, Height{100}};
    
    std::ifstream file(filepath);
    
    if (!file.is_open()) {
        ErrorHandler::instance().add_recoverable_error(
            "Cannot open mission_config.txt - using defaults");
        return config;
    }

    std::string line;
    int line_num = 0;

    while (std::getline(file, line)) {
        ++line_num;
        
        if (line.empty() || line[0] == '#') continue;

        std::string key, value;
        if (!parse_line(line, key, value)) {
            continue;
        }

        try {
            if (key == "min_x") {
                config.min_x = Distance{std::stod(value)};
            } else if (key == "max_x") {
                config.max_x = Distance{std::stod(value)};
            } else if (key == "min_y") {
                config.min_y = Distance{std::stod(value)};
            } else if (key == "max_y") {
                config.max_y = Distance{std::stod(value)};
            } else if (key == "min_height") {
                config.min_height = Height{std::stod(value)};
            } else if (key == "max_height") {
                config.max_height = Height{std::stod(value)};
            } else if (key == "start_x") {
                config.start_position.x = Distance{std::stod(value)};
            } else if (key == "start_y") {
                config.start_position.y = Distance{std::stod(value)};
            } else if (key == "start_height") {
                config.start_position.z = Height{std::stod(value)};
            } else if (key == "start_angle") {
                config.start_angle = Angle{std::stod(value)};
            } else if (key == "resolution_xy") {
                config.resolution_xy = std::stoi(value);
            } else if (key == "resolution_z") {
                config.resolution_z = std::stoi(value);
            }
        } catch (const std::exception& e) {
            ErrorHandler::instance().add_recoverable_error(
                "Line " + std::to_string(line_num) + " in mission_config.txt: Invalid value for " + key);
        }
    }

    file.close();
    return config;
}

bool ConfigParser::parse_map_file(const std::string& filepath,
                                  BuildingMap& map,
                                  const MissionConfig& mission_config) {
    std::ifstream file(filepath);
    
    if (!file.is_open()) {
        ErrorHandler::instance().add_recoverable_error(
            "Cannot open map_input.txt");
        return false;
    }

    std::string line;
    int line_num = 0;
    int loaded_count = 0;

    while (std::getline(file, line)) {
        ++line_num;
        
        if (line.empty() || line[0] == '#') continue;

        std::istringstream iss(line);
        double x, y, z;
        int value;

        if (!(iss >> x >> y >> z >> value)) {
            ErrorHandler::instance().add_recoverable_error(
                "Line " + std::to_string(line_num) + " in map_input.txt: Invalid format");
            continue;
        }

        if (value != 0 && value != 1) {
            ErrorHandler::instance().add_recoverable_error(
                "Line " + std::to_string(line_num) + " in map_input.txt: Invalid cell value (must be 0 or 1)");
            continue;
        }

        Position pos{Distance{x}, Distance{y}, Height{z}};
        if (map.set(pos, value)) {
            ++loaded_count;
        }
    }

    file.close();
    return true;
}

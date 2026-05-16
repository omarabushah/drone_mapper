#include "types.h"
#include "drone.h"
#include "building_map.h"
#include "config.h"
#include "error_handler.h"
#include <iostream>
#include <fstream>
#include <filesystem>
#include <cmath>

namespace fs = std::filesystem;

/**
 * Write map to file in format:
 * X Y Z value
 * X Y Z value
 * ...
 */
void write_map_to_file(const std::string& filepath, const BuildingMap& map) {
    std::ofstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "Error: Cannot open " << filepath << " for writing.\n";
        return;
    }

    file << "# Building map\n";
    file << "# X Y Z value\n";

    for (const auto& [pos, value] : map.get_all_cells()) {
        // Only write mapped cells (0 and 1)
        if (value >= 0) {
            file << pos.x.value() << " " 
                 << pos.y.value() << " " 
                 << pos.z.value() << " " 
                 << value << "\n";
        }
    }

    file.close();
}

/**
 * Calculate mapping score comparing output vs input map.
 * Score formula:
 *   - Count correctly mapped cells (same value in both maps)
 *   - Count incorrectly mapped cells (different values)
 *   - Score = (correct / total_cells_in_reference) * 100
 * Note: Unmapped cells (-1) and out-of-bounds (-2) don't count against score
 */
double calculate_score(const BuildingMap& output_map,
                       const BuildingMap& reference_map) {
    
    auto reference_cells = reference_map.get_all_cells();
    
    if (reference_cells.empty()) {
        return 100.0;  // Perfect score if reference is empty
    }

    int correct = 0;
    int total_mapped = 0;

    for (const auto& [pos, ref_value] : reference_cells) {
        if (ref_value < 0) continue;  // Skip unmapped in reference
        
        ++total_mapped;
        int output_value = output_map.get(pos);
        
        // Consider it correct if both are empty (0) or both are occupied (1)
        if ((ref_value == 0 && output_value == 0) ||
            (ref_value == 1 && output_value == 1)) {
            ++correct;
        }
    }

    if (total_mapped == 0) {
        return 100.0;
    }

    return (static_cast<double>(correct) / total_mapped) * 100.0;
}

int main(int argc, char* argv[]) {
    // Determine input/output file path
    std::string file_path = ".";
    if (argc > 1) {
        file_path = argv[1];
    }

    // Ensure path exists
    if (!fs::exists(file_path)) {
        std::cerr << "Error: Path does not exist: " << file_path << "\n";
        return 1;
    }

    std::string drone_config_path = file_path + "/drone_config.txt";
    std::string mission_config_path = file_path + "/mission_config.txt";
    std::string map_input_path = file_path + "/map_input.txt";
    std::string map_output_path = file_path + "/map_output.txt";
    std::string input_errors_path = file_path + "/input_errors.txt";

    std::cout << "=== Drone Mapper Simulation ===\n";
    std::cout << "Loading configuration files...\n";

    // Parse configuration files
    DroneConfig drone_config{};
    LidarConfig lidar_config{};
    ConfigParser::parse_drone_config(drone_config_path, drone_config, lidar_config);
    if (ErrorHandler::instance().has_error()) {
        std::cerr << "Fatal error in drone configuration.\n";
        ErrorHandler::instance().print_final_error();
        return 1;
    }

    MissionConfig mission_config = ConfigParser::parse_mission_config(mission_config_path);
    if (ErrorHandler::instance().has_error()) {
        std::cerr << "Fatal error in mission configuration.\n";
        ErrorHandler::instance().print_final_error();
        return 1;
    }

    // Create building map (for simulation - reference map)
    BuildingMap reference_map(mission_config);
    if (!ConfigParser::parse_map_file(map_input_path, reference_map, mission_config)) {
        if (ErrorHandler::instance().has_error()) {
            std::cerr << "Fatal error loading map input.\n";
            ErrorHandler::instance().print_final_error();
            return 1;
        }
    }

    // Create drone's internal map (what the drone discovers)
    BuildingMap drone_map(mission_config);

    // Create and run drone
    std::cout << "Initializing drone...\n";
    Drone drone(drone_config, lidar_config, mission_config, drone_map, reference_map);

    std::cout << "Executing mapping mission...\n";
    if (!drone.execute_mission()) {
        std::cerr << "Mission failed.\n";
        ErrorHandler::instance().print_final_error();
        return 1;
    }

    // Write output map
    std::cout << "Writing output map...\n";
    write_map_to_file(map_output_path, drone_map);

    // Calculate and display score
    double score = calculate_score(drone_map, reference_map);
    std::cout << "\n=== MAPPING SCORE ===\n";
    std::cout << "Score: " << score << " / 100\n";

    // Write any recoverable errors to file
    ErrorHandler::instance().write_errors_to_file(input_errors_path);
    if (ErrorHandler::instance().error_count() > 0) {
        std::cout << "Recoverable errors recorded in input_errors.txt\n";
    }

    std::cout << "\nSimulation complete.\n";
    return 0;
}

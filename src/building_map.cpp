#include "building_map.h"
#include <cmath>

BuildingMap::BuildingMap(const MissionConfig& config) : config(config) {}

Position BuildingMap::round_to_resolution(const Position& pos) const {
    // Round to the required resolution
    double multiplier_xy = std::pow(10.0, config.resolution_xy);
    double multiplier_z = std::pow(10.0, config.resolution_z);

    auto rounded_x = Distance{std::round(pos.x.value() * multiplier_xy) / multiplier_xy};
    auto rounded_y = Distance{std::round(pos.y.value() * multiplier_xy) / multiplier_xy};
    auto rounded_z = Height{std::round(pos.z.value() * multiplier_z) / multiplier_z};

    return Position{rounded_x, rounded_y, rounded_z};
}

bool BuildingMap::is_within_boundaries(const Position& pos) const {
    return pos.x >= config.min_x && pos.x <= config.max_x &&
           pos.y >= config.min_y && pos.y <= config.max_y &&
           pos.z >= config.min_height && pos.z <= config.max_height;
}

bool BuildingMap::set(const Position& pos, int value) {
    if (!is_within_boundaries(pos)) {
        return false;
    }

    Position rounded = round_to_resolution(pos);
    cells[rounded] = value;
    return true;
}

int BuildingMap::get(const Position& pos) const {
    if (!is_within_boundaries(pos)) {
        return -2;  // Outside boundaries
    }

    Position rounded = round_to_resolution(pos);
    
    auto it = cells.find(rounded);
    if (it != cells.end()) {
        return it->second;
    }

    return -1;  // Not mapped
}

bool BuildingMap::mark_unmappable(const Position& pos) {
    if (!is_within_boundaries(pos)) {
        return false;
    }

    Position rounded = round_to_resolution(pos);
    cells[rounded] = -1;
    return true;
}

std::map<Position, int> BuildingMap::get_all_cells() const {
    return cells;
}

bool BuildingMap::find_occupied_near(const Position& pos, double tolerance_cm, Position& out_pos) const {
    Distance tol_xy{tolerance_cm};
    Height tol_z{tolerance_cm};
    for (const auto& [cell_pos, value] : cells) {
        if (value != 1) continue;
        if ((cell_pos.x - pos.x).abs() <= tol_xy &&
            (cell_pos.y - pos.y).abs() <= tol_xy &&
            (cell_pos.z - pos.z).abs() <= tol_z) {
            out_pos = cell_pos;
            return true;
        }
    }
    return false;
}

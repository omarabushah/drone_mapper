#ifndef BUILDING_MAP_H
#define BUILDING_MAP_H

#include "types.h"
#include <map>
#include <vector>

/**
 * Represents the sparse 3D map of the building.
 * Uses a map to store only mapped cells, reducing memory usage.
 * 
 * Cell values:
 *  0: empty
 *  1: occupied
 * -1: not mapped (couldn't be mapped)
 * -2: outside boundaries
 */
class BuildingMap {
public:
    BuildingMap(const MissionConfig& config);

    /**
     * Set the value at a position.
     * Returns false if position is outside boundaries.
     */
    bool set(const Position& pos, int value);

    /**
     * Get the value at a position.
     * Returns:
     *  -2 if outside boundaries
     *  -1 if inside boundaries but not mapped
     *   0 if empty
     *   1 if occupied
     */
    int get(const Position& pos) const;

    /**
     * Mark a position as unmappable (-1 value).
     * Used when drone couldn't scan a position due to obstacles, etc.
     */
    bool mark_unmappable(const Position& pos);

    /**
     * Get all currently mapped cells.
     */
    std::map<Position, int> get_all_cells() const;

    /**
     * Find an occupied cell near a target position.
     * Returns true and fills out_pos with the exact obstacle coordinate.
     */
    bool find_occupied_near(const Position& pos, double tolerance_cm, Position& out_pos) const;

    /**
     * Get boundaries for validation.
     */
    const MissionConfig& get_config() const { return config; }

private:
    MissionConfig config;
    std::map<Position, int> cells;  // Sparse storage

    bool is_within_boundaries(const Position& pos) const;
    Position round_to_resolution(const Position& pos) const;
};

#endif // BUILDING_MAP_H

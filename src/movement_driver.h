#ifndef MOVEMENT_DRIVER_H
#define MOVEMENT_DRIVER_H

#include "types.h"
#include "position_sensor.h"

/**
 * Mock Movement Driver for the drone.
 * Executes movement commands with collision detection.
 * Enforces maximum movement limits from drone configuration.
 */
class MovementDriver {
public:
    /**
     * Initialize driver with configuration.
     * @param drone_config Configuration with max movement limits
     * @param position_sensor Reference to the drone's position sensor
     * @param building_map Reference to check for collisions
     */
    MovementDriver(const DroneConfig& drone_config,
                   PositionSensor& position_sensor,
                   class BuildingMap& building_map);

    /**
     * Rotate the drone around its vertical axis.
     * @param direction "left" or "right"
     * @param angle Rotation angle (will be clamped to max_rotate)
     * @return true if successful, false if invalid direction
     */
    bool rotate(const std::string& direction, Angle angle);

    /**
     * Move the drone forward/backward in XY plane.
     * @param distance Distance to move (positive = forward, negative = backward)
     * @return true if successful and no collision, false otherwise
     */
    bool advance(Distance distance);

    /**
     * Move the drone up/down.
     * @param distance Distance to move (positive = up, negative = down)
     * @return true if successful and no collision, false otherwise
     */
    bool elevate(Distance distance);

    /**
     * Get current drone state from position sensor.
     */
    DroneState get_current_state() const;

private:
    DroneConfig drone_config;
    PositionSensor& position_sensor;
    class BuildingMap& building_map;

    /**
     * Check if a position is safe (no collision with occupied cells).
     * Uses drone radius to detect collisions.
     */
    bool is_position_safe(const Position& center);

    /**
     * Check a path from current to target for obstacles.
     * Samples the path and checks for collisions.
     */
    bool is_path_safe(const Position& from, const Position& to);
};

#endif // MOVEMENT_DRIVER_H

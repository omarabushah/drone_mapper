#include "movement_driver.h"
#include "building_map.h"
#include <cmath>
#include <algorithm>

const double PI = 3.14159265358979323846;

MovementDriver::MovementDriver(const DroneConfig& drone_config,
                               PositionSensor& position_sensor,
                               BuildingMap& building_map)
    : drone_config(drone_config), 
      position_sensor(position_sensor), 
      building_map(building_map) {}

bool MovementDriver::is_position_safe(const Position& center) {
    // Check a sphere of points around the drone center at radius drone_radius
    double radius = drone_config.drone_radius.value();
    
    // Sample points around the sphere
    int samples = 8;  // 8 samples in each dimension
    for (int i = 0; i < samples; ++i) {
        for (int j = 0; j < samples; ++j) {
            for (int k = 0; k < samples; ++k) {
                double dx = (i - samples / 2.0) / (samples / 2.0) * radius;
                double dy = (j - samples / 2.0) / (samples / 2.0) * radius;
                double dz = (k - samples / 2.0) / (samples / 2.0) * radius;
                
                // Only check points within the sphere
                if (dx*dx + dy*dy + dz*dz > radius*radius) {
                    continue;
                }

                Position check_pos{
                    center.x + Distance{dx},
                    center.y + Distance{dy},
                    center.z + Height{dz}
                };

                int cell = building_map.get(check_pos);
                if (cell == 1) {  // Occupied cell
                    return false;
                }
            }
        }
    }
    return true;
}

bool MovementDriver::is_path_safe(const Position& from, const Position& to) {
    // Sample the path in small steps
    double total_dist = std::sqrt(
        std::pow((to.x - from.x).value(), 2) +
        std::pow((to.y - from.y).value(), 2) +
        std::pow((to.z - from.z).value(), 2)
    );

    if (total_dist < 0.1) {
        return is_position_safe(to);
    }

    int samples = std::max(5, (int)(total_dist / 0.5));  // Sample every 0.5 cm
    for (int i = 0; i <= samples; ++i) {
        double t = static_cast<double>(i) / samples;
        Position check_pos{
            from.x + Distance{(to.x - from.x).value() * t},
            from.y + Distance{(to.y - from.y).value() * t},
            from.z + Height{(to.z - from.z).value() * t}
        };

        if (!is_position_safe(check_pos)) {
            return false;
        }
    }
    return true;
}

bool MovementDriver::rotate(const std::string& direction, Angle angle) {
    if (direction != "left" && direction != "right") {
        return false;
    }

    DroneState current = position_sensor.get_position();
    
    // Clamp angle to maximum
    Angle actual_angle = angle;
    if (actual_angle.value() > drone_config.max_rotate.value()) {
        actual_angle = drone_config.max_rotate;
    } else if (actual_angle.value() < -drone_config.max_rotate.value()) {
        actual_angle = Angle{-drone_config.max_rotate.value()};
    }

    // Apply rotation
    if (direction == "left") {
        current.xy_angle = Angle{current.xy_angle.value() - actual_angle.value()};
    } else {
        current.xy_angle = Angle{current.xy_angle.value() + actual_angle.value()};
    }

    // Normalize angle to 0-360
    while (current.xy_angle.value() < 0) {
        current.xy_angle = Angle{current.xy_angle.value() + 360};
    }
    while (current.xy_angle.value() >= 360) {
        current.xy_angle = Angle{current.xy_angle.value() - 360};
    }

    position_sensor.set_position(current);
    return true;
}

bool MovementDriver::advance(Distance distance) {
    DroneState current = position_sensor.get_position();

    // Clamp distance to maximum
    Distance actual_distance = distance;
    if (actual_distance.value() > drone_config.max_advance.value()) {
        actual_distance = drone_config.max_advance;
    } else if (actual_distance.value() < -drone_config.max_advance.value()) {
        actual_distance = Distance{-drone_config.max_advance.value()};
    }

    // Calculate new position
    double angle_rad = current.xy_angle.value() * PI / 180.0;
    Position new_pos{
        current.center.x + Distance{std::cos(angle_rad) * actual_distance.value()},
        current.center.y + Distance{std::sin(angle_rad) * actual_distance.value()},
        current.center.z
    };

    // Check for collisions
    if (!is_path_safe(current.center, new_pos)) {
        return false;
    }

    current.center = new_pos;
    position_sensor.set_position(current);
    return true;
}

bool MovementDriver::elevate(Distance distance) {
    DroneState current = position_sensor.get_position();

    // Clamp distance to maximum
    Distance actual_distance = distance;
    if (actual_distance.value() > drone_config.max_elevate.value()) {
        actual_distance = drone_config.max_elevate;
    } else if (actual_distance.value() < -drone_config.max_elevate.value()) {
        actual_distance = Distance{-drone_config.max_elevate.value()};
    }

    // Calculate new position
    Position new_pos{
        current.center.x,
        current.center.y,
        current.center.z + Height{actual_distance.value()}
    };

    // Check for collisions
    if (!is_path_safe(current.center, new_pos)) {
        return false;
    }

    current.center = new_pos;
    position_sensor.set_position(current);
    return true;
}

DroneState MovementDriver::get_current_state() const {
    return position_sensor.get_position();
}

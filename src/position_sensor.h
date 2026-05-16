#ifndef POSITION_SENSOR_H
#define POSITION_SENSOR_H

#include "types.h"

/**
 * Mock Position Sensor for the drone.
 * Returns the exact center position and XY-angle of the drone.
 * This is a perfect mock sensor with no noise.
 */
class PositionSensor {
public:
    PositionSensor() = default;

    /**
     * Get current drone state.
     */
    DroneState get_position() const;

    /**
     * Set current drone state (called by movement driver).
     */
    void set_position(const DroneState& state);

private:
    DroneState current_state{{Distance{0}, Distance{0}, Height{0}}, Angle{0}};
};

#endif // POSITION_SENSOR_H

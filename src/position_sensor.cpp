#include "position_sensor.h"

DroneState PositionSensor::get_position() const {
    return current_state;
}

void PositionSensor::set_position(const DroneState& state) {
    current_state = state;
}

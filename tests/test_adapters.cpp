// Tests for the PosAdapter and MapAdapter conversion logic used in drone.cpp.
//
// Because both adapters live in drone.cpp's anonymous namespace they cannot be
// imported directly. Instead each test replicates the exact conversion
// expression from drone.cpp and asserts its correctness. Any change to the
// adapter implementation must be reflected here.

#include <gtest/gtest.h>

#include "building_map.h"
#include "position_sensor.h"
#include "types.h"

#include <cpp_course/Units.h>

using namespace cpp_course;

// ── Helpers ───────────────────────────────────────────────────────────────────

// Mirrors PosAdapter::position() from drone.cpp
static Position3D adapt_position(const PositionSensor& sensor) {
    DroneState st = sensor.get_position();
    return {
        st.center.x.value() * x_extent[cm],
        st.center.y.value() * y_extent[cm],
        st.center.z.value() * z_extent[cm],
    };
}

// Mirrors PosAdapter::heading() from drone.cpp
static Orientation adapt_heading(const PositionSensor& sensor) {
    DroneState st = sensor.get_position();
    return {
        HorizontalAngle{st.xy_angle.value() * deg},
        Altitude{0.0 * deg},
    };
}

// Mirrors MapAdapter::get() from drone.cpp
static int adapt_map_get(const BuildingMap& map, const Position3D& pos) {
    Position old_pos{
        Distance{pos.x.force_numerical_value_in(cm)},
        Distance{pos.y.force_numerical_value_in(cm)},
        Height{  pos.z.force_numerical_value_in(cm)},
    };
    return map.get(old_pos) == 1 ? 1 : 0;
}

static MissionConfig default_mission() {
    return {
        Distance{0.0}, Distance{500.0},
        Distance{0.0}, Distance{500.0},
        Height{0.0},   Height{300.0},
        Position{Distance{250.0}, Distance{250.0}, Height{100.0}},
        Angle{0.0},
        0, 0  // resolution 1 cm / 1 cm
    };
}

// ── PosAdapter ────────────────────────────────────────────────────────────────

TEST(PosAdapter, PositionXConversion) {
    PositionSensor sensor;
    sensor.set_position({Position{Distance{42.0}, Distance{0.0}, Height{0.0}}, Angle{0.0}});
    auto p = adapt_position(sensor);
    EXPECT_DOUBLE_EQ(p.x.force_numerical_value_in(cm), 42.0);
}

TEST(PosAdapter, PositionYConversion) {
    PositionSensor sensor;
    sensor.set_position({Position{Distance{0.0}, Distance{17.5}, Height{0.0}}, Angle{0.0}});
    auto p = adapt_position(sensor);
    EXPECT_DOUBLE_EQ(p.y.force_numerical_value_in(cm), 17.5);
}

TEST(PosAdapter, PositionZConversion) {
    PositionSensor sensor;
    sensor.set_position({Position{Distance{0.0}, Distance{0.0}, Height{100.0}}, Angle{0.0}});
    auto p = adapt_position(sensor);
    EXPECT_DOUBLE_EQ(p.z.force_numerical_value_in(cm), 100.0);
}

TEST(PosAdapter, PositionAllAxes) {
    PositionSensor sensor;
    sensor.set_position({Position{Distance{10.0}, Distance{20.0}, Height{30.0}}, Angle{0.0}});
    auto p = adapt_position(sensor);
    EXPECT_DOUBLE_EQ(p.x.force_numerical_value_in(cm), 10.0);
    EXPECT_DOUBLE_EQ(p.y.force_numerical_value_in(cm), 20.0);
    EXPECT_DOUBLE_EQ(p.z.force_numerical_value_in(cm), 30.0);
}

TEST(PosAdapter, HeadingHorizontalConversion) {
    PositionSensor sensor;
    sensor.set_position({Position{Distance{0.0}, Distance{0.0}, Height{0.0}}, Angle{45.0}});
    auto h = adapt_heading(sensor);
    EXPECT_DOUBLE_EQ(h.horizontal.numerical_value_in(deg), 45.0);
}

TEST(PosAdapter, HeadingAltitudeIsAlwaysZero) {
    // The drone has no pitch/roll; altitude component is always 0.
    PositionSensor sensor;
    sensor.set_position({Position{Distance{0.0}, Distance{0.0}, Height{0.0}}, Angle{90.0}});
    auto h = adapt_heading(sensor);
    EXPECT_DOUBLE_EQ(h.altitude.numerical_value_in(deg), 0.0);
}

TEST(PosAdapter, DefaultSensorGivesOriginZeroHeading) {
    PositionSensor sensor;   // default state: origin, angle=0
    auto p = adapt_position(sensor);
    auto h = adapt_heading(sensor);
    EXPECT_DOUBLE_EQ(p.x.force_numerical_value_in(cm), 0.0);
    EXPECT_DOUBLE_EQ(p.y.force_numerical_value_in(cm), 0.0);
    EXPECT_DOUBLE_EQ(p.z.force_numerical_value_in(cm), 0.0);
    EXPECT_DOUBLE_EQ(h.horizontal.numerical_value_in(deg), 0.0);
}

// ── MapAdapter ────────────────────────────────────────────────────────────────

TEST(MapAdapter, OccupiedCellReturnsOne) {
    BuildingMap map(default_mission());
    map.set(Position{Distance{100.0}, Distance{100.0}, Height{100.0}}, 1);

    auto q = Position3D{100.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    EXPECT_EQ(adapt_map_get(map, q), 1);
}

TEST(MapAdapter, EmptyCellReturnsZero) {
    BuildingMap map(default_mission());
    map.set(Position{Distance{100.0}, Distance{100.0}, Height{100.0}}, 0);

    auto q = Position3D{100.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    EXPECT_EQ(adapt_map_get(map, q), 0);
}

TEST(MapAdapter, UnmappedCellReturnsZero) {
    // BuildingMap returns -1 for unmapped cells; adapter collapses that to 0.
    BuildingMap map(default_mission());

    auto q = Position3D{200.0 * x_extent[cm], 200.0 * y_extent[cm], 100.0 * z_extent[cm]};
    EXPECT_EQ(adapt_map_get(map, q), 0);
}

TEST(MapAdapter, OutOfBoundsCellReturnsZero) {
    // BuildingMap returns -2 for OOB cells; adapter collapses that to 0.
    BuildingMap map(default_mission());

    auto q = Position3D{-10.0 * x_extent[cm], -10.0 * y_extent[cm], -10.0 * z_extent[cm]};
    EXPECT_EQ(adapt_map_get(map, q), 0);
}

TEST(MapAdapter, PositionConversionRoundTrip) {
    // Set a cell using old Position and retrieve it through the adapter path.
    BuildingMap map(default_mission());
    map.set(Position{Distance{50.0}, Distance{75.0}, Height{150.0}}, 1);

    // Same coordinates expressed as Position3D
    auto q = Position3D{50.0 * x_extent[cm], 75.0 * y_extent[cm], 150.0 * z_extent[cm]};
    EXPECT_EQ(adapt_map_get(map, q), 1);
}

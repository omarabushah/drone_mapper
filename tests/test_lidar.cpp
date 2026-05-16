// Unit tests for cpp_course::MockLidarSensor and cpp_course::LidarConfig.
//
// Test geometry convention (matches mp-units trig and the old xy_angle field):
//   angle  0° → +X axis (east)
//   angle 90° → +Y axis (south / clockwise from east)
//
// Ray march starts at step (0.1 cm), not beam_length_min.
// beam_length_min only controls whether a hit returns distance or 0.

#include <gtest/gtest.h>

#include <cpp_course/MockLidarSensor.h>

#include <cmath>
#include <vector>

using namespace cpp_course;

// ── Lightweight test doubles ──────────────────────────────────────────────────

// Spherical obstacle cloud: get() returns 1 if the queried point is within
// `radius` cm of any added obstacle.
class StubMap final : public IMap3D {
public:
    void add(double x_cm, double y_cm, double z_cm, double radius_cm = 1.5) {
        obstacles_.push_back({x_cm, y_cm, z_cm, radius_cm});
    }

    [[nodiscard]] int get(const Position3D& pos) const override {
        double px = pos.x.force_numerical_value_in(cm);
        double py = pos.y.force_numerical_value_in(cm);
        double pz = pos.z.force_numerical_value_in(cm);
        for (const auto& o : obstacles_) {
            double dx = px - o.x, dy = py - o.y, dz = pz - o.z;
            if (std::sqrt(dx*dx + dy*dy + dz*dz) <= o.r) return 1;
        }
        return 0;
    }

private:
    struct Sphere { double x, y, z, r; };
    std::vector<Sphere> obstacles_;
};

// Fixed position + heading sensor.
class StubPos final : public IPositionSensor {
public:
    StubPos(double x_cm, double y_cm, double z_cm,
            double horiz_deg, double alt_deg = 0.0)
        : pos_{x_cm * x_extent[cm], y_cm * y_extent[cm], z_cm * z_extent[cm]},
          heading_{HorizontalAngle{horiz_deg * deg}, Altitude{alt_deg * deg}} {}

    [[nodiscard]] Position3D  position() const override { return pos_; }
    [[nodiscard]] Orientation heading()  const override { return heading_; }

private:
    Position3D  pos_;
    Orientation heading_;
};

// Helper so tests don't repeat boilerplate.
LidarConfig make_cfg(double min_cm, double max_cm,
                     double spacing_cm, std::size_t circles) {
    return {PhysicalLength{min_cm    * cm},
            PhysicalLength{max_cm    * cm},
            PhysicalLength{spacing_cm * cm},
            circles};
}

// ── LidarConfig ───────────────────────────────────────────────────────────────

TEST(LidarConfig, FieldsRoundTrip) {
    auto cfg = make_cfg(20.0, 150.0, 5.0, 3);
    EXPECT_DOUBLE_EQ(cfg.beam_length_min.numerical_value_in(cm), 20.0);
    EXPECT_DOUBLE_EQ(cfg.beam_length_max.numerical_value_in(cm), 150.0);
    EXPECT_DOUBLE_EQ(cfg.circle_spacing.numerical_value_in(cm),   5.0);
    EXPECT_EQ(cfg.fov_circles, 3u);
}

TEST(LidarConfig, DefaultInitIsZero) {
    LidarConfig cfg{};
    EXPECT_EQ(cfg.fov_circles, 0u);
    EXPECT_DOUBLE_EQ(cfg.beam_length_min.numerical_value_in(cm), 0.0);
}

// ── MockLidarSensor — config accessor ────────────────────────────────────────

TEST(MockLidarSensor, ConfigAccessorReturnsConstructedConfig) {
    StubMap map; StubPos pos(0, 0, 0, 0);
    auto cfg = make_cfg(20, 150, 5, 2);
    MockLidarSensor lidar(cfg, map, pos);

    EXPECT_EQ(lidar.config().fov_circles, 2u);
    EXPECT_DOUBLE_EQ(lidar.config().beam_length_min.numerical_value_in(cm), 20.0);
    EXPECT_DOUBLE_EQ(lidar.config().beam_length_max.numerical_value_in(cm), 150.0);
    EXPECT_DOUBLE_EQ(lidar.config().circle_spacing.numerical_value_in(cm),   5.0);
}

// ── MockLidarSensor — zero circles ───────────────────────────────────────────

TEST(MockLidarSensor, ZeroCirclesAlwaysEmpty) {
    StubMap map; map.add(50, 0, 0);
    StubPos pos(0, 0, 0, 0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 0), map, pos);

    EXPECT_TRUE(lidar.scan(Orientation{0.0 * deg, 0.0 * deg}).empty());
}

// ── MockLidarSensor — empty map ───────────────────────────────────────────────

TEST(MockLidarSensor, EmptyMapProducesNoHits) {
    StubMap map;   // no obstacles
    StubPos pos(0, 0, 0, 0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    EXPECT_TRUE(lidar.scan(Orientation{0.0 * deg, 0.0 * deg}).empty());
}

// ── MockLidarSensor — hit detection ──────────────────────────────────────────

TEST(MockLidarSensor, ObstacleDirectlyAheadReturnsOneHit) {
    // Drone faces east (0°). Obstacle at x=80, y=0 (east, in range).
    StubMap map; map.add(80, 0, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    auto hits = lidar.scan(Orientation{0.0 * deg, 0.0 * deg});
    ASSERT_EQ(hits.size(), 1u);
    double d = hits[0].distance.numerical_value_in(cm);
    EXPECT_GT(d, 0.0);
    EXPECT_NEAR(d, 80.0, 2.0);   // within 2 cm of ray-march step accuracy
}

TEST(MockLidarSensor, ObstacleOutOfRangeProducesNoHit) {
    StubMap map; map.add(200, 0, 0);   // 200 cm, max is 150 cm
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    EXPECT_TRUE(lidar.scan(Orientation{0.0 * deg, 0.0 * deg}).empty());
}

TEST(MockLidarSensor, ObstacleBehindDroneNotScanned) {
    // Obstacle is at x=-80 (west); drone faces east (0°) → no hit.
    StubMap map; map.add(-80, 0, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    EXPECT_TRUE(lidar.scan(Orientation{0.0 * deg, 0.0 * deg}).empty());
}

TEST(MockLidarSensor, TooCloseObstacleReturnsZeroDistance) {
    // Obstacle at 5 cm, inside beam_length_min of 20 cm → distance returned is 0.
    StubMap map; map.add(5, 0, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    auto hits = lidar.scan(Orientation{0.0 * deg, 0.0 * deg});
    ASSERT_EQ(hits.size(), 1u);
    EXPECT_DOUBLE_EQ(hits[0].distance.numerical_value_in(cm), 0.0);
}

// ── MockLidarSensor — scan orientation ───────────────────────────────────────

TEST(MockLidarSensor, ScanOffsetFindsOffAxisObstacle) {
    // Drone faces east (0°). Obstacle is at y=80 (south, +Y).
    // Scanning at 0° offset misses it; scanning at +90° offset hits it.
    StubMap map; map.add(0, 80, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    EXPECT_TRUE(lidar.scan(Orientation{  0.0 * deg, 0.0 * deg}).empty());

    auto hits = lidar.scan(Orientation{90.0 * deg, 0.0 * deg});
    ASSERT_EQ(hits.size(), 1u);
    EXPECT_GT(hits[0].distance.numerical_value_in(cm), 0.0);
}

TEST(MockLidarSensor, ReturnedHitAngleMatchesScanOrientation) {
    // Scan at +90° offset; returned hit.angle.horizontal should be ≈ 90°
    // (relative to sensor heading, which is what MockLidarSensor promises).
    StubMap map; map.add(0, 80, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    auto hits = lidar.scan(Orientation{90.0 * deg, 0.0 * deg});
    ASSERT_EQ(hits.size(), 1u);
    double horiz = hits[0].angle.horizontal.numerical_value_in(deg);
    EXPECT_NEAR(horiz, 90.0, 1.0);
}

TEST(MockLidarSensor, SensorHeadingRotatesWorldFrame) {
    // Drone faces south (90°). Obstacle is at y=80 (south, +Y direction).
    // Scanning at relative 0° should trace south and hit it.
    StubMap map; map.add(0, 80, 0);
    StubPos pos(0, 0, 0, 90.0);  // heading = 90° (south)
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    auto hits = lidar.scan(Orientation{0.0 * deg, 0.0 * deg});
    ASSERT_EQ(hits.size(), 1u);
    EXPECT_GT(hits[0].distance.numerical_value_in(cm), 0.0);
}

// ── MockLidarSensor — beam circles ───────────────────────────────────────────

TEST(MockLidarSensor, MoreCirclesProduceMoreHitsWithObstaclesAroundOrigin) {
    // Place obstacles all around at 60 cm so most beams hit regardless of direction.
    StubMap map;
    for (int a = 0; a < 360; a += 10) {
        double r = a * M_PI / 180.0;
        map.add(60.0 * std::cos(r), 60.0 * std::sin(r), 0.0, 4.0);
    }
    StubPos pos(0, 0, 0, 0.0);

    MockLidarSensor l1(make_cfg(20, 150, 5, 1), map, pos);
    MockLidarSensor l2(make_cfg(20, 150, 5, 2), map, pos);

    // Circle 0: 1 beam. Circle 1 adds 4 beams. l2 must have at least as many hits.
    EXPECT_GE(l2.scan(Orientation{0.0 * deg, 0.0 * deg}).size(),
              l1.scan(Orientation{0.0 * deg, 0.0 * deg}).size());
}

TEST(MockLidarSensor, Circle0HasExactlyOneBeam) {
    // With fov_circles=1 there is exactly 1 beam (the center).
    // Obstacle only straight ahead → exactly 1 hit.
    StubMap map; map.add(60, 0, 0);
    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 1), map, pos);

    auto hits = lidar.scan(Orientation{0.0 * deg, 0.0 * deg});
    EXPECT_EQ(hits.size(), 1u);
}

TEST(MockLidarSensor, Circle1HasFiveBeamsTotal) {
    // fov_circles=2 → circle 0 (1 beam) + circle 1 (4 beams) = 5 total.
    // The circle-1 beams include ±altitude offsets (~7°), so obstacles must
    // cover the full sphere surface, not just a planar ring.
    StubMap map;
    for (int h = 0; h < 360; h += 2)
        for (int a = -90; a <= 90; a += 2) {
            double hr = h * M_PI / 180.0, ar = a * M_PI / 180.0;
            map.add(60.0 * std::cos(ar) * std::cos(hr),
                    60.0 * std::cos(ar) * std::sin(hr),
                    60.0 * std::sin(ar), 4.0);
        }

    StubPos pos(0, 0, 0, 0.0);
    MockLidarSensor lidar(make_cfg(20, 150, 5, 2), map, pos);

    auto hits = lidar.scan(Orientation{0.0 * deg, 0.0 * deg});
    EXPECT_EQ(hits.size(), 5u);
}

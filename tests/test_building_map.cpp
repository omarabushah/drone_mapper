// Unit tests for BuildingMap — the concrete IMap3D implementation.

#include <gtest/gtest.h>

#include "building_map.h"
#include "types.h"

static MissionConfig make_mission(double max_xy = 500.0, double max_z = 300.0) {
    return {
        Distance{0.0}, Distance{max_xy},
        Distance{0.0}, Distance{max_xy},
        Height{0.0},   Height{max_z},
        Position{Distance{max_xy / 2}, Distance{max_xy / 2}, Height{max_z / 2}},
        Angle{0.0},
        0, 0   // 1 cm resolution on all axes
    };
}

// ── Boundary / initial state ──────────────────────────────────────────────────

TEST(BuildingMap, UnmappedInBoundsCellReturnsMinusOne) {
    BuildingMap map(make_mission());
    EXPECT_EQ(map.get(Position{Distance{10.0}, Distance{10.0}, Height{100.0}}), -1);
}

TEST(BuildingMap, OutOfBoundsNegativeReturnsMinusTwo) {
    BuildingMap map(make_mission());
    EXPECT_EQ(map.get(Position{Distance{-1.0}, Distance{-1.0}, Height{-1.0}}), -2);
}

TEST(BuildingMap, OutOfBoundsPositiveReturnsMinusTwo) {
    BuildingMap map(make_mission());
    EXPECT_EQ(map.get(Position{Distance{600.0}, Distance{600.0}, Height{400.0}}), -2);
}

// ── set / get round-trips ─────────────────────────────────────────────────────

TEST(BuildingMap, SetOccupiedThenGetReturnsOne) {
    BuildingMap map(make_mission());
    Position pos{Distance{100.0}, Distance{100.0}, Height{100.0}};
    EXPECT_TRUE(map.set(pos, 1));
    EXPECT_EQ(map.get(pos), 1);
}

TEST(BuildingMap, SetEmptyThenGetReturnsZero) {
    BuildingMap map(make_mission());
    Position pos{Distance{100.0}, Distance{100.0}, Height{100.0}};
    EXPECT_TRUE(map.set(pos, 0));
    EXPECT_EQ(map.get(pos), 0);
}

TEST(BuildingMap, SetOverwritesPreviousValue) {
    BuildingMap map(make_mission());
    Position pos{Distance{100.0}, Distance{100.0}, Height{100.0}};
    map.set(pos, 1);
    map.set(pos, 0);
    EXPECT_EQ(map.get(pos), 0);
}

TEST(BuildingMap, SetOutOfBoundsReturnsFalse) {
    BuildingMap map(make_mission());
    Position pos{Distance{-50.0}, Distance{-50.0}, Height{-50.0}};
    EXPECT_FALSE(map.set(pos, 1));
}

// ── get_all_cells ─────────────────────────────────────────────────────────────

TEST(BuildingMap, GetAllCellsIncludesSetCells) {
    BuildingMap map(make_mission());
    Position a{Distance{10.0}, Distance{20.0}, Height{30.0}};
    Position b{Distance{40.0}, Distance{50.0}, Height{60.0}};
    map.set(a, 1);
    map.set(b, 0);

    auto cells = map.get_all_cells();
    EXPECT_EQ(cells.count(a), 1u);
    EXPECT_EQ(cells.count(b), 1u);
    EXPECT_EQ(cells.at(a), 1);
    EXPECT_EQ(cells.at(b), 0);
}

TEST(BuildingMap, EmptyMapHasNoCells) {
    BuildingMap map(make_mission());
    EXPECT_TRUE(map.get_all_cells().empty());
}

// ── find_occupied_near ────────────────────────────────────────────────────────

TEST(BuildingMap, FindOccupiedNearHitsWhenCellIsOccupied) {
    BuildingMap map(make_mission());
    Position occupied{Distance{100.0}, Distance{100.0}, Height{100.0}};
    map.set(occupied, 1);

    Position out{};
    EXPECT_TRUE(map.find_occupied_near(occupied, 1.0, out));
}

TEST(BuildingMap, FindOccupiedNearMissesWhenCellIsEmpty) {
    BuildingMap map(make_mission());
    Position empty_pos{Distance{200.0}, Distance{200.0}, Height{100.0}};

    Position out{};
    EXPECT_FALSE(map.find_occupied_near(empty_pos, 1.0, out));
}

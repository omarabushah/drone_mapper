#include "drone.h"
#include "error_handler.h"
#include <cmath>
#include <iostream>
#include <algorithm>

const double PI = 3.14159265358979323846;

namespace {

// Converts the old LidarConfig (types.h) to cpp_course::LidarConfig.
cpp_course::LidarConfig to_cpp_course(const LidarConfig& c) {
    using namespace cpp_course;
    return {
        PhysicalLength{c.z_min.value()      * cm},
        PhysicalLength{c.z_max.value()      * cm},
        PhysicalLength{c.d_spacing.value()  * cm},
        static_cast<std::size_t>(c.fovc),
    };
}

// Bridges PositionSensor → cpp_course::IPositionSensor.
class PosAdapter final : public cpp_course::IPositionSensor {
public:
    explicit PosAdapter(const PositionSensor& s) : sensor_(s) {}

    [[nodiscard]] cpp_course::Position3D position() const override {
        DroneState st = sensor_.get_position();
        return {
            st.center.x.value() * cpp_course::x_extent[cpp_course::cm],
            st.center.y.value() * cpp_course::y_extent[cpp_course::cm],
            st.center.z.value() * cpp_course::z_extent[cpp_course::cm],
        };
    }

    [[nodiscard]] cpp_course::Orientation heading() const override {
        DroneState st = sensor_.get_position();
        return {
            cpp_course::HorizontalAngle{st.xy_angle.value() * cpp_course::deg},
            cpp_course::Altitude{0.0 * cpp_course::deg},
        };
    }

private:
    const PositionSensor& sensor_;
};

// Bridges BuildingMap → cpp_course::IMap3D.
// Returns 1 for occupied cells, 0 for everything else (empty, unknown, OOB).
class MapAdapter final : public cpp_course::IMap3D {
public:
    explicit MapAdapter(const BuildingMap& m) : map_(m) {}

    [[nodiscard]] int get(const cpp_course::Position3D& pos) const override {
        Position old_pos{
            Distance{pos.x.force_numerical_value_in(cpp_course::cm)},
            Distance{pos.y.force_numerical_value_in(cpp_course::cm)},
            Height{  pos.z.force_numerical_value_in(cpp_course::cm)},
        };
        return map_.get(old_pos) == 1 ? 1 : 0;
    }

private:
    const BuildingMap& map_;
};

} // namespace

Drone::Drone(const DroneConfig& drone_config,
             const LidarConfig& lidar_config,
             const MissionConfig& mission_config,
             BuildingMap& drone_map,
             BuildingMap& reference_map)
    : drone_config_(drone_config),
      mission_config_(mission_config),
      drone_map_(drone_map),
      reference_map_(reference_map),
      position_sensor_(),
      movement_driver_(drone_config, position_sensor_, drone_map_),
      pos_adapter_(std::make_unique<PosAdapter>(position_sensor_)),
      map_adapter_(std::make_unique<MapAdapter>(reference_map_)),
      lidar_sensor_(to_cpp_course(lidar_config), *map_adapter_, *pos_adapter_),
      mission_complete_(false),
      scan_count_(0) {
    DroneState initial_state{mission_config_.start_position, mission_config_.start_angle};
    position_sensor_.set_position(initial_state);
}

double Drone::distance_between(const Position& a, const Position& b) const {
    double dx = (b.x - a.x).value();
    double dy = (b.y - a.y).value();
    double dz = (b.z - a.z).value();
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

double Drone::exploration_step() const {
    return 2.0 * drone_config_.drone_radius.value();
}

Position Drone::quantize_to_step(const Position& pos, double step) const {
    return Position{
        Distance{std::round(pos.x.value() / step) * step},
        Distance{std::round(pos.y.value() / step) * step},
        Height{  std::round(pos.z.value() / step) * step},
    };
}

Position Drone::quantize_position(const Position& pos) const {
    double grid_size = std::pow(10.0, -mission_config_.resolution_xy);
    double gz        = std::pow(10.0, -mission_config_.resolution_z);
    return Position{
        Distance{std::round(pos.x.value() / grid_size) * grid_size},
        Distance{std::round(pos.y.value() / grid_size) * grid_size},
        Height{  std::round(pos.z.value() / gz)        * gz},
    };
}

void Drone::scan_surroundings() {
    using namespace cpp_course;
    DroneState current = get_position();

    for (int horiz = 0; horiz < 360; horiz += 45) {
        for (double alt : {-45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0}) {
            Orientation scan_ori{
                HorizontalAngle{static_cast<double>(horiz) * deg},
                Altitude{alt * deg},
            };
            ScanResults hits = lidar_sensor_.scan(scan_ori);
            ++scan_count_;

            for (const auto& hit : hits) {
                double dist_cm = hit.distance.numerical_value_in(cm);
                if (dist_cm <= 0.0) continue;  // too-close return, skip

                // hit.angle is relative to sensor heading; add heading to get world angle.
                double world_horiz_deg = hit.angle.horizontal.numerical_value_in(deg)
                                       + current.xy_angle.value();
                double world_alt_deg   = hit.angle.altitude.numerical_value_in(deg);
                double horiz_rad       = world_horiz_deg * PI / 180.0;
                double alt_rad         = world_alt_deg   * PI / 180.0;
                double cos_alt         = std::cos(alt_rad);

                Position hit_pos{
                    current.center.x + Distance{cos_alt * std::cos(horiz_rad) * dist_cm},
                    current.center.y + Distance{cos_alt * std::sin(horiz_rad) * dist_cm},
                    current.center.z + Height{  std::sin(alt_rad)             * dist_cm},
                };
                drone_map_.set(hit_pos, 1);
            }
        }
    }
}

void Drone::queue_neighbors(const Position& current) {
    double step = exploration_step();

    std::vector<Position> neighbors{
        {current.x + Distance{step}, current.y, current.z},
        {current.x - Distance{step}, current.y, current.z},
        {current.x, current.y + Distance{step}, current.z},
        {current.x, current.y - Distance{step}, current.z},
    };

    for (const auto& neighbor : neighbors) {
        if (visited_positions_.find(neighbor) != visited_positions_.end()) continue;
        int cell = drone_map_.get(neighbor);
        if (cell == -2 || cell == 1) continue;
        visited_positions_.insert(neighbor);
        exploration_queue_.push(neighbor);
    }
}

std::vector<Position> Drone::find_bfs_path(const Position& from, const Position& to) const {
    double step   = exploration_step();
    Position qfrom = quantize_to_step(from, step);
    Position qto   = quantize_to_step(to,   step);

    if (qfrom == qto) return {};

    std::map<Position, Position> parent;
    std::queue<Position> q;
    std::set<Position>   seen;

    q.push(qfrom);
    seen.insert(qfrom);
    parent.emplace(qfrom, qfrom);

    const int max_nodes = 20000;
    int visited = 0;

    while (!q.empty() && visited < max_nodes) {
        Position curr = q.front();
        q.pop();
        ++visited;

        if (curr == qto) {
            std::vector<Position> path;
            for (Position p = curr; !(p == qfrom); p = parent.at(p))
                path.push_back(p);
            std::reverse(path.begin(), path.end());
            return path;
        }

        std::vector<Position> neighbors{
            {curr.x + Distance{step}, curr.y, curr.z},
            {curr.x - Distance{step}, curr.y, curr.z},
            {curr.x, curr.y + Distance{step}, curr.z},
            {curr.x, curr.y - Distance{step}, curr.z},
            {curr.x, curr.y, curr.z + Height{step}},
            {curr.x, curr.y, curr.z - Height{step}},
        };

        for (const auto& nb : neighbors) {
            if (seen.find(nb) != seen.end()) continue;
            int cell = drone_map_.get(nb);
            if (cell == -2 || cell == 1) continue;
            seen.insert(nb);
            parent.emplace(nb, curr);
            q.push(nb);
        }
    }

    return {};
}

bool Drone::navigate_direct(const Position& target) {
    DroneState current = get_position();
    double dist = distance_between(current.center, target);
    const double move_step  = 5.0;
    const int   max_attempts = static_cast<int>(dist / move_step * 3.0) + 60;
    int attempts = 0;

    while (distance_between(current.center, target) > 2.0 && attempts < max_attempts) {
        double dx = (target.x - current.center.x).value();
        double dy = (target.y - current.center.y).value();
        double dz = (target.z - current.center.z).value();

        if (std::abs(dx) > 1.0 || std::abs(dy) > 1.0) {
            double target_angle = std::atan2(dy, dx) * 180.0 / PI;
            double angle_diff   = target_angle - current.xy_angle.value();
            while (angle_diff >  180) angle_diff -= 360;
            while (angle_diff < -180) angle_diff += 360;

            if (std::abs(angle_diff) > 5) {
                std::string direction = angle_diff > 0 ? "right" : "left";
                Angle rotate_angle{std::min(std::abs(angle_diff), 10.0)};
                if (!movement_driver_.rotate(direction, rotate_angle)) return false;
            } else {
                Distance advance_dist{std::min(move_step, std::sqrt(dx*dx + dy*dy))};
                if (!movement_driver_.advance(advance_dist)) return false;
            }
        } else if (std::abs(dz) > 1.0) {
            Distance elevate_dist{(dz > 0 ? 1 : -1) * std::min(move_step, std::abs(dz))};
            if (!movement_driver_.elevate(elevate_dist)) return false;
        }

        current = get_position();
        ++attempts;
    }

    return distance_between(current.center, target) <= 2.0;
}

bool Drone::navigate_to(const Position& target) {
    double dist = distance_between(get_position().center, target);
    if (dist <= 2.0) return true;

    if (dist <= exploration_step() * 1.5) {
        return navigate_direct(target);
    }

    std::vector<Position> path = find_bfs_path(get_position().center, target);

    if (path.empty()) {
        return navigate_direct(target);
    }

    for (const auto& waypoint : path) {
        if (!navigate_direct(waypoint)) return false;
    }
    return true;
}

void Drone::bfs_exploration() {
    Position start = quantize_to_step(get_position().center, exploration_step());
    visited_positions_.insert(start);
    exploration_queue_.push(start);

    while (!exploration_queue_.empty() && !mission_complete_) {
        Position current = exploration_queue_.front();
        exploration_queue_.pop();

        if (!navigate_to(current)) {
            queue_neighbors(current);
            continue;
        }

        scan_surroundings();
        queue_neighbors(current);
    }
}

DroneState Drone::get_position() const {
    return position_sensor_.get_position();
}

bool Drone::execute_mission() {
    std::cout << "Starting autonomous mapping mission...\n";
    std::cout << "Initial position: ("
              << get_position().center.x << ", "
              << get_position().center.y << ", "
              << get_position().center.z << ")\n";

    scan_surroundings();
    bfs_exploration();

    std::cout << "Mapping mission complete.\n";
    std::cout << "Total scans performed: "      << scan_count_              << "\n";
    std::cout << "Total positions explored: "   << visited_positions_.size() << "\n";

    return true;
}

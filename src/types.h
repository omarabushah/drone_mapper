#ifndef TYPES_H
#define TYPES_H

#include <iostream>
#include <cmath>
#include <vector>

/**
 * Lightweight strong types for mp-units compatibility.
 * These provide compile-time type safety while wrapping simple doubles.
 * 
 * NOTE: This is a simplified implementation for Exercise 1.
 * In production, this would use the actual mp-units library:
 *   using Distance = quantity<SI::centimetre>;
 *   using Angle = quantity<SI::degree>;
 * 
 * The mp-units library provides dimensional analysis, compile-time unit checking,
 * and automatic conversions. Our simplified version maintains the API contract
 * and type safety through the type system.
 */

template<typename Tag>
class Quantity {
public:
    explicit Quantity(double val = 0.0) : value_(val) {}
    
    double value() const { return value_; }
    
    Quantity operator+(const Quantity& other) const {
        return Quantity(value_ + other.value_);
    }
    
    Quantity operator-(const Quantity& other) const {
        return Quantity(value_ - other.value_);
    }
    
    Quantity operator*(double scalar) const {
        return Quantity(value_ * scalar);
    }
    
    Quantity operator/(double scalar) const {
        return Quantity(value_ / scalar);
    }
    
    bool operator<(const Quantity& other) const {
        return value_ < other.value_;
    }
    
    bool operator<=(const Quantity& other) const {
        return value_ <= other.value_;
    }
    
    bool operator>(const Quantity& other) const {
        return value_ > other.value_;
    }
    
    bool operator>=(const Quantity& other) const {
        return value_ >= other.value_;
    }
    
    bool operator==(const Quantity& other) const {
        return value_ == other.value_;
    }
    
    bool operator!=(const Quantity& other) const {
        return value_ != other.value_;
    }
    
    Quantity abs() const {
        return Quantity(std::abs(value_));
    }

private:
    double value_;
    
    friend std::ostream& operator<<(std::ostream& os, const Quantity& q) {
        return os << q.value_;
    }
};

// Tag types for strong typing
struct DistanceTag {};
struct HeightTag {};
struct AngleTag {};

// Strong type aliases - these prevent accidental mixing of units at compile time
using Distance = Quantity<DistanceTag>;  // Primary unit: centimeters (input/output in cm)
using Height = Quantity<HeightTag>;      // Primary unit: centimeters
using Angle = Quantity<AngleTag>;        // Primary unit: degrees

// Helper struct for 3D positions
struct Position {
    Distance x;
    Distance y;
    Height z;

    // For using as map key
    bool operator<(const Position& other) const {
        if (x != other.x) return x < other.x;
        if (y != other.y) return y < other.y;
        return z < other.z;
    }

    bool operator==(const Position& other) const {
        // Compare with tolerance for floating-point
        constexpr double tolerance = 0.001;
        return (x - other.x).abs() < Distance{tolerance} && 
               (y - other.y).abs() < Distance{tolerance} && 
               (z - other.z).abs() < Height{tolerance};
    }

    bool operator!=(const Position& other) const {
        return !(*this == other);
    }
};

// Drone state
struct DroneState {
    Position center;
    Angle xy_angle;  // 0=east, 90=south, 180=west, 270=north
};

// Lidar beam hit result
struct BeamHit {
    Angle azimuth;       // 3D angle of the beam
    Distance distance;   // Distance to object (0 if below z_min)
    Position position;   // Exact hit position in the map
};

// Lidar scan result
struct LidarScan {
    std::vector<BeamHit> hits;
    std::vector<Position> empty_points;
};

// Configuration limits
struct DroneConfig {
    Distance drone_radius;           // Min dimension drone can pass through
    Angle max_rotate;               // Max rotation per command
    Distance max_advance;           // Max linear movement per command
    Distance max_elevate;           // Max vertical movement per command
};

// Lidar configuration
struct LidarConfig {
    Distance z_min;                 // Minimum operational distance (e.g., 20 cm)
    Distance z_max;                 // Maximum operational distance (e.g., 120 cm)
    Distance d_spacing;             // Spacing between circles at z_min
    int fovc;                       // Number of beam circles
};

// Mission configuration
struct MissionConfig {
    Distance min_x, max_x;
    Distance min_y, max_y;
    Height min_height, max_height;
    Position start_position;
    Angle start_angle;
    int resolution_xy;              // Decimal places for X, Y
    int resolution_z;               // Decimal places for Height
};

#endif // TYPES_H

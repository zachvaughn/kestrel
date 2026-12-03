#pragma once
#include <Eigen/Dense>
#include "kestrel/rigid_body.hpp"

namespace kestrel {
    struct QuadParams {
        RigidBodyParams body{
            .mass = 1.0, // kg
            .inertia = Eigen::Vector3d(0.01, 0.01, 0.02).asDiagonal() // kg * m^2, body frame
        };
        double arm_length = 0.2;       // center to each rotor, in m
        double max_rotor_thrust = 8.0; // per rotor, in N
        double yaw_coeff = 0.016;      // rotor drag torque per N of thrust, in m
        double drag_coeff = 0.1;       // linear drag, in N per m/s
    };
} // namespace kestrel
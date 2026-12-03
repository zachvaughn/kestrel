#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <functional>

namespace kestrel {
    struct RigidBodyState {
        Eigen::Vector3d position = Eigen::Vector3d::Zero(); // position, world NED, in meters
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero(); // velocity, world NED, in m/s
        Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity(); // attitude, body -> world
        Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero(); // angular velocity, body frame, in rad/s
    };

    struct RigidBodyParams {
        double mass = 1.0; // mass in kg
        Eigen::Matrix3d inertia = Eigen::Matrix3d::Identity(); // inertia tensor, body frame, in kg * m^2
    };

    struct RigidBodyInputs {
        Eigen::Vector3d force = Eigen::Vector3d::Zero(); // total force, world frame, in N
        Eigen::Vector3d torque = Eigen::Vector3d::Zero(); // total torque, body frame in N*m
    };

    struct RigidBodyDerivative {
        Eigen::Vector3d position_dot = Eigen::Vector3d::Zero(); // equals velocity in m/s
        Eigen::Vector3d velocity_dot = Eigen::Vector3d::Zero(); // acceleration, world frame, in m/s^2
        Eigen::Quaterniond attitude_dot = Eigen::Quaterniond(0, 0, 0, 0); // quaternion rate, raw coeffs, not a unit quaternion
        Eigen::Vector3d angular_velocity_dot = Eigen::Vector3d::Zero(); // angular acceleration, body frame, in rad/s^2
    };

    RigidBodyDerivative compute_derivative(const RigidBodyState& state,
                                           const RigidBodyParams& params,
                                           const RigidBodyInputs& inputs);

    // computes the inputs acting on the body for a given state,
    // called at every RK4 stage, since forces can depend on the state.
    using InputsFn = std::function<RigidBodyInputs(const RigidBodyState&)>;

    // returns state + derivative * dt
    RigidBodyState apply_derivative(const RigidBodyState& state,
                                    const RigidBodyDerivative& derivative,
                                    double dt);

    // advances the state by dt using RK4
    RigidBodyState rk4_step(const RigidBodyState& state,
                            const RigidBodyParams& params,
                            const InputsFn& inputs_fn,
                            double dt);
} // namespace kestrel
#include "kestrel/rigid_body.hpp"

namespace kestrel {
    RigidBodyDerivative compute_derivative(const RigidBodyState& state,
        const RigidBodyParams& params,
        const RigidBodyInputs& inputs) {
        RigidBodyDerivative derivative; // starts all zeros

        derivative.position_dot = state.velocity;
        derivative.velocity_dot = inputs.force / params.mass;

        // quaternion kinematics
        const Eigen::Quaterniond omega_quat(0.0,
                                            state.angular_velocity.x(),
                                            state.angular_velocity.y(),
                                            state.angular_velocity.z());
        derivative.attitude_dot.coeffs() = 0.5 * (state.attitude * omega_quat).coeffs();

        // euler's rotation equations (body frame)
        const Eigen::Vector3d& w = state.angular_velocity;
        const Eigen::Vector3d angular_momentum = params.inertia * w;
        derivative.angular_velocity_dot =
            params.inertia.inverse() * (inputs.torque - w.cross(angular_momentum));

        return derivative;
        }
} // namespace kestrel
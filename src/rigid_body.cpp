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

    RigidBodyState apply_derivative(const RigidBodyState& state,
                                    const RigidBodyDerivative& derivative,
                                    double dt) {
        RigidBodyState result;
        result.position = state.position + dt * derivative.position_dot;
        result.velocity = state.velocity + dt * derivative.velocity_dot;
        result.attitude.coeffs() = state.attitude.coeffs() + dt * derivative.attitude_dot.coeffs();
        result.angular_velocity = state.angular_velocity + dt * derivative.angular_velocity_dot;
        return result;
    }

    RigidBodyState rk4_step(const RigidBodyState& state,
                            const RigidBodyParams& params,
                            const InputsFn& inputs_fn,
                            double dt) {
        // slope evals at start, two midpoints, end
        const RigidBodyDerivative k1 = compute_derivative(state, params, inputs_fn(state));

        const RigidBodyState s2 = apply_derivative(state, k1, dt / 2.0);
        const RigidBodyDerivative k2 = compute_derivative(s2, params, inputs_fn(s2));

        const RigidBodyState s3 = apply_derivative(state, k2, dt / 2.0);
        const RigidBodyDerivative k3 = compute_derivative(s3, params, inputs_fn(s3));

        const RigidBodyState s4 = apply_derivative(state, k3, dt);
        const RigidBodyDerivative k4 = compute_derivative(s4, params, inputs_fn(s4));

        // weighted average of the slopes (k1 + 2*k2 + 2*k3 + k4) / 6
        RigidBodyDerivative average;
        average.position_dot =
            (k1.position_dot + 2.0 * k2.position_dot + 2.0 * k3.position_dot + k4.position_dot) / 6.0;
        average.velocity_dot =
            (k1.velocity_dot + 2.0 * k2.velocity_dot + 2.0 * k3.velocity_dot + k4.velocity_dot) / 6.0;
        average.attitude_dot.coeffs() =
            (k1.attitude_dot.coeffs() + 2.0 * k2.attitude_dot.coeffs() +
             2.0 * k3.attitude_dot.coeffs() + k4.attitude_dot.coeffs()) / 6.0;
        average.angular_velocity_dot =
            (k1.angular_velocity_dot + 2.0 * k2.angular_velocity_dot +
             2.0 * k3.angular_velocity_dot + k4.angular_velocity_dot) / 6.0;

        RigidBodyState next = apply_derivative(state, average, dt);
        next.attitude.normalize();  // RK4 doesn't preserve unit length
        return next;
    }
} // namespace kestrel
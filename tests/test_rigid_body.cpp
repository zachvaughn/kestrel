#include<gtest/gtest.h>
#include<Eigen/Geometry>
#include<numbers>
#include "kestrel/rigid_body.hpp"

TEST(Sanity, IdentityQuaternionIsUnit) {
    EXPECT_DOUBLE_EQ(Eigen::Quaterniond::Identity().norm(), 1.0);
}

TEST(RigidBodyState, DefaultIsAtRest) {
    kestrel::RigidBodyState state;
    EXPECT_TRUE(state.position.isZero());
    EXPECT_TRUE(state.velocity.isZero());
    EXPECT_TRUE(state.angular_velocity.isZero());
    EXPECT_TRUE(state.attitude.isApprox(Eigen::Quaterniond::Identity()));
}

TEST(RigidBodyParams, DefaultValues) {
    kestrel::RigidBodyParams params;
    EXPECT_TRUE(params.inertia.isApprox(Eigen::Matrix3d::Identity()));
    EXPECT_DOUBLE_EQ(params.mass, 1.0);
}

TEST(RigidBodyDerivative, DefaultIsZero) {
    kestrel::RigidBodyDerivative derivative;
    EXPECT_TRUE(derivative.position_dot.isZero());
    EXPECT_TRUE(derivative.velocity_dot.isZero());
    EXPECT_TRUE(derivative.angular_velocity_dot.isZero());
    EXPECT_TRUE(derivative.attitude_dot.coeffs().isZero());
}

TEST(RigidBodyInputs, DefaultIsZero) {
    kestrel::RigidBodyInputs inputs;
    EXPECT_TRUE(inputs.force.isZero());
    EXPECT_TRUE(inputs.torque.isZero());
}

TEST(ComputeDerivative, PositionDotEqualsVelocity) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    state.velocity = Eigen::Vector3d(1, 2, 3);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    EXPECT_TRUE(derivative.position_dot.isApprox(Eigen::Vector3d(1, 2, 3)));
}

TEST(ComputeDerivative, GravityAcceleratesDown) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    params.mass = 2.0;
    inputs.force = Eigen::Vector3d(0, 0, 2.0 * 9.81);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    EXPECT_TRUE(derivative.velocity_dot.isApprox(Eigen::Vector3d(0, 0, 9.81)));
}

TEST(ComputeDerivative, NoSpinMeansNoAttitudeChange) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    EXPECT_TRUE(derivative.attitude_dot.coeffs().isZero());
}

TEST(ComputeDerivative, SpinAboutZ) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    state.angular_velocity = Eigen::Vector3d(0, 0, 1);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    EXPECT_NEAR(derivative.attitude_dot.w(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.attitude_dot.x(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.attitude_dot.y(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.attitude_dot.z(), 0.5, 1e-12);
}

TEST(ComputeDerivative, TorqueProducesAngularAcceleration) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    params.inertia = Eigen::Vector3d(1, 2, 3).asDiagonal();
    inputs.torque = Eigen::Vector3d(0, 0, 6);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    // τ = I * w_dot  ->  w_dot_z = 6 / 3 = 2
    EXPECT_TRUE(derivative.angular_velocity_dot.isApprox(Eigen::Vector3d(0, 0, 2)));
}

TEST(ComputeDerivative, SpinAboutPrincipalAxisIsSteady) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    params.inertia = Eigen::Vector3d(1, 2, 3).asDiagonal();
    state.angular_velocity = Eigen::Vector3d(0, 0, 5);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    // w parallel to I*w, so the cross product is zero
    EXPECT_TRUE(derivative.angular_velocity_dot.isZero(1e-12));
}

TEST(ComputeDerivative, GyroscopicCoupling) {
    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    kestrel::RigidBodyInputs inputs;

    params.inertia = Eigen::Vector3d(1, 2, 3).asDiagonal();
    state.angular_velocity = Eigen::Vector3d(1, 1, 0);

    kestrel::RigidBodyDerivative derivative = kestrel::compute_derivative(state, params, inputs);

    // I*w = (1, 2, 0); w × I*w = (0, 0, 1); w_dot = I⁻¹ * (−(0, 0, 1)) = (0, 0, −1/3)
    EXPECT_NEAR(derivative.angular_velocity_dot.x(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.angular_velocity_dot.y(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.angular_velocity_dot.z(), -1.0 / 3.0, 1e-12);
}

TEST(Rk4, FreeFallMatchesClosedForm) {
    constexpr double g = 9.81;
    constexpr double dt = 0.01;
    constexpr int steps = 200;  // 2 seconds

    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    params.mass = 2.0;

    auto gravity = [&](const kestrel::RigidBodyState&) {
        kestrel::RigidBodyInputs inputs;
        inputs.force = Eigen::Vector3d(0, 0, params.mass * g);
        return inputs;
    };

    for (int i = 0; i < steps; ++i) {
        state = kestrel::rk4_step(state, params, gravity, dt);
    }

    const double t = steps * dt;
    EXPECT_NEAR(state.velocity.z(), g * t, 1e-9);            // v = g*t
    EXPECT_NEAR(state.position.z(), 0.5 * g * t * t, 1e-9);  // z = 1/2 g t^2, positive = down
    EXPECT_NEAR(state.position.x(), 0.0, 1e-12);
    EXPECT_NEAR(state.position.y(), 0.0, 1e-12);
}

TEST(Rk4, ConstantSpinAboutZ) {
    constexpr int steps = 1000;
    const double dt = std::numbers::pi / steps; // total time = pi seconds

    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    state.angular_velocity = Eigen::Vector3d(0, 0, 1);

    auto no_inputs = [](const kestrel::RigidBodyState&) { return kestrel::RigidBodyInputs{}; };

    for (int i = 0; i < steps; ++i) {
        state = kestrel::rk4_step(state, params, no_inputs, dt);
    }

    // 1 rad/s for pi seconds = a half turn (180 yaw)
    const Eigen::Quaterniond expected(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitZ()));
    EXPECT_NEAR(state.attitude.angularDistance(expected), 0.0, 1e-9);
    EXPECT_NEAR(state.attitude.norm(), 1.0, 1e-12);
}

TEST(Rk4, TorqueFreeBodyConservesMomentumAndEnergy) {
    constexpr double dt = 0.001;
    constexpr int steps = 10000;  // 10 seconds

    kestrel::RigidBodyState state;
    kestrel::RigidBodyParams params;
    params.inertia = Eigen::Vector3d(1, 2, 3).asDiagonal();
    state.angular_velocity = Eigen::Vector3d(0.3, 1.0, 0.5);  // spin on all three axes

    auto no_inputs = [](const kestrel::RigidBodyState&) { return kestrel::RigidBodyInputs{}; };

    // angular momentum rotated into the world frame: L = q * (I * w)
    auto world_momentum = [&](const kestrel::RigidBodyState& s) -> Eigen::Vector3d {
        return s.attitude * (params.inertia * s.angular_velocity);
    };
    // rotational kinetic energy: 1/2 w^2 I w
    auto energy = [&](const kestrel::RigidBodyState& s) {
        return 0.5 * s.angular_velocity.dot(params.inertia * s.angular_velocity);
    };

    const Eigen::Vector3d momentum_start = world_momentum(state);
    const double energy_start = energy(state);

    for (int i = 0; i < steps; ++i) {
        state = kestrel::rk4_step(state, params, no_inputs, dt);
    }

    EXPECT_LT((world_momentum(state) - momentum_start).norm(), 1e-7);
    EXPECT_NEAR(energy(state), energy_start, 1e-7);
    EXPECT_NEAR(state.attitude.norm(), 1.0, 1e-12);
    EXPECT_GT((state.angular_velocity - Eigen::Vector3d(0.3, 1.0, 0.5)).norm(), 1e-2);
}
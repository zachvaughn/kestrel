#include<gtest/gtest.h>
#include<Eigen/Geometry>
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
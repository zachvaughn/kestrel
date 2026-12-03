#include <gtest/gtest.h>
#include "kestrel/quadcopter.hpp"

TEST(QuadParams, CanLiftItself) {
    kestrel::QuadParams quad;
    const double weight = quad.body.mass * 9.81;
    const double max_total_thrust = 4.0 * quad.max_rotor_thrust;

    // needs space above hover to move
    EXPECT_GT(max_total_thrust, 2.0 * weight);
}
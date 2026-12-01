#include <gtest/gtest.h>
#include <cmath>
#include <limits>

#include "controller.hpp"

TEST(Approach, RotatesObservationIntoMap) {
    double goal[2]{};
    ASSERT_TRUE(parking_goal(1, 2, std::acos(-1.0)/2, .42, .03, .38, goal));
    EXPECT_NEAR(goal[0], .97, 1e-10);
    EXPECT_NEAR(goal[1], 2.04, 1e-10);
}
TEST(Approach, RejectsUnreachableAndInvalidMeasurements) {
    double goal[2]{};
    EXPECT_FALSE(parking_goal(0, 0, 0, .8, 0, .38, goal));
    EXPECT_FALSE(parking_goal(0, 0, 0, NAN, 0, .38, goal));
}
TEST(Drive, StopsAtGoalAcrossAngleWrap) {
    double cmd[2]{99,99};
    EXPECT_EQ(drive(1,2,3.14,1,2,-3.14,.003,cmd), 1);
    EXPECT_DOUBLE_EQ(cmd[0], 0);
    EXPECT_DOUBLE_EQ(cmd[1], 0);
}
TEST(Drive, LimitsCommandsAndTurnsBeforeForwardTravel) {
    double cmd[2]{};
    EXPECT_EQ(drive(0,0,0,0,4,0,.003,cmd), 0);
    EXPECT_DOUBLE_EQ(cmd[0],0);
    EXPECT_LE(std::abs(cmd[1]),1.8);
    EXPECT_EQ(drive(0,0,0,10,0,0,.003,cmd),0);
    EXPECT_DOUBLE_EQ(cmd[0],.48);
}
TEST(Drive, StopsOnNonfiniteInput) {
    double cmd[2]{99,99};
    EXPECT_EQ(drive(NAN,0,0,0,0,0,.003,cmd),-1);
    EXPECT_DOUBLE_EQ(cmd[0],0);
    EXPECT_DOUBLE_EQ(cmd[1],0);
}

// Copyright 2026 Digi-Runner team. MIT License.
#include <gtest/gtest.h>

#include "digirunner_control/gait.hpp"

using digirunner_control::GaitParams;

TEST(Gait, LegsRunHalfACycleApart)
{
  GaitParams p;
  p.lift_hip = p.lift_calf = p.sway = 0;
  for (double t : {0.1, 0.33, 0.8}) {
    const auto j = digirunner_control::gait_offsets(p, t);
    EXPECT_NEAR(j[1], -j[4], 1e-12);   // hip pitch: left = -right
    EXPECT_NEAR(j[1], j[2], 1e-12);    // calf follows hip pitch
  }
}

TEST(Gait, StartsLevelAndSwaysTogether)
{
  GaitParams p;
  p.lift_hip = 0;
  const auto j = digirunner_control::gait_offsets(p, 0.0);
  EXPECT_NEAR(j[1], 0.0, 1e-12);
  EXPECT_NEAR(j[0], j[3], 1e-12);      // both side-swing joints move together
}

TEST(Gait, StepsAreHalfCycles)
{
  GaitParams p;
  p.frequency = 1.0;
  EXPECT_EQ(digirunner_control::steps_done(p, 0.0), 0);
  EXPECT_EQ(digirunner_control::steps_done(p, 0.49), 0);
  EXPECT_EQ(digirunner_control::steps_done(p, 0.5), 1);
  EXPECT_EQ(digirunner_control::steps_done(p, 2.6), 5);
}

TEST(Gait, EaseAndSpeedLimit)
{
  EXPECT_DOUBLE_EQ(digirunner_control::ease(0.0, 2.0), 0.0);
  EXPECT_DOUBLE_EQ(digirunner_control::ease(1.0, 2.0), 0.5);
  EXPECT_DOUBLE_EQ(digirunner_control::ease(5.0, 2.0), 1.0);
  const digirunner_control::Joints a{}, b{1, -1, 0.01, 0, 0, 0};
  const auto c = digirunner_control::limit_step(a, b, 0.04);
  EXPECT_DOUBLE_EQ(c[0], 0.04);
  EXPECT_DOUBLE_EQ(c[1], -0.04);
  EXPECT_DOUBLE_EQ(c[2], 0.01);
}

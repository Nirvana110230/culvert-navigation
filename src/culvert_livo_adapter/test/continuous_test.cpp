#include <gtest/gtest.h>
#include "culvert_livo_adapter/continuous.hpp"

using namespace culvert;

namespace
{
Transform at(double x, double y = 0)
{
  Transform pose = Transform::Identity();
  pose.translation() = Vector(x, y, 0);
  return pose;
}
constexpr int64_t ms(int64_t n) { return n * 1000000; }
}

TEST(Continuous, InterpolatesAndPropagatesPastDelayedCorrection)
{
  Continuous core;
  core.local(ms(1000), at(0));
  core.local(ms(1100), at(.05));
  core.local(ms(1200), at(.1));
  ASSERT_EQ(core.correct(ms(1050), at(10.025)), "initialized");
  ASSERT_TRUE(core.anchor());
  EXPECT_NEAR((*core.anchor() * core.latest()->pose).translation().x(), 10.1, 1e-12);
  EXPECT_EQ(core.correct(ms(1050), at(25)), "old_global_stamp");
  for (int i = 13; i <= 33; ++i) core.local(ms(i * 100), at(.1));
  EXPECT_EQ(core.status(ms(3300)).state, State::lost);
  EXPECT_NEAR((*core.anchor() * core.latest()->pose).translation().x(), 10.1, 1e-12);
}

TEST(Continuous, LargeCorrectionRequiresStationaryConsensusAndHold)
{
  Continuous core;
  core.local(ms(1000), at(0));
  core.local(ms(1100), at(0));
  EXPECT_EQ(core.correct(ms(1000), at(10)), "initialized");
  for (int i = 12; i <= 14; ++i) {
    core.local(ms(i * 100), at(0));
    core.correct(ms(i * 100), at(10.25));
  }
  EXPECT_EQ(core.status(ms(1400)).state, State::relocking);
  EXPECT_NEAR(core.anchor()->translation().x(), 10.25, 1e-12);
  EXPECT_EQ(core.correct(ms(1400), at(10.25)), "old_global_stamp");
  core.local(ms(1500), at(0));
  EXPECT_EQ(core.status(ms(1500)).state, State::relocking);
  EXPECT_EQ(core.correct(ms(1500), at(12)), "global_outlier");
  EXPECT_NEAR(core.anchor()->translation().x(), 10.25, 1e-12);
}

TEST(Continuous, RejectsInterpolationAcrossGapAndLatchesImplausibleMotion)
{
  Continuous core;
  core.local(ms(1000), at(0));
  core.local(ms(1100), at(.05));
  core.local(ms(1500), at(.1));
  EXPECT_EQ(core.correct(ms(1300), at(10)), "no_local_bracket");
  EXPECT_FALSE(core.latest()->twist);
  EXPECT_FALSE(core.local(ms(1600), at(10)));
  EXPECT_EQ(core.status(ms(1600)).state, State::fault);
  core.reset();
  EXPECT_EQ(core.status(ms(1600)).state, State::uninitialized);
}

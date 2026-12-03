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

double moving_x(int t) { return .0007 * (t - 1000); }

void start_lost_while_moving(Continuous &core)
{
  core.local(ms(1000), at(0));
  core.local(ms(1100), at(moving_x(1100)));
  ASSERT_EQ(core.correct(ms(1000), at(10)), "initialized");
  for (int t = 1200; t <= 3000; t += 100) core.local(ms(t), at(moving_x(t)));
  ASSERT_EQ(core.status(ms(3000)).state, State::lost);
}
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

TEST(Continuous, CoherentMediumCorrectionRecoversWhileMovingWithoutSnap)
{
  Continuous core;
  start_lost_while_moving(core);
  EXPECT_EQ(core.correct(ms(3000), at(10.202 + moving_x(3000))), "await_moving_consensus");
  EXPECT_EQ(core.last_global(), ms(1000));
  EXPECT_EQ(core.status(ms(3000)).state, State::relocking);

  for (int t = 3100; t <= 3600; t += 100) {
    core.local(ms(t), at(moving_x(t)));
    if (t == 3300) {
      EXPECT_EQ(core.correct(ms(t), at(10.204 + moving_x(t))), "await_moving_consensus");
    }
  }
  EXPECT_EQ(core.correct(ms(3600), at(10.205 + moving_x(3600))), "relocked_moving");
  ASSERT_TRUE(core.anchor());
  EXPECT_EQ(core.last_global(), ms(3600));
  EXPECT_NEAR(core.anchor()->translation().x(), 10., 1e-12);
  EXPECT_EQ(core.status(ms(3600)).state, State::relocking);

  for (int t = 3700; t <= 4200; t += 100) {
    const double previous = core.anchor()->translation().x();
    core.local(ms(t), at(moving_x(t)));
    EXPECT_NEAR(core.anchor()->translation().x() - previous, .01, 1e-12);
    if (t == 3900) {
      EXPECT_EQ(core.status(ms(t)).state, State::propagating);
      EXPECT_EQ(core.correct(ms(t), at(10.203 + moving_x(t))), "accepted");
    }
  }
  EXPECT_EQ(core.status(ms(4200)).state, State::tracking);
}

TEST(Continuous, MovingConsensusRestartsOnSparseOrConflictingObservations)
{
  Continuous core;
  start_lost_while_moving(core);
  EXPECT_EQ(core.correct(ms(3000), at(10.20 + moving_x(3000))), "await_moving_consensus");
  for (int t = 3100; t <= 3800; t += 100) core.local(ms(t), at(moving_x(t)));
  EXPECT_EQ(core.correct(ms(3800), at(10.21 + moving_x(3800))), "await_moving_consensus");
  core.local(ms(3900), at(moving_x(3900)));
  EXPECT_EQ(core.correct(ms(3900), at(10.155 + moving_x(3900))), "await_moving_consensus");
  core.local(ms(4000), at(moving_x(4000)));
  EXPECT_EQ(core.correct(ms(4000), at(10.23 + moving_x(4000))), "await_moving_consensus");
  EXPECT_EQ(core.last_global(), ms(1000));
  EXPECT_NEAR(core.anchor()->translation().x(), 10., 1e-12);
}

TEST(Continuous, RecentCorrectionCannotRefreshLeaseAfterItsDistanceBudgetIsSpent)
{
  Continuous core;
  core.local(ms(1000), at(0.));
  core.local(ms(1100), at(.2));
  ASSERT_EQ(core.correct(ms(1000), at(10.)), "initialized");
  for (int t = 1200; t <= 2200; t += 100) core.local(ms(t), at(.002 * (t - 1000)));
  EXPECT_EQ(core.correct(ms(1600), at(11.2)), "correction_budget_exceeded");
  EXPECT_EQ(core.last_global(), ms(1000));
  EXPECT_EQ(core.status(ms(2200)).state, State::lost);
}

TEST(Continuous, TimestampSupportedCorrectionDoesNotReviveStaleLocalLease)
{
  Continuous core;
  core.local(ms(1000), at(0.));
  core.local(ms(1100), at(.01));
  ASSERT_EQ(core.correct(ms(1000), at(10.)), "initialized");
  core.local(ms(1200), at(.02));
  ASSERT_EQ(core.status(ms(1451)).state, State::degraded);
  EXPECT_EQ(core.correct(ms(1150), at(10.039), ms(1451)), "accepted");
  EXPECT_EQ(core.last_global(), ms(1150));
  EXPECT_EQ(core.status(ms(1451)).state, State::degraded);
  ASSERT_TRUE(core.local(ms(1440), at(.044)));
  EXPECT_EQ(core.status(ms(1451)).state, State::tracking);
}

TEST(Continuous, StationaryReanchorRequiresFreshLocalProofAtCommit)
{
  Continuous core;
  core.local(ms(1000), at(0.));
  core.local(ms(1100), at(0.));
  ASSERT_EQ(core.correct(ms(1000), at(10.)), "initialized");
  for (int t = 1200; t <= 1400; t += 100) {
    ASSERT_TRUE(core.local(ms(t), at(0.)));
    if (t < 1400) {
      EXPECT_EQ(core.correct(ms(t), at(10.55)), "await_stationary_consensus");
    }
  }
  EXPECT_EQ(core.correct(ms(1400), at(10.55), ms(1651)), "await_stationary_consensus");
  EXPECT_EQ(core.last_global(), ms(1000));
  EXPECT_NEAR(core.anchor()->translation().x(), 10., 1e-12);
  EXPECT_EQ(core.status(ms(1651)).state, State::degraded);
  ASSERT_TRUE(core.local(ms(1600), at(0.)));
  EXPECT_EQ(core.correct(ms(1600), at(10.55), ms(1700)), "reanchored");
  EXPECT_NEAR(core.anchor()->translation().x(), 10.55, 1e-12);
}

TEST(Continuous, DelayedReplayQualificationRequiresCadenceAndRemainingPropagationBudget)
{
  ReplayLocalCadence cadence;
  cadence.observe(ms(100), ms(32), true);
  cadence.observe(ms(100), ms(168), true);
  EXPECT_FALSE(cadence.healthy(ms(10)));
  cadence.observe(ms(100), ms(32), true);
  EXPECT_TRUE(cadence.healthy(ms(210)));
  EXPECT_FALSE(cadence.healthy(ms(221)));

  Continuous core;
  core.local(ms(1000), at(0.));
  core.local(ms(1100), at(.01));
  ASSERT_EQ(core.correct(ms(1000), at(10.)), "initialized");
  core.local(ms(1200), at(.02));
  EXPECT_EQ(core.status(ms(1550)).state, State::degraded);
  const auto delayed = core.status(ms(1550), cadence.healthy(ms(100)));
  EXPECT_EQ(delayed.state, State::propagating);
  EXPECT_STREQ(delayed.reason, "delayed_replay_local");
  EXPECT_EQ(core.status(ms(1601), cadence.healthy(ms(100))).state, State::degraded);

  for (int t = 1300; t <= 3000; t += 100) core.local(ms(t), at(.02));
  EXPECT_EQ(core.status(ms(3300), cadence.healthy(ms(100))).state, State::lost);
  core.fault("measurement_clock_epoch_changed");
  EXPECT_EQ(core.status(ms(3300), cadence.healthy(ms(100))).state, State::fault);
}

TEST(Continuous, DelayedReplayCadenceRestartsOnDropoutOrBurst)
{
  ReplayLocalCadence cadence;
  for (int i = 0; i < 3; ++i) cadence.observe(ms(100), ms(100), true);
  ASSERT_TRUE(cadence.healthy(ms(100)));
  cadence.observe(ms(200), ms(200), true);
  EXPECT_FALSE(cadence.healthy(ms(10)));
  for (int i = 0; i < 3; ++i) cadence.observe(ms(100), ms(100), true);
  ASSERT_TRUE(cadence.healthy(ms(100)));
  cadence.observe(ms(100), ms(10), true);
  EXPECT_FALSE(cadence.healthy(ms(10)));
  for (int i = 0; i < 3; ++i) cadence.observe(ms(100), ms(100), true);
  ASSERT_TRUE(cadence.healthy(ms(100)));
  cadence.observe(ms(100), ms(100), false);
  EXPECT_FALSE(cadence.healthy(ms(10)));
}

TEST(Continuous, GenuineLargeCorrectionInMotionStillWaitsForStandstill)
{
  Continuous core;
  start_lost_while_moving(core);
  for (int t = 3100; t <= 3900; t += 100) {
    core.local(ms(t), at(moving_x(t)));
    if (t % 300 == 0) {
      EXPECT_EQ(core.correct(ms(t), at(10.55 + moving_x(t))), "await_stationary_consensus");
    }
  }
  EXPECT_EQ(core.status(ms(3900)).state, State::relocking);
  EXPECT_EQ(core.last_global(), ms(1000));
  for (int t = 4000; t <= 4200; t += 100) core.local(ms(t), at(moving_x(3900)));
  EXPECT_EQ(core.correct(ms(4200), at(10.55 + moving_x(3900))), "reanchored");
  EXPECT_NEAR(core.anchor()->translation().x(), 10.55, 1e-12);
  EXPECT_EQ(core.status(ms(4200)).state, State::relocking);
  core.local(ms(4300), at(moving_x(3900)));
  core.local(ms(4400), at(moving_x(3900)));
  core.local(ms(4500), at(moving_x(3900)));
  EXPECT_EQ(core.status(ms(4500)).state, State::tracking);
}

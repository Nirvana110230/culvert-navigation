#include <gtest/gtest.h>

#include "culvert_livo_adapter/continuous.hpp"
#include "culvert_livo_adapter/directional.hpp"

using namespace culvert;

namespace
{
constexpr int64_t ms(int64_t n) { return n * 1000000; }

Transform pose(double x, double y = 0., double z = 0.)
{
  Transform result = Transform::Identity();
  result.translation() = Vector(x, y, z);
  return result;
}

void start(Continuous &core, const Transform &anchor = Transform::Identity(),
           int64_t monotonic_now = 0)
{
  ASSERT_TRUE(core.local(ms(1000), pose(0.), ms(1000),
      monotonic_now ? monotonic_now - ms(100) : 0));
  ASSERT_TRUE(core.local(ms(1100), pose(0.), ms(1100), monotonic_now));
  ASSERT_EQ(core.correct(ms(1000), anchor, ms(1100), monotonic_now), "initialized");
}

DirectionalFix observation(const Continuous &core, int stamp, const Transform &map_lidar,
                           Vector axis = Vector::UnitX(), double uncertainty = .02, int lease = 800)
{
  return {ms(stamp), core.last_global(), ms(stamp + lease), map_lidar, axis, uncertainty};
}
}  // namespace

TEST(Directional, FreezesLongitudinalHeightAndTiltAtTheSameMovingLidarPivot)
{
  Transform full = pose(3., -2., .8);
  full.linear() = (Eigen::AngleAxisd(.32, Vector::UnitZ()) *
    Eigen::AngleAxisd(.09, Vector::UnitY()) * Eigen::AngleAxisd(-.12, Vector::UnitX())).toRotationMatrix();
  Transform base_from_lidar = pose(.77, .26, .16);
  base_from_lidar.linear() = Eigen::AngleAxisd(.11, Vector::UnitY()).toRotationMatrix();
  Continuous core;
  start(core, full);

  Transform local = pose(.09, .01);
  local.linear() = Eigen::AngleAxisd(.18, Vector::UnitZ()).toRotationMatrix();
  ASSERT_TRUE(core.local(ms(1200), local));
  const Vector axis(std::cos(.43), std::sin(.43), 0.);
  const Vector normal = Vector::UnitZ().cross(axis);
  const Transform full_lidar = full * local * base_from_lidar;
  Transform measured = full_lidar;
  measured.translation() += .08 * axis + .075 * normal + .06 * Vector::UnitZ();
  measured.linear() = (Eigen::AngleAxisd(.032, Vector::UnitZ()) *
    Eigen::AngleAxisd(.018, Vector::UnitX()) * Eigen::AngleAxisd(.012, Vector::UnitY())) *
    full_lidar.linear();
  ASSERT_EQ(core.correct_directional(observation(core, 1200, measured, axis), base_from_lidar),
    "directional_accepted");
  ASSERT_TRUE(core.anchor()->isApprox(full));

  for (int t = 1300; t <= 1900; t += 100) {
    local.translation().x() += .055;
    local.translation().y() += .012;
    ASSERT_TRUE(core.local(ms(t), local));
    const Transform expected = full * local * base_from_lidar;
    const Transform actual = *core.anchor() * local * base_from_lidar;
    const Vector shift = actual.translation() - expected.translation();
    EXPECT_NEAR(shift.dot(axis), 0., 1e-12);
    EXPECT_NEAR(shift.z(), 0., 1e-12);
    EXPECT_TRUE(actual.linear().row(2).isApprox(expected.linear().row(2), 1e-12));
    EXPECT_GT(shift.dot(normal), 0.);
  }
  EXPECT_EQ(core.last_global(), ms(1000));
  EXPECT_EQ(core.status(ms(1900)).state, State::propagating);
  EXPECT_STREQ(core.status(ms(1900)).reason, "directional_propagating");
  EXPECT_NEAR(core.status(ms(1900)).correction_age, .9, 1e-12);
}

TEST(Directional, RequiresExactUnbrokenCompleteAnchorAndAUsableMeasurementBracket)
{
  Continuous core;
  const auto id = Transform::Identity();
  ASSERT_TRUE(core.local(ms(1000), pose(0.)));
  ASSERT_TRUE(core.local(ms(1100), pose(0.)));
  auto fix = DirectionalFix{ms(1100), ms(1000), ms(1800), pose(.02), Vector::UnitX(), .01};
  EXPECT_NE(core.correct_directional(fix, id), "directional_accepted");
  ASSERT_EQ(core.correct(ms(1000), id), "initialized");
  fix.full_anchor_stamp = ms(999);
  EXPECT_EQ(core.correct_directional(fix, id), "directional_anchor_mismatch");
  fix.full_anchor_stamp = ms(1000);
  fix.stamp = ms(1150);
  EXPECT_EQ(core.correct_directional(fix, id), "await_local_bracket");
  ASSERT_TRUE(core.local(ms(1200), pose(.01)));
  EXPECT_EQ(core.correct_directional(fix, id), "directional_accepted");
  EXPECT_EQ(core.correct_directional(fix, id), "old_directional_stamp");

  ASSERT_TRUE(core.local(ms(1520), pose(.015)));
  ASSERT_TRUE(core.local(ms(1620), pose(.02)));
  fix.stamp = ms(1620);
  fix.valid_until = ms(2300);
  EXPECT_EQ(core.correct_directional(fix, id), "directional_odometry_chain_changed");
  EXPECT_STRNE(core.status(ms(1620)).reason, "directional_propagating");
  ASSERT_TRUE(core.local(ms(2200), pose(.03)));
  EXPECT_EQ(core.last_global(), 0);
  EXPECT_NE(core.correct_directional(fix, id), "directional_accepted");
}

TEST(Directional, StopsAtProducerLeaseOrSteadyDeadline)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core, id, ms(4000));
  ASSERT_TRUE(core.local(ms(1200), pose(0.), ms(1200), ms(4100)));
  auto fix = observation(core, 1200, pose(0., .05), Vector::UnitX(), .03, 300);
  ASSERT_EQ(core.correct_directional(fix, id, ms(1200), ms(4100)), "directional_accepted");
  ASSERT_TRUE(core.local(ms(1300), pose(0.), ms(1300), ms(4200)));
  EXPECT_STREQ(core.status(ms(1300), false, ms(4200)).reason, "directional_propagating");
  EXPECT_STRNE(core.status(ms(1300), false, ms(4400)).reason, "directional_propagating");
  EXPECT_STRNE(core.status(ms(1500), false, ms(4300)).reason, "directional_propagating");
  EXPECT_EQ(core.last_global(), ms(1000));
  const auto end = core.status(ms(1500), false, ms(4400));
  EXPECT_NE(end.state, State::tracking);
  EXPECT_NE(end.state, State::propagating);
}

TEST(Directional, RepeatedUpdatesCannotRenewTheDistanceOrTimeOfTheCompleteAnchor)
{
  const auto id = Transform::Identity();
  Continuous moving;
  start(moving);
  for (int t = 1200; t <= 5300; t += 100) {
    const double x = .0012 * (t - 1100);
    ASSERT_TRUE(moving.local(ms(t), pose(x)));
    if ((t-1200) % 600 == 0) {
      ASSERT_EQ(moving.correct_directional(observation(moving, t, pose(x, .02)), id),
        "directional_accepted");
    }
  }
  EXPECT_EQ(moving.last_global(), ms(1000));
  EXPECT_GE(moving.status(ms(5300)).distance, 5.);
  EXPECT_EQ(moving.status(ms(5300)).state, State::lost);
  EXPECT_EQ(moving.correct_directional(observation(moving, 5300, pose(5.04, .02)), id),
    "directional_budget_exhausted");

  Continuous stationary;
  start(stationary);
  for (int t = 1200; t <= 7000; t += 100) {
    ASSERT_TRUE(stationary.local(ms(t), pose(0.)));
    if ((t-1200) % 600 == 0) {
      ASSERT_EQ(stationary.correct_directional(observation(stationary, t, id), id),
        "directional_accepted");
    }
  }
  EXPECT_EQ(stationary.last_global(), ms(1000));
  EXPECT_EQ(stationary.status(ms(7000)).state, State::lost);
  EXPECT_EQ(stationary.correct_directional(observation(stationary, 7000, id), id),
    "directional_budget_exhausted");
}

TEST(Directional, ReportedUncertaintyGrowsAndExhaustsBeforeTheOtherBudgets)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  ASSERT_TRUE(core.local(ms(1200), pose(.05)));
  const auto fix = observation(core, 1200, pose(.05, .04), Vector::UnitX(), .214);
  ASSERT_EQ(core.correct_directional(fix, id), "directional_accepted");
  for (int t = 1300; t <= 1500; t += 100) {
    ASSERT_TRUE(core.local(ms(t), pose(.05)));
    EXPECT_STREQ(core.status(ms(t)).reason, "directional_propagating");
    if (t == 1400) {
      ASSERT_EQ(core.correct_directional(
          observation(core, t, pose(.05, .04), Vector::UnitX(), .01), id),
        "directional_accepted");
    }
  }
  ASSERT_TRUE(core.local(ms(1600), pose(.25)));
  EXPECT_EQ(core.status(ms(1600)).state, State::degraded);
  EXPECT_EQ(core.correct_directional(
      observation(core, 1600, pose(.25, .04), Vector::UnitX(), .01), id),
    "directional_budget_exhausted");
  for (int t = 1700; t <= 1900; t += 100) ASSERT_TRUE(core.local(ms(t), pose(.25)));
  EXPECT_STREQ(core.status(ms(1900)).reason, "propagating_local");
  EXPECT_EQ(core.last_global(), ms(1000));
}

TEST(Directional, CompetingAxisAndLargeInnovationRevokeAndRequireCompleteEvidence)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  ASSERT_TRUE(core.local(ms(1200), pose(.03)));
  ASSERT_EQ(core.correct_directional(observation(core, 1200, pose(.03, .05)), id),
    "directional_accepted");
  ASSERT_TRUE(core.local(ms(1300), pose(.06)));
  ASSERT_EQ(core.correct_directional(observation(core, 1300, pose(.06, .05), -Vector::UnitX()), id),
    "directional_accepted");
  ASSERT_TRUE(core.local(ms(1400), pose(.09)));
  EXPECT_EQ(core.correct_directional(observation(core, 1400, pose(.09, .05), Vector::UnitY()), id),
    "directional_axis_conflict");
  EXPECT_EQ(core.status(ms(1400)).state, State::degraded);
  ASSERT_TRUE(core.local(ms(1500), pose(.12)));
  EXPECT_NE(core.correct_directional(observation(core, 1500, pose(.12, .05)), id),
    "directional_accepted");
  EXPECT_EQ(core.correct(ms(1500), pose(.12)), "await_relock_consensus");
  ASSERT_TRUE(core.local(ms(1600), pose(.15)));
  EXPECT_EQ(core.correct(ms(1600), pose(.15)), "relocked");
  for (int t = 1700; t <= 1900; t += 100) ASSERT_TRUE(core.local(ms(t), pose(.15)));
  EXPECT_EQ(core.correct_directional(observation(core, 1900, pose(.72)), id),
    "directional_innovation_conflict");
  EXPECT_EQ(core.status(ms(1900)).state, State::degraded);
}

TEST(Directional, AcceptingNewCompleteEvidenceDoesNotSnapThePublishedTransform)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  ASSERT_TRUE(core.local(ms(1200), pose(.05)));
  ASSERT_EQ(core.correct_directional(observation(core, 1200, pose(.05, .08)), id),
    "directional_accepted");
  ASSERT_TRUE(core.local(ms(1300), pose(.10)));
  const Transform published = *core.anchor();
  ASSERT_GT(published.translation().y(), 0.);
  ASSERT_EQ(core.correct(ms(1300), pose(.10, .05)), "accepted");
  EXPECT_TRUE(core.anchor()->isApprox(published, 1e-12));
  EXPECT_EQ(core.last_global(), ms(1300));
  EXPECT_STRNE(core.status(ms(1300)).reason, "directional_propagating");
}

TEST(Directional, CannotMaskPendingLargeCompleteCorrectionOrAClockFault)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  ASSERT_TRUE(core.local(ms(1200), pose(.04)));
  ASSERT_EQ(core.correct_directional(observation(core, 1200, pose(.04, .04)), id),
    "directional_accepted");
  ASSERT_TRUE(core.local(ms(1300), pose(.08)));
  ASSERT_EQ(core.correct(ms(1300), pose(.63)), "await_stationary_consensus");
  EXPECT_EQ(core.status(ms(1300)).state, State::relocking);
  ASSERT_TRUE(core.local(ms(1400), pose(.12)));
  ASSERT_EQ(core.correct_directional(observation(core, 1400, pose(.12, .04)), id),
    "directional_no_trusted_full_anchor");
  EXPECT_EQ(core.status(ms(1400)).state, State::relocking);
  EXPECT_EQ(core.last_global(), ms(1000));
  core.fault("measurement_clock_epoch_changed");
  EXPECT_EQ(core.status(ms(1400)).state, State::fault);
}

TEST(Directional, InvalidMetadataNeverProducesAnAnchor)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  ASSERT_TRUE(core.local(ms(1200), pose(.02)));
  auto invalid_axis = observation(core, 1200, pose(.02, .03), Vector(1., 0., .3));
  EXPECT_EQ(core.correct_directional(invalid_axis, id), "directional_invalid_geometry_or_uncertainty");
  ASSERT_TRUE(core.local(ms(1300), pose(.04)));
  auto invalid_uncertainty = observation(core, 1300, pose(.04, .03), Vector::UnitX(), -.1);
  EXPECT_EQ(core.correct_directional(invalid_uncertainty, id), "directional_invalid_geometry_or_uncertainty");
  EXPECT_TRUE(core.anchor()->isApprox(id, 1e-12));
  EXPECT_EQ(core.status(ms(1300)).state, State::tracking);
}

TEST(Directional, StopsAfterWallTimeP1SilenceEvenWithFrozenMeasurementTime)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core, id, ms(4000));
  ASSERT_TRUE(core.local(ms(1200), pose(.02), ms(1200), ms(4100)));
  const auto fix = observation(core, 1200, pose(.02, .05));
  ASSERT_EQ(core.correct_directional(fix, id, ms(1200), ms(4100)), "directional_accepted");
  ASSERT_TRUE(core.local(ms(1300), pose(.04), ms(1300), ms(4200)));
  EXPECT_STREQ(core.status(ms(1300), false, ms(4400)).reason, "directional_propagating");
  EXPECT_EQ(core.status(ms(1300), false, ms(4451)).state, State::degraded);
  ASSERT_TRUE(core.local(ms(1400), pose(.06), ms(1400), ms(4600)));
  EXPECT_EQ(core.correct_directional(observation(core, 1400, pose(.06, .05)), id,
      ms(1400), ms(4600)), "directional_odometry_chain_changed");
}

TEST(Directional, SmallConsecutiveAxisTurnsCannotRotateTheTrustedEpisode)
{
  const auto id = Transform::Identity();
  Continuous core;
  start(core);
  for (int i = 0; i < 4; ++i) {
    const int t = 1200 + i * 100;
    const double x = .03 * i;
    const double angle = .03 * i;
    const Vector axis(std::cos(angle), std::sin(angle), 0.);
    ASSERT_TRUE(core.local(ms(t), pose(x)));
    const auto fix = observation(core, t, pose(x, .03), axis);
    if (i < 3) {
      ASSERT_EQ(core.correct_directional(fix, id), "directional_accepted");
      EXPECT_NEAR(core.anchor()->translation().x(), 0., 1e-12);
    } else {
      EXPECT_EQ(core.correct_directional(fix, id), "directional_axis_conflict");
      EXPECT_EQ(core.status(ms(t)).state, State::degraded);
    }
  }
  EXPECT_EQ(core.last_global(), ms(1000));
}

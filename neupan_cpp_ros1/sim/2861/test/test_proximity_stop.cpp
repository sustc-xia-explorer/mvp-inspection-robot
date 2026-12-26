#include <gtest/gtest.h>
#include <limits>
#include "neupan/proximity_stop.hpp"
#include "neupan/held_departure.hpp"
#include "livox_noise_quality.hpp"

using neupan::ProximityStop;

// Geometry-only checks using a body-frame sample and the first six intervals
// of the stopped B_reversal_v200_s42 prediction. No vehicle or scene runner.
class HeldDepartureTest : public ::testing::Test {
 protected:
  neupan::HeldDeparture gate;
  neupan::DynamicPrediction::Output tracks;
  neupan::Mat3X plan{3,7};
  neupan::Mat2X points{2,1};
  neupan::Vec2 cmd{.05,-.07}, measured{0.,0.};
  void SetUp() override {
    points << -.169,-.257;
    tracks.velocities=tracks.speed_growth=neupan::Mat2X::Zero(2,1);
    plan << 0.,.00075,.011062,.049580,.116949,.210871,.320557,
            0.,0.,-.000064,-.001520,-.009144,-.030378,-.069574,
            0.,-.00035,-.012163,-.063619,-.161743,-.282909,-.407;
  }
  bool tick(double stamp,bool held=true) {
    if (!gate.begin(held,stamp,.10,.14)) return false;
    const bool ok=gate.check(neupan::Vec3::Zero(),points,tracks,plan,.15,.118105,
                             measured,cmd,.495,.36,.071,.14);
    gate.end();
    return ok;
  }
};
TEST_F(HeldDepartureTest, OnlyAfterStopAndThreeDistinctFrames) {
  for (int i=1;i<=5;++i) EXPECT_FALSE(tick(i*.1,false));
  EXPECT_FALSE(tick(.5)); // same sample as last normal tick
  EXPECT_FALSE(tick(.6));
  EXPECT_FALSE(tick(.7));
  EXPECT_TRUE(tick(.8));
  EXPECT_FALSE(tick(.8));
  EXPECT_EQ(gate.count,0);
  EXPECT_FALSE(tick(.9));
  EXPECT_FALSE(tick(1.));
  EXPECT_FALSE(tick(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(gate.count,0);
}
TEST_F(HeldDepartureTest, CommandAndFutureAndCurrentSweepMustAllSeparate) {
  measured<<.10,.1;
  EXPECT_FALSE(tick(.1));
  EXPECT_EQ(gate.count,0);
  measured.setZero();
  EXPECT_FALSE(tick(.2));EXPECT_FALSE(tick(.3));ASSERT_TRUE(tick(.4));
  measured<<.10,.1; // still swinging inward during actuator lag
  EXPECT_FALSE(tick(.5));EXPECT_EQ(gate.count,0);
  measured.setZero();
  cmd.y()=.07;
  EXPECT_FALSE(tick(.6));EXPECT_EQ(gate.count,0);
  cmd.y()=-.07;
  plan(2,2)=.015;
  EXPECT_FALSE(tick(.7));EXPECT_EQ(gate.count,0);
}
TEST_F(HeldDepartureTest, ClosingObstacleOrMissingSolutionRevokesPermission) {
  EXPECT_FALSE(tick(.1));EXPECT_FALSE(tick(.2));ASSERT_TRUE(tick(.3));
  tracks.velocities(1,0)=.05;
  EXPECT_FALSE(tick(.4));EXPECT_EQ(gate.count,0);
  tracks.velocities.setZero();
  EXPECT_FALSE(tick(.5));EXPECT_FALSE(tick(.6));
  ASSERT_TRUE(gate.begin(true,.7,.10,.14));
  gate.end(); // failed QP
  EXPECT_FALSE(gate.permitted);EXPECT_EQ(gate.count,0);
  points(1,0)=-.20;
  EXPECT_FALSE(tick(.8));EXPECT_EQ(gate.count,0);
}
TEST_F(HeldDepartureTest, BoundedCommandRetainsCurvature) {
  const auto scaled=gate.bounded({.4,-.6});
  EXPECT_NEAR(scaled.x(),gate.max_speed,1.e-10);
  EXPECT_NEAR(scaled.y()/scaled.x(),-1.5,1.e-10);
  EXPECT_TRUE(gate.bounded(neupan::Vec2::Zero()).isZero());
}
TEST(ProximityStop, InstantHoldAndThreeDistinctClearFrames) {
  ProximityStop gate;
  EXPECT_TRUE(gate.update(true,.25,.3,.04,1.,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,true)); // no extra sensor evidence
  EXPECT_EQ(gate.clearFrames(),1);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.2,true));
  EXPECT_FALSE(gate.update(false,.5,.3,.04,1.3,true));
}
TEST(ProximityStop, IntermittentNoiseHoldsImmediatelyAndDoesNotPermanentlyLatch) {
  ProximityStop gate;
  for (int event=0;event<10;++event) {
    const double t=1.+event;
    EXPECT_TRUE(gate.update(true,.22,.3,.04,t,true));
    EXPECT_TRUE(gate.update(false,.5,.3,.04,t+.1,true));
    EXPECT_TRUE(gate.update(false,.5,.3,.04,t+.2,true));
    EXPECT_FALSE(gate.update(false,.5,.3,.04,t+.3,true));
  }
}
TEST(ProximityStop, ActualPersistentObstacleNeverReleases) {
  ProximityStop gate;
  for (int i=0;i<100;++i) EXPECT_TRUE(gate.update(true,.22,.3,.04,i*.1,true));
}
TEST(ProximityStop, FreshEmptyScanReleasesButMissingOrFailedScanDoesNot) {
  const double empty=std::numeric_limits<double>::infinity();
  const double missing=std::numeric_limits<double>::quiet_NaN();
  ProximityStop gate;
  EXPECT_TRUE(gate.update(true,.08,.10,.04,1.,true));
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.1,true));
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.2,true));
  EXPECT_TRUE(gate.update(false,empty,.10,.04,missing,true));
  EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.3,true));
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.3,false));
  EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.4,true));
  EXPECT_TRUE(gate.update(false,empty,.10,.04,1.5,true));
  EXPECT_FALSE(gate.update(false,empty,.10,.04,1.6,true));
}
TEST(ProximityStop, InterruptedClearanceMustBeReconfirmed) {
  ProximityStop gate;
  EXPECT_TRUE(gate.update(true,.08,.10,.04,1.,true));
  EXPECT_TRUE(gate.update(false,.22,.10,.04,1.1,true));
  EXPECT_TRUE(gate.update(false,.22,.10,.04,1.2,true));
  EXPECT_TRUE(gate.update(false,.12,.10,.04,1.3,true));
  EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,.16,.10,.04,1.4,true));
  EXPECT_TRUE(gate.update(true,.09,.10,.04,1.5,true));
  EXPECT_TRUE(gate.update(false,.16,.10,.04,1.6,true));
  EXPECT_TRUE(gate.update(false,.16,.10,.04,1.7,true));
  EXPECT_FALSE(gate.update(false,.16,.10,.04,1.8,true));
}
TEST(ProximityStop, HysteresisAndFaultAndClockResetCannotCountAsClear) {
  ProximityStop gate;gate.hold();
  EXPECT_TRUE(gate.update(false,.31,.3,.04,1.,true));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,false));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.2,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,2.,true));EXPECT_EQ(gate.clearFrames(),1);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,.5,true));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,std::numeric_limits<double>::quiet_NaN(),.3,.04,.6,true));
}
TEST(LivoxQuality, AllConfidenceFieldsAreCheckedWithoutErasingMediumReturns) {
  using neupan_perception::unreliableLivoxReturn;
  EXPECT_FALSE(unreliableLivoxReturn(0));
  for (unsigned int shift:{0u,2u,4u}) {
    EXPECT_FALSE(unreliableLivoxReturn(1u<<shift));
    EXPECT_TRUE(unreliableLivoxReturn(2u<<shift));
    EXPECT_TRUE(unreliableLivoxReturn(3u<<shift));
  }
  EXPECT_FALSE(unreliableLivoxReturn(0x80));EXPECT_FALSE(unreliableLivoxReturn(0xc0));
}

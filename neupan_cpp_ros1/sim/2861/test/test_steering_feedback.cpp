// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "neupan/feedback_fit.hpp"
#include "neupan/nrmp.hpp"

namespace {
using namespace neupan;

TEST(FeedbackClock, ToleratesJitterWithoutAliasingAdjacentPeriods) {
  const Vec3 lag(.07,.05,.14);
  for (double dt:{.095,.099146,.1,.100988,.105})
    EXPECT_EQ(feedbackGrid(dt,.1,.02,lag),5);
  for (double dt:{0.,-.1,.08,.081748,.09499,.10501,.117869,.12,.15,.2,
                  std::numeric_limits<double>::quiet_NaN()})
    EXPECT_EQ(feedbackGrid(dt,.1,.02,lag),0);
  EXPECT_EQ(feedbackGrid(.1,.1,0.,lag),0);
  EXPECT_EQ(feedbackGrid(.1,.1,.02,Vec3(.07,.05,.201)),0);
  EXPECT_EQ(feedbackGrid(.1,.1,.02,Vec3(.101,.05,.14)),0);
  EXPECT_EQ(feedbackGrid(.1,0.,.02,lag),5);
  EXPECT_EQ(feedbackGrid(.049,.05,.01,Vec3::Zero()),5);
  EXPECT_EQ(feedbackGrid(.1,.1,.005,lag),0);
}

TEST(FeedbackClock, RollingRestartUsesConsistentTwistsOnly) {
  DualAckermannLimits d;
  d.steering_rate=1.45;
  FeedbackAngles a;
  const Vec2 turn(.014,.042);
  for(const Vec2& bad:{Vec2(0.,0.),Vec2(.003,.009),Vec2(-.014,-.042),Vec2(.014,-.042),
                      Vec2(.014,.24),Vec2(.014,std::numeric_limits<double>::quiet_NaN())}) {
    a.seedRolling(bad,turn,.1,d);
    a.seedRolling(turn,bad,.1,d);
    EXPECT_TRUE(a.front.isZero());
  }
  a.seedRolling(turn,Vec2(.022,.0584),.1,d);
  EXPECT_NEAR(a.front.x(),std::atan2(.175*3.,1.-.125*3.),1.e-9);
  EXPECT_NEAR(a.front.y(),std::atan2(.175*3.,1.+.125*3.),1.e-9);
  EXPECT_FALSE(a.valid);
  a.valid=true;
  const Vec2 prior=a.front;
  a.seedRolling(Vec2(.1,0.),Vec2(.1,0.),.1,d);
  EXPECT_TRUE(a.front.isApprox(prior));
}

NRMP makeOptimizer(double limit=DualAckermannLimits().rolling_steering_limit) {
  auto robot=Robot::rectangle(Kinematics::DualAckermann,15,.15,{.82,.95},{1.3,2.2},.495,.36);
  robot.dual.steering_rate=1.45;
  robot.dual.rolling_steering_limit=limit;
  NRMPParams params;
  params.steering_memory=params.alignment_memory=true;
  params.alignment_sync_s=.21;
  params.rate_delays={.07,.05,.14};
  return NRMP(robot,params);
}

class SteeringSync : public ::testing::Test {
 protected:
  NRMP qp=makeOptimizer();
  WheelFeedback fb;
  const Vec2 straight{.1,0.};
  void SetUp() override {
    // Establish a turn at rest. The next drive command asks for straight
    // travel while feedback is rolling, which latches the alignment memory.
    const Vec2 turn{.1,.20};
    for(int i=0;i<4;++i) qp.observeCommand(&turn,.1,&fb);
    fb.now=straight;
    qp.observeCommand(&straight,.099,&fb);
    ASSERT_TRUE(qp.steeringAligning());
    fb.estimate_valid=true;
    fb.estimated_front.setZero();
  }
};

TEST_F(SteeringSync, RequiresContinuousReliableRollingFeedback) {
  for(int i=0;i<2;++i) qp.observeCommand(&straight,.101,&fb);
  EXPECT_FALSE(qp.steeringSynced());
  fb.estimate_valid=false;
  qp.observeCommand(&straight,.12,&fb);
  fb.estimate_valid=true;
  qp.observeCommand(&straight,.099,&fb);
  qp.observeCommand(&straight,.101,&fb);
  ASSERT_TRUE(qp.steeringAligning());
  EXPECT_FALSE(qp.steeringSynced());
  auto band=qp.observeCommand(&straight,.1003,&fb);
  EXPECT_TRUE(qp.steeringSynced());
  EXPECT_FALSE(qp.steeringAligning());
  EXPECT_TRUE(qp.steeringAngles().isZero());
  EXPECT_LT(band.x(),0.);
  EXPECT_GT(band.y(),0.);
  qp.observeCommand(&straight,.101,&fb);
  EXPECT_FALSE(qp.steeringSynced());
}

TEST_F(SteeringSync, RejectsHeldOrImpossibleDelayedEstimate) {
  const Vec2 before=qp.steeringAngles();
  for(int i=0;i<12;++i) {
    fb.estimated_held=i<3;
    if(i==3) fb.estimated_front={.2485,-.0973};
    if(i==6) fb.estimated_front.setConstant(1.2);
    if(i==9) fb.estimated_front.setConstant(std::numeric_limits<double>::quiet_NaN());
    qp.observeCommand(&straight,.1,&fb);
    EXPECT_FALSE(qp.steeringSynced());
    EXPECT_TRUE(qp.steeringAligning());
    EXPECT_TRUE(qp.steeringAngles().isApprox(before));
  }
}

TEST_F(SteeringSync, StandstillCanSlewButCannotResyncFromMotion) {
  fb.now.setZero();
  for (int i=0;i<5;++i) {
    const Vec2 before=qp.steeringAngles();
    qp.observeCommand(&straight,.1,&fb);
    EXPECT_FALSE(qp.steeringSynced());
    EXPECT_LE((qp.steeringAngles()-before).cwiseAbs().maxCoeff(),.1450001);
  }
}

TEST_F(SteeringSync, VerifyFieldTrackingBeforeCorrectingTwoHeldObservers) {
  fb.rolling_curvature=DualAckermannLimits().rollingCurvature();
  fb.estimated_held=true;
  fb.prior={.14,0.};
  for(int i=0;i<5;++i) qp.observeCommand(&straight,.1,&fb);
  ASSERT_FALSE(qp.steeringSynced());
  ASSERT_TRUE(qp.steeringAligning());
  fb.prior=fb.now=Vec2(.1,.09);
  for(int i=0;i<5;++i) qp.observeCommand(&straight,.1,&fb);
  ASSERT_FALSE(qp.steeringSynced());
  ASSERT_TRUE(qp.steeringAligning());
  fb.prior=fb.now=straight;
  qp.observeCommand(&straight,.1,&fb);
  qp.observeCommand(&straight,.1,&fb);
  EXPECT_FALSE(qp.steeringSynced());
  qp.observeCommand(&straight,.1,&fb);
  EXPECT_TRUE(qp.rollingSynced());
  EXPECT_FALSE(qp.steeringAligning());
}

TEST(SteeringRecovery, FieldObserverUsesThePhysicalRollingCone) {
  DualAckermannLimits limits;
  for (double sign:{-1.,1.}) {
    auto qp=makeOptimizer();
    WheelFeedback fb;
    fb.rolling_curvature=limits.rollingCurvature();
    const Vec2 request(.02,sign*.09);
    for (int i=0;i<10;++i) qp.observeCommand(&request,.1,&fb);
    EXPECT_NEAR(qp.steeringAngles().cwiseAbs().maxCoeff(),limits.rolling_steering_limit,1.e-8);
    EXPECT_DOUBLE_EQ(request.y(),sign*.09);
    EXPECT_TRUE(WheelFeedback::steeringInput(request,0.).isApprox(request));
  }
}

TEST(SteeringRecovery, FieldRestartAtLargeSteerNeedsSustainedDriveIntoTheTurn) {
  for(double sign:{-1.,1.}) {
    WheelFeedback fb;
    auto limits=DualAckermannLimits();
    limits.rolling_steering_limit=64.*M_PI/180.;
    auto qp=makeOptimizer(limits.rolling_steering_limit);
    fb.rolling_curvature=limits.rollingCurvature();
    const Vec2 turn{.1,sign*.1*fb.rolling_curvature};
    for(int i=0;i<10;++i) qp.observeCommand(&turn,.1,&fb);
    const Vec2 start{.05,sign*.07};
    qp.observeCommand(&start,.1,&fb);
    ASSERT_TRUE(qp.steeringAligning());
    const Vec2 rolling{.2,sign*.70};
    fb.estimate_valid=fb.estimated_held=true;
    auto tick=[&](double speed,double yaw){
      fb.prior=fb.now;
      fb.now={speed,sign*yaw};
      qp.observeCommand(&rolling,.1,&fb);
    };
    for (double speed:{.055,.07,.09}) tick(speed,-.08);
    EXPECT_TRUE(qp.steeringAligning());
    tick(.11,.12);
    tick(.13,.22);
    tick(.10,.20);  // braking breaks the sequence
    tick(.12,.15);
    tick(.15,.25);
    EXPECT_TRUE(qp.steeringAligning());
    EXPECT_FALSE(qp.steeringSynced());
    const Vec2 before=qp.steeringAngles();
    tick(.18,.32);
    EXPECT_FALSE(qp.steeringAligning());
    EXPECT_TRUE(qp.rollingSynced());
    EXPECT_LE((qp.steeringAngles()-before).cwiseAbs().maxCoeff(),.1450001);
  }
}

TEST(SteeringRecovery, RequiresEmptyBandAndSustainedConsistentRoll) {
  auto qp=makeOptimizer();
  WheelFeedback fb;
  const Vec2 left(.1,.457),right(.1,-.457),straight(.1,0.);
  for (int i=0;i<10;++i) qp.observeCommand(&left,.1,&fb);
  for (int i=0;i<5;++i) qp.observeCommand(&right,.1,&fb);
  ASSERT_GT(qp.observedBand().x(),qp.observedBand().y());
  fb.estimate_valid=fb.estimated_held=true;
  fb.prior=fb.now=Vec2(.008,-.008);
  for (int i=0;i<2;++i) qp.observeCommand(&straight,.1,&fb);
  EXPECT_FALSE(qp.steeringSynced());
  fb.prior.y()=.008;
  qp.observeCommand(&straight,.1,&fb);
  fb.prior=fb.now;
  for (int i=0;i<2;++i) qp.observeCommand(&straight,.1,&fb);
  EXPECT_FALSE(qp.steeringSynced());
  qp.observeCommand(&straight,.1,&fb);
  EXPECT_TRUE(qp.rollingSynced());
  EXPECT_TRUE(qp.steeringSynced());
  EXPECT_LT(qp.observedBand().x(),qp.observedBand().y());
  EXPECT_LT(qp.steeringAngles().y(),0.);
}
}  // namespace

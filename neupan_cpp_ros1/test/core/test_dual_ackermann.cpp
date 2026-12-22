#include <gtest/gtest.h>
#include "neupan/neupan_planner.hpp"
#include <cmath>

using namespace neupan;
TEST(DualAckermann, WheelGeometryAndCenterSpin) {
  DualAckermannLimits d;
  for (const Vec2 u:{Vec2(.15,0.),Vec2(.12,.2),Vec2(0.,.4),Vec2(0.,-.4)}) {
    const auto wheels=dualAckermannWheels(u,d);
    for (int i=0;i<4;++i) {
      const double x=(i<2?1.:-1.)*d.axle_distance/2.,y=(i%2==0?1.:-1.)*d.track_width/2.;
      EXPECT_NEAR(wheels[i].speed*std::cos(wheels[i].steering),u(0)-u(1)*y,1e-12);
      EXPECT_NEAR(wheels[i].speed*std::sin(wheels[i].steering),u(1)*x,1e-12);
      EXPECT_LE(std::abs(wheels[i].steering),d.steering_limit);
    }
  }
  const auto spin=dualAckermannWheels(Vec2(0.,.4),d);
  EXPECT_NEAR(std::abs(spin[0].steering),std::atan2(.350,.250),1e-12);
  EXPECT_LT(spin[0].speed,0.);EXPECT_GT(spin[1].speed,0.);
  auto r=Robot::rectangle(Kinematics::DualAckermann,10,.1,Vec2(.18,.4),Vec2(.2,.6),.495,.36);
  Vec3 s(.3,-.2,.4);
  for(int i=0;i<100;++i)s=r.predict(s,Vec2(0.,.4));
  EXPECT_NEAR(s.x(),.3,1e-12);EXPECT_NEAR(s.y(),-.2,1e-12);
}
TEST(DualAckermann, LinearizationMatchesFiniteDifference) {
  auto r=Robot::rectangle(Kinematics::DualAckermann,10,.1,Vec2(.18,.4),Vec2(.2,.6),.495,.36);
  const Vec3 s(.3,.8,1.1);const Vec2 u(.12,.2);Mat33 A;Mat32 B;Vec3 C;
  r.linearize(s,u,A,B,C);
  EXPECT_LT((r.predict(s,u)-A*s-B*u-C).norm(),1e-10);
  for (int i=0;i<3;++i) {Vec3 delta=Vec3::Zero();delta(i)=1e-6;EXPECT_LT(((r.predict(s+delta,u)-r.predict(s-delta,u))/2e-6-A.col(i)).norm(),1e-8);}
}
static NeuPANPlanner planner() {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann.yaml",std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
}
TEST(DualAckermann, UnknownRearDoesNotAuthorizeRotation) {
  auto p=planner();Vec3 s=Vec3::Zero();p.updateInitialPathFromGoal(s,Vec3(-1.,0.,0.));
  for(int i=0;i<5;++i) {NeuPANPlanner::Info info;const auto u=p.forward(s,Mat2X(2,0),info);EXPECT_NEAR(u.norm(),0.,1e-7);EXPECT_EQ(info.motion_phase,"await_rotation_clearance");}
}
TEST(DualAckermann, PermissionAllowsSpinWithNoReverseTranslation) {
  auto p=planner();Vec3 s=Vec3::Zero();p.setRotationClearanceKnown(true);p.updateInitialPathFromGoal(s,Vec3(-1.,0.,0.));
  NeuPANPlanner::Info info;const auto u=p.forward(s,Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_EQ(info.motion_phase,"center_spin");EXPECT_NEAR(u(0),0.,1e-7);EXPECT_GT(std::abs(u(1)),1e-3);
}
TEST(DualAckermann, ForwardQpMeetsRollingCone) {
  auto p=planner();Vec3 s=Vec3::Zero();p.updateInitialPathFromGoal(s,Vec3(1.,.3,0.));
  NeuPANPlanner::Info info;const auto u=p.forward(s,Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_GE(u(0),0.);EXPECT_LE(std::abs(u(1)),p.robot().dual.rollingCurvature()*u(0)+1e-7);
}
TEST(DualAckermann, ArcLookaheadDoesNotCollapseOnDenseCurveSamples) {
  double errors[2];int k=0;
  for(int n:{60,120}) {
    auto p=planner();std::vector<InitialPath::PathPoint> path;
    for(int i=0;i<=n;++i) {const double t=std::acos(-1.)/2.*i/n;path.emplace_back(std::cos(t),std::sin(t),t+std::acos(-1.)/2.,1.);}
    p.setInitialPath(path);p.setRotationClearanceKnown(true);
    NeuPANPlanner::Info info;p.forward(Vec3(1.04,.02,std::acos(-1.)/2.),Mat2X(2,0),info);
    EXPECT_EQ(info.motion_phase,"forward_tracking");errors[k++]=info.heading_error;
  }
  EXPECT_NEAR(errors[0],errors[1],.04);
}
// Reproduce the original NEAR20 inputs and check the same boundary conditions
// at the current profile's command jerk. A single step changes v by j * dt^2.
class DualJerk : public testing::TestWithParam<const char*> {
 protected:
  NeuPANPlanner makePlanner() const {
    return NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+GetParam(),
                                    std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
  }
};
INSTANTIATE_TEST_SUITE_P(Profiles, DualJerk, testing::Values(
    "/profiles/archive/fw_mini_dual_ackermann_near20_v1.yaml", "/fw_mini_dual_ackermann.yaml"));
TEST_P(DualJerk, FirstQpCommandUsesMeasuredAccelerationForJerkBound) {
  auto p=makePlanner();Vec3 s=Vec3::Zero();p.updateInitialPathFromGoal(s,Vec3(1.,0.,0.));
  const double jerk=p.config().dual.command_linear_jerk;
  NeuPANPlanner::Info info;const auto first=p.forward(s,Mat2X(2,0),info);
  // OSQP is configured with absolute tolerance 1e-5.
  EXPECT_TRUE(info.solved);EXPECT_GT(first(0),0.);EXPECT_LE(first(0),jerk*.1*.1+1e-5);
  p.setAppliedCommand(first,.1);s=p.robot().predict(s,first);
  const auto second=p.forward(s,Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);
  EXPECT_LE((second(0)-first(0))/.1,first(0)/.1+jerk*.1+1e-5);
}
TEST_P(DualJerk, InfeasibleFeedbackJerkCannotForceReverseAtStop) {
  auto p=makePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(1.,0.,0.));
  const double scale=p.config().dual.command_linear_jerk/.4;
  p.setAppliedCommand(Vec2(.00528*scale,0.),.1);
  p.setAppliedCommand(Vec2(.00024*scale,0.),.1);
  NeuPANPlanner::Info info;const auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_TRUE(info.jerk_boundary_recovery);
  EXPECT_NEAR(u(0),0.,1e-5);EXPECT_GE(u(0),0.);
}
TEST_P(DualJerk, RecoveryChecksTheWholePredictionHorizonAtStop) {
  auto p=makePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(1.,0.,0.));
  const double scale=p.config().dual.command_linear_jerk/.4;
  p.setAppliedCommand(Vec2(.01464*scale,0.),.1);
  p.setAppliedCommand(Vec2(.00552*scale,0.),.1);
  // A first-step check allows v=0.0004*scale. At the second step even
  // maximum positive jerk forces v<0; detect the empty continuation now.
  NeuPANPlanner::Info info;const auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_TRUE(info.jerk_boundary_recovery);
  EXPECT_NEAR(u(0),0.,1e-5);EXPECT_GE(u(0),0.);
}
TEST(DualAckermann, RevokingRotationClearanceBrakesAndWaits) {
  auto p=planner();Vec3 s=Vec3::Zero();p.updateInitialPathFromGoal(s,Vec3(-1.,0.,0.));
  p.setRotationClearanceKnown(true);NeuPANPlanner::Info info;
  for (int i=0;i<12;++i) {
    const auto u=p.forward(s,Mat2X(2,0),info);s=p.robot().predict(s,u);p.setAppliedCommand(u,.1);
  }
  p.setRotationClearanceKnown(false);
  for (int i=0;i<35;++i) {
    const auto u=p.forward(s,Mat2X(2,0),info);
    EXPECT_NE(info.motion_phase,"center_spin");EXPECT_NEAR(u(0),0.,1e-6);
    s=p.robot().predict(s,u);p.setAppliedCommand(u,.1);
  }
  EXPECT_EQ(info.motion_phase,"await_rotation_clearance");
  EXPECT_NEAR(p.appliedControl().norm(),0.,1e-5);
}
TEST_P(DualJerk, StopRecoveryKeepsYawCompatibleWithZeroRollingSpeed) {
  auto p=makePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(1.,0.,0.));
  const double scale=p.config().dual.command_linear_jerk/.4;
  p.setAppliedCommand(Vec2(.01464*scale,.021),.1);
  p.setAppliedCommand(Vec2(.00552*scale,.003),.1);
  NeuPANPlanner::Info info;const auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_TRUE(info.jerk_boundary_recovery);
  EXPECT_NEAR(u.norm(),0.,1e-5);
}
// These two regressions exercise the earlier stop/spin corner policy. Keep
// their policy explicit when the deployed profile switches to rolling turns.
static NeuPANPlanner stopSpinCornerPlanner() {
  auto source=planner();auto cfg=source.config();
  cfg.dual.continuous_turns=false;cfg.dual.curvature_reference=false;
  cfg.dual.heading_enter=std::acos(-1.)/6.;cfg.dual.corner_angle=35.*std::acos(-1.)/180.;
  cfg.dual.lookahead=.24;cfg.local_avoidance.enabled=false;cfg.dynamic_avoidance.enabled=false;
  return NeuPANPlanner(cfg);
}
TEST(DualAckermann, CertifiedSlowCornerHandoverDoesNotRequireTouchingVertex) {
  auto p=stopSpinCornerPlanner();std::vector<InitialPath::PathPoint> path;
  path.emplace_back(-1.5,-1.,0.,1.);path.emplace_back(0.,-1.,1.57,1.);path.emplace_back(0.,1.5,1.57,1.);
  p.setInitialPath(path);p.setRotationClearanceKnown(true);
  p.setAppliedCommand(Vec2(.008,0.),.1);p.setAppliedCommand(Vec2(.008,0.),.1);
  NeuPANPlanner::Info info;p.forward(Vec3(-.065,-1.,0.),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"brake_before_turn");
}
TEST(DualAckermann, TurnHeadingUsesExecutedStopPoseAfterBrakingOvershoot) {
  auto p=stopSpinCornerPlanner();std::vector<InitialPath::PathPoint> path;
  path.emplace_back(-1.,0.,0.,1.);path.emplace_back(0.,0.,1.57,1.);path.emplace_back(0.,1.,1.57,1.);
  p.setInitialPath(path);p.setRotationClearanceKnown(true);
  p.setAppliedCommand(Vec2(.04,0.),.1);p.setAppliedCommand(Vec2(.04,0.),.1);
  NeuPANPlanner::Info info;p.forward(Vec3(-.05,0.,0.),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"brake_before_turn");
  p.setAppliedCommand(Vec2::Zero(),.1);p.setAppliedCommand(Vec2::Zero(),.1);
  p.forward(Vec3(.06,0.,0.),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"center_spin");
  EXPECT_NEAR(info.heading_error,std::atan2(.24,-.06),1e-8);
  EXPECT_GT(info.heading_error,std::acos(-1.)/2.);
}

TEST(DualAckermann, CommissioningCapUpdatesRobotReferenceAndQpTogether) {
  auto p=NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin",.05);
  EXPECT_DOUBLE_EQ(p.config().max_speed(0),.05);EXPECT_DOUBLE_EQ(p.config().ref_speed,.05);
  EXPECT_DOUBLE_EQ(p.robot().max_speed(0),.05);
  p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.,0.,0.));Vec3 state=Vec3::Zero();
  for(int i=0;i<30;++i) {
    NeuPANPlanner::Info info;auto u=p.forward(state,Mat2X(2,0),info);
    EXPECT_LE(u(0),.05+1e-6);EXPECT_GE(u(0),0.);p.setAppliedCommand(u,.1);state=p.robot().predict(state,u);
  }
}

static NeuPANPlanner smoothPlanner() {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann_smooth.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
}

TEST(DualAckermann, ContinuousPolicySpinsOnlyAboveOneHundredDegrees) {
  for (double degrees:{30.,90.,99.,100.,101.,180.}) {
    auto p=smoothPlanner();const double angle=degrees*std::acos(-1.)/180.;
    p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.*std::cos(angle),2.*std::sin(angle),0.));
    p.setRotationClearanceKnown(true);NeuPANPlanner::Info info;
    const auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
    ASSERT_TRUE(info.solved) << degrees;
    EXPECT_EQ(info.motion_phase,degrees>100. ? "center_spin" : "forward_tracking") << degrees;
    EXPECT_GE(u(0),0.);
    if (degrees<=100.) EXPECT_LE(std::abs(u(1)),p.robot().dual.rollingCurvature()*u(0)+1e-7);
  }
}

TEST(DualAckermann, ContinuousProjectionLeavesOldCornerBehindAfterRollingTurn) {
  auto p=smoothPlanner();std::vector<InitialPath::PathPoint> path;
  for (const Vec3 s:{Vec3(-2.,-1.5,0.),Vec3(0.,-1.5,1.57),Vec3(0.,1.,0.),Vec3(2.,1.,0.)})
    path.emplace_back(s(0),s(1),s(2),1.);
  p.setInitialPath(path);p.setRotationClearanceKnown(true);
  NeuPANPlanner::Info info;
  p.forward(Vec3(.1695,.9679,.4616),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"forward_tracking");EXPECT_TRUE(info.solved);
  EXPECT_GT(info.ref_s(0,info.ref_s.cols()-1),.195);
}

TEST(DualAckermann, ContinuousRightAngleDoesNotDemandRearRotationPermission) {
  auto p=smoothPlanner();std::vector<InitialPath::PathPoint> path;
  path.emplace_back(-1.5,-1.,0.,1.);path.emplace_back(0.,-1.,1.57,1.);path.emplace_back(0.,1.5,1.57,1.);
  p.setInitialPath(path);p.setRotationClearanceKnown(false);NeuPANPlanner::Info info;
  p.forward(Vec3(-.065,-1.,0.),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"forward_tracking");EXPECT_TRUE(info.solved);
}

TEST(DualAckermann, RollingCornerReferenceDoesNotRemainBehindTheMovingBody) {
  auto p=smoothPlanner();std::vector<InitialPath::PathPoint> path;
  path.emplace_back(-2.,-1.5,0.,1.);path.emplace_back(0.,-1.5,1.57,1.);path.emplace_back(0.,1.,1.57,1.);
  p.setInitialPath(path);p.setRotationClearanceKnown(true);NeuPANPlanner::Info info;
  p.forward(Vec3(-.1737,-1.388,.7829),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"forward_tracking");EXPECT_TRUE(info.solved);
  EXPECT_GT(info.ref_s(1,info.ref_s.cols()-1),-1.37);
  EXPECT_LT((info.ref_s.col(0)-Vec3(-.1737,-1.388,.7829)).norm(),1e-8);
}

TEST(DualAckermann, CurvatureReferenceStartsFromTheMeasuredAcceleration) {
  auto p=smoothPlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.,.4,0.));
  NeuPANPlanner::Info info;p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_TRUE(info.solved);EXPECT_NEAR(info.ref_s.col(0).norm(),0.,1e-10);
  EXPECT_LE(info.ref_s.col(1).head<2>().norm(),.0004+1e-8);
  EXPECT_GE(info.ref_s(0,info.ref_s.cols()-1),.025);
}

TEST(DualAckermann, ContinuousUTurnStillRequiresRearCoverage) {
  auto p=smoothPlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(-1.,0.,0.));
  NeuPANPlanner::Info info;const auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_EQ(info.motion_phase,"await_rotation_clearance");EXPECT_NEAR(u.norm(),0.,1e-7);
}

static NeuPANPlanner speedPreviewPlanner() {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/../test/data/fw_mini_speed_v8_sim.yaml",
                                std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
}
TEST(DualAckermann, PreviewIsOptInAndRequiresObservation) {
  EXPECT_FALSE(planner().config().dual.preview_speed);
  auto c=speedPreviewPlanner().config();
  EXPECT_TRUE(c.dual.preview_speed);
  c.dynamic_avoidance.enabled=false;
  EXPECT_THROW(NeuPANPlanner::validate(c),std::runtime_error);
}
TEST(DualAckermann, PreviewSeparatesContinuousWallFromBlindOpening) {
  auto cruise=[](int count) {
    auto p=speedPreviewPlanner();
    Vec3 pose=Vec3::Zero();
    p.updateInitialPathFromGoal(pose,Vec3(7.,0.,0.));
    Mat2X points(2,count);
    for (int j=0;j<count;++j) points.col(j)=Vec2(.25+.05*j,1.);
    NeuPANPlanner::Info info;
    for (int i=0;i<30;++i) p.forward(pose,points,info);
    return double(info.ref_s(0,info.ref_s.cols()-1));
  };
  const double clear=cruise(0);
  EXPECT_NEAR(cruise(90),clear,1e-5);
  EXPECT_LT(cruise(8),.45);
}

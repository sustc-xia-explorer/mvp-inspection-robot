#include <gtest/gtest.h>
#include "neupan/execution_feedback.hpp"
#include "neupan/neupan_planner.hpp"
#include <limits>

using namespace neupan;

static NeuPANPlanner hardwarePlanner() {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin",.08);
}

TEST(ExecutionFeedback, TransientSignedMotionRemainsObservable) {
  ExecutionFeedback f;
  EXPECT_TRUE(f.observe(Vec3::Zero(),1.));
  EXPECT_TRUE(f.observe(Vec3(-.016,0.,.09),1.02));
  EXPECT_DOUBLE_EQ(f.raw()(0),-.016);
  EXPECT_TRUE(f.transient());
  EXPECT_TRUE(f.observe(Vec3(.018,0.,.02),1.04));
  EXPECT_TRUE(f.reason().empty());
  EXPECT_TRUE(f.observe(Vec3(.318,0.,0.),1.06));
  EXPECT_DOUBLE_EQ(f.raw()(0),.318);
  EXPECT_GE(f.transientSamples(),2u);
}

TEST(ExecutionFeedback, PersistentReverseAndOverspeedStillFault) {
  for (double speed:{-.016,.318}) {
    ExecutionFeedback f;bool accepted=true;
    f.observe(Vec3::Zero(),1.);
    for (int i=1;i<=20;++i) accepted=f.observe(Vec3(speed,0.,0.),1.+i*.02);
    EXPECT_FALSE(accepted);
    EXPECT_FALSE(f.reason().empty());
    EXPECT_TRUE(f.observe(Vec3::Zero(),1.5));
    EXPECT_TRUE(f.reason().empty());
  }
}

TEST(ExecutionFeedback, GrossAndLateralExcursionsAreImmediateFaults) {
  for (const Vec3 raw:{Vec3(-.1,0.,0.),Vec3(.4,0.,0.),Vec3(0.,.02,0.),
      Vec3(0.,0.,2.1),Vec3(std::numeric_limits<double>::quiet_NaN(),0.,0.)}) {
    ExecutionFeedback f;EXPECT_FALSE(f.observe(raw,1.));EXPECT_FALSE(f.reason().empty());
  }
}

TEST(ExecutionFeedback, NoResponseDoesNotResetEveryCommandToTheFirstJerkStep) {
  auto p=hardwarePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.,0.,0.));
  Vec2 previous=Vec2::Zero();
  for (int i=0;i<20;++i) {
    p.setMeasuredMotion(Vec2::Zero());p.setCommandInterval(.1);
    NeuPANPlanner::Info info;auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
    ASSERT_TRUE(info.solved) << i << " status=" << info.solver_status;
    EXPECT_GE(u(0),0.);EXPECT_LE(u(0),.08+1e-6);
    EXPECT_LE(std::abs(u(0)-previous(0)),.03+1e-6);previous=u;
  }
  EXPECT_GT(previous(0),.05);
  EXPECT_DOUBLE_EQ(p.measuredMotion().norm(),0.);
}

TEST(ExecutionFeedback, SignedYawTransientCannotMakeTheForwardConeInfeasible) {
  auto p=hardwarePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.,0.,0.));
  for (int i=0;i<35;++i) {
    const Vec2 raw(i%5 ? .012 : -.016,i%3 ? .09 : -.04);
    p.setMeasuredMotion(raw);p.setCommandInterval(.1);
    NeuPANPlanner::Info info;auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
    ASSERT_TRUE(info.solved) << i << " status=" << info.solver_status;
    EXPECT_GE(u(0),0.);
    EXPECT_LE(std::abs(u(1)),p.robot().dual.rollingCurvature()*u(0)+1e-6);
    EXPECT_TRUE(p.measuredMotion().isApprox(raw));
  }
}

TEST(ExecutionFeedback, SpinRampsButWaitsForActualStop) {
  auto p=hardwarePlanner();p.setRotationClearanceKnown(true);
  p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(-2.,0.,0.));
  p.setMeasuredMotion(Vec2(.02,.02));
  NeuPANPlanner::Info info;p.forward(Vec3::Zero(),Mat2X(2,0),info);
  EXPECT_NE(info.motion_phase,"center_spin");
  Vec2 u=Vec2::Zero();
  for (int i=0;i<10;++i) {
    p.setMeasuredMotion(Vec2::Zero());u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
    ASSERT_TRUE(info.solved);EXPECT_NEAR(u(0),0.,1e-7);
  }
  EXPECT_EQ(info.motion_phase,"center_spin");EXPECT_GT(std::abs(u(1)),.1);
}

TEST(ExecutionFeedback, DisabledCommandHistoryCannotAccumulateAnEnableJump) {
  auto p=hardwarePlanner();p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(2.,0.,0.));
  p.setMeasuredMotion(Vec2::Zero());
  for (int i=0;i<15;++i) {NeuPANPlanner::Info info;p.forward(Vec3::Zero(),Mat2X(2,0),info);}
  EXPECT_GT(p.appliedControl()(0),.04);
  p.resetCommandHistory();
  NeuPANPlanner::Info info;auto u=p.forward(Vec3::Zero(),Mat2X(2,0),info);
  const double dt=p.config().step_time;
  EXPECT_LE(u(0),p.config().dual.command_linear_jerk*dt*dt+1e-5);EXPECT_GE(u(0),0.);
}

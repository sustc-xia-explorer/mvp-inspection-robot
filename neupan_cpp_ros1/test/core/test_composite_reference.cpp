// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "neupan/neupan_planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using namespace neupan;
NeuPANPlanner::Config profile(const char* file="fw_mini_speed_v11_composite_sim.yaml") {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_TEST_DATA_DIR)+"/"+file,
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin").config();
}

TEST(CompositeReference, ExperimentIsOptIn) {
  const auto control=profile("fw_mini_speed_v11_f04_indoor_sim.yaml");
  const auto c=profile();
  EXPECT_EQ(control.dynamic_avoidance.passage_route_weight,0.);
  EXPECT_EQ(control.dynamic_avoidance.passage_return,0.);
  EXPECT_EQ(control.dynamic_avoidance.wide_arc_reserve,0.);
  EXPECT_EQ(control.dynamic_avoidance.wide_arc_padding,0.);
  EXPECT_EQ(control.dynamic_avoidance.stopped_turn_delay,0.);
  EXPECT_FALSE(control.dynamic_avoidance.continuous_crossings);
  EXPECT_FALSE(control.adjust.relative_state_qp);
  EXPECT_TRUE(c.dynamic_avoidance.continuous_crossings);
  EXPECT_GT(c.dynamic_avoidance.passage_route_weight,0.);
  EXPECT_GT(c.dynamic_avoidance.passage_return,c.dual.lookahead);
  EXPECT_EQ(c.ref_speed,control.ref_speed);
  EXPECT_EQ(c.collision_threshold,control.collision_threshold);
  EXPECT_EQ(c.adjust.d_min,control.adjust.d_min);
  EXPECT_EQ(c.adjust.d_max,control.adjust.d_max);
  EXPECT_EQ(c.adjust.solver_eps,control.adjust.solver_eps);
  for (const double bad:{-.1,std::numeric_limits<double>::infinity()}) {
    auto p=c;p.dynamic_avoidance.passage_route_weight=bad;
    EXPECT_THROW(NeuPANPlanner{p},std::exception);
    p=c;p.dynamic_avoidance.wide_arc_padding=bad;
    EXPECT_THROW(NeuPANPlanner{p},std::exception);
    p=c;p.dynamic_avoidance.passage_return=bad;
    EXPECT_THROW(NeuPANPlanner{p},std::exception);
    p=c;p.dynamic_avoidance.wide_arc_reserve=bad;
    EXPECT_THROW(NeuPANPlanner{p},std::exception);
    p=c;p.dynamic_avoidance.stopped_turn_delay=bad;
    EXPECT_THROW(NeuPANPlanner{p},std::exception);
  }
  auto p=c;p.dynamic_avoidance.passage_bias=0.;
  EXPECT_THROW(NeuPANPlanner{p},std::exception);
  p=c;p.dual.curvature_reference=false;
  EXPECT_THROW(NeuPANPlanner{p},std::exception);
}

TEST(CompositeReference, PoseTranslationPreservesAllCostsAndTheFirstControl) {
  auto c=profile();
  c.adjust.relative_state_qp=true;
  auto robot=Robot::rectangle(c.kinematics,c.receding,c.step_time,c.max_speed,c.max_acce,c.length,c.width);
  robot.dual=c.dual;
  const int n=robot.T,m=c.adjust.max_num;
  const auto solve=[&](const Vec3& pose) {
    NRMP qp(robot,c.adjust);
    Mat3X s(3,n+1);s.col(0)=pose;
    Mat2X u(2,n);u.row(0).setConstant(.46);u.row(1).setConstant(.17);
    for(int k=0;k<n;++k) s.col(k+1)=robot.predict(s.col(k),u.col(k));
    // A diagonal wall, and a soft crossing plane along another direction.
    std::vector<Mat> fa(n,Mat::Zero(m,2));
    std::vector<Vec> fb(n,Vec::Zero(m));
    for(int k=0;k<n;++k) for(int j=0;j<m;++j) {
      const Vec2 normal=Vec2(-1.,.08*j).normalized();
      fa[k].row(j)=normal.transpose();
      fb[k](j)=normal.dot(pose.head<2>())-.65-.01*j;
    }
    qp.setEncounter(Vec2::UnitX(),std::vector<double>(n,pose.x()+.51));
    const Vec2 before(.28,.025),accel=Vec2::Zero();
    return qp.solve(s,u,s,Vec::Constant(n,.63),fa,fb,&before,.1,&accel);
  };
  const Vec3 start(0.,0.,.13),shift(413.,-302.,4.*std::acos(-1.));
  const auto a=solve(start),b=solve(start+shift);
  ASSERT_TRUE(a.success);ASSERT_TRUE(b.success);
  EXPECT_LT((b.u-a.u).cwiseAbs().maxCoeff(),2.e-5);
  EXPECT_LT(((b.s.colwise()-shift)-a.s).cwiseAbs().maxCoeff(),2.e-5);
  EXPECT_NEAR(b.objective,a.objective,2.e-5);
  EXPECT_LT(a.u.row(0).sum()*robot.dt,.56);
}

Mat2X disc(double x,double y,double r=.20) {
  Mat2X p(2,34);
  for(int j=0;j<p.cols();++j) {
    const double theta=1.94+2.4*j/(p.cols()-1);
    p.col(j)=Vec2(x+r*std::cos(theta),y+r*std::sin(theta));
  }
  return p;
}

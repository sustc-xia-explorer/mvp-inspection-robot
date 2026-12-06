#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include "neupan/local_avoidance.hpp"
#include "neupan/neupan_planner.hpp"

namespace {
using namespace neupan;
std::vector<Vec2> global{{0.,0.},{4.,0.}};
Mat2X circle(double x=2.,double y=0.,double r=.2) {
  Mat2X p(2,120);
  for (int i=0;i<p.cols();++i) {
    const double a=2.*std::acos(-1.)*i/p.cols();p.col(i)=Vec2(x+r*std::cos(a),y+r*std::sin(a));
  }
  return p;
}
Mat2X corridor(bool blocked) {
  Mat2X p(2,blocked ? 322 : 202);int k=0;
  for (int i=0;i<101;++i) for (double sign:{-1.,1.}) p.col(k++)=Vec2(-1.+i*.06,sign*.65);
  if (blocked) p.rightCols(120)=circle();
  return p;
}
LocalAvoidanceOptions options() {LocalAvoidanceOptions o;o.enabled=true;return o;}
LocalDetour propose(const Mat2X& p,const LocalAvoidanceOptions& o) {
  return proposeLocalDetour(Vec3::Zero(),global,0,p,.495,.36,.4,2.6671937,o);
}

TEST(LocalAvoidance, SuppliesDetourWithoutChangingGlobalPath) {
  const auto original=global;
  const auto result=propose(circle(),options());
  ASSERT_TRUE(result.blocked);ASSERT_TRUE(result.changed);ASSERT_GT(result.route.size(),10u);
  EXPECT_EQ(global,original);EXPECT_TRUE(result.route.front().isApprox(Vec2::Zero()));
  EXPECT_TRUE(result.route.back().isApprox(global.back()));
  double deviation=0.;for (const auto& p:result.route) deviation=std::max(deviation,std::abs(p.y()));
  EXPECT_GT(deviation,.7);EXPECT_GE(result.clearance,.4);
}

TEST(LocalAvoidance, ClearNarrowCorridorIsNotBlockedByDesiredExtraBuffer) {
  const auto result=propose(corridor(false),options());
  EXPECT_FALSE(result.blocked);EXPECT_FALSE(result.changed);
  EXPECT_NEAR(result.clearance,.47,1e-9);
}

TEST(LocalAvoidance, NoFeasibleDetourKeepsBlockedStatus) {
  const auto result=propose(corridor(true),options());
  EXPECT_TRUE(result.blocked);EXPECT_FALSE(result.changed);EXPECT_TRUE(result.route.empty());
}

TEST(LocalAvoidance, EmptyScanDoesNotInventAPath) {
  const auto result=propose(Mat2X(2,0),options());
  EXPECT_FALSE(result.blocked);EXPECT_FALSE(result.changed);
}

TEST(LocalAvoidance, HeadingGateDoesNotVetoForwardSearch) {
  auto o=options();o.clearance_margin=.08;
  const auto r=proposeLocalDetour(Vec3(0.,.43,.75),global,0,circle(2.,.1),
      .495,.36,.3,2.6671937,o);
  ASSERT_TRUE(r.blocked);
  EXPECT_GT(r.search_attempts,0);EXPECT_GT(r.expanded,0);
  ASSERT_TRUE(r.changed)<<r.reason;
  EXPECT_TRUE(r.route.front().isApprox(Vec2(0.,.43)));
  EXPECT_EQ(r.strategy,"hybrid_forward");
  for (size_t i=1;i+1<r.route.size();++i) {
    const Vec2 a=r.route[i]-r.route[i-1],b=r.route[i+1]-r.route[i];
    const double turn=std::atan2(a.x()*b.y()-a.y()*b.x(),a.dot(b));
    EXPECT_LE(2.*std::abs(turn)/(a.norm()+b.norm()),2.6671937)
        <<"non-rolling join at "<<i;
  }
}

TEST(LocalAvoidance, ShortPreviewStillTriesKinematicSearch) {
  const std::vector<Vec2> route{{0.,0.},{.7,0.}};
  Mat2X obstacle(2,1);obstacle.col(0)=Vec2(.65,0.);
  auto o=options();o.clearance_margin=.08;
  const auto r=proposeLocalDetour(Vec3::Zero(),route,0,obstacle,.495,.36,.3,2.6671937,o);
  EXPECT_TRUE(r.blocked);EXPECT_NE(r.reason,"clear");
  // A blocked endpoint can be rejected without expanding nodes, but no
  // silent preview<0.8 early return remains.
  EXPECT_TRUE(r.search_attempts>0 || r.reason=="no_clear_rejoin_anchor");
}

TEST(LocalAvoidance, RemovedObstacleAllowsSmoothReturnToOriginalFromRecordedPose) {
  const std::vector<Vec2> original{{.189,.016},{3.642,-.150}};
  auto o=options();o.clearance_margin=.08;
  const Mat2X distant=circle(2.,2.,.1);
  const auto r=reconnectLocalRoute(Vec3(.759,.426,.750),original,0,distant,
      .495,.36,.3,2.6671937,o,1.7453292519943295);
  ASSERT_TRUE(r.changed)<<r.reason;
  EXPECT_EQ(r.strategy,"original_quintic");
  EXPECT_TRUE(r.route.front().isApprox(Vec2(.759,.426)));
  EXPECT_TRUE(r.route.back().isApprox(original.back()));
  EXPECT_GE(r.clearance,.3);
  const Vec2 first=r.route[1]-r.route[0];
  EXPECT_NEAR(std::atan2(first.y(),first.x()),.750,.02);
  for (size_t i=1;i+1<r.route.size();++i) {
    const Vec2 a=r.route[i]-r.route[i-1],b=r.route[i+1]-r.route[i];
    if (a.norm()<1e-8 || b.norm()<1e-8) continue;
    const double turn=std::atan2(a.x()*b.y()-a.y()*b.x(),a.dot(b));
    EXPECT_LT(2.*std::abs(turn)/(a.norm()+b.norm()),2.6671937);
  }
}

TEST(LocalAvoidance, PlannerRestoresOriginalWithoutReplacingTheGoal) {
  auto planner=NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
  planner.setInitialPath({{.189,.016,0.,1.},{3.642,-.150,0.,1.}});
  planner.setMeasuredMotion(Vec2::Zero());
  NeuPANPlanner::Info info;
  planner.forward(Vec3(.189,.016,0.),circle(2.,0.),info);
  ASSERT_TRUE(info.local_avoidance_active);
  const auto original=planner.ipath().initialPath();
  bool restored=false;
  planner.resetCommandHistory();
  for (int i=0;i<12;++i) {
    planner.forward(Vec3(.759,.426,.750),circle(2.,2.,.1),info);
    restored|=info.local_avoidance_reason=="rejoined_original";
  }
  EXPECT_TRUE(restored);EXPECT_FALSE(info.local_avoidance_blocked);
  EXPECT_FALSE(info.local_avoidance_active);
  EXPECT_EQ(planner.ipath().initialPath(),original);
}

TEST(LocalAvoidance, DisabledPolicyPreservesPreviousCoreBehavior) {
  LocalAvoidanceOptions disabled;
  const auto result=propose(circle(),disabled);
  EXPECT_FALSE(result.blocked);EXPECT_FALSE(result.changed);
}

TEST(LocalAvoidance, CanMoveAwayWhenAlreadyInsideExtraPlanningBuffer) {
  Mat2X points(2,1);points.col(0)=Vec2(-.5,.61);
  const auto result=propose(points,options());
  EXPECT_GT(result.clearance,.4);EXPECT_LT(result.clearance,.56);
  EXPECT_FALSE(result.blocked);EXPECT_FALSE(result.changed);
}

TEST(LocalAvoidance, InvalidPolicyParametersAreRejected) {
  auto planner=NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+"/fw_mini_dual_ackermann_navigation.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
  auto cfg=planner.config();cfg.local_avoidance.enabled=true;
  EXPECT_NO_THROW(NeuPANPlanner::validate(cfg));
  cfg.local_avoidance.sample_spacing=0.;EXPECT_THROW(NeuPANPlanner::validate(cfg),std::runtime_error);
  cfg.local_avoidance.sample_spacing=.05;cfg.local_avoidance.replan_margin=.5;
  EXPECT_THROW(NeuPANPlanner::validate(cfg),std::runtime_error);
}

TEST(LocalAvoidance, ShortRecordedApproachHasAForwardCurvatureDetour) {
  std::ifstream source(std::string(NEUPAN_TEST_DATA_DIR)+"/field_local_avoidance_20261205.txt");
  ASSERT_TRUE(source.good());int routes,obstacles;Vec3 state;
  source>>routes>>obstacles>>state(0)>>state(1)>>state(2);
  std::vector<Vec2> path(routes);Mat2X points(2,obstacles);
  for (auto& p:path) source>>p(0)>>p(1);
  for (int i=0;i<obstacles;++i) source>>points(0,i)>>points(1,i);
  ASSERT_FALSE(source.fail());
  auto opt=options();
  const auto detour=proposeLocalDetour(state,path,0,points,.495,.36,.4,2.6671937,opt);
  ASSERT_TRUE(detour.blocked);ASSERT_TRUE(detour.changed);
  EXPECT_TRUE(detour.route.front().isApprox(state.head<2>()));
  EXPECT_TRUE(detour.route.back().isApprox(path.back()));
  EXPECT_GE(detour.clearance,.4);
}
}  // namespace

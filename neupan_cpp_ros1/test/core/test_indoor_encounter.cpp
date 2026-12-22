// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "neupan/neupan_planner.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include <limits>

namespace {
using namespace neupan;

NeuPANPlanner::Config experiment() {
  return NeuPANPlanner::fromYaml(std::string(NEUPAN_TEST_DATA_DIR)+
      "/fw_mini_speed_v11_f04_indoor_sim.yaml",std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin").config();
}

Mat2X arc(double x,double y) {
  Mat2X p(2,24);
  for (int i=0;i<p.cols();++i) {
    const double angle=1.95+2.4*i/(p.cols()-1);
    p.col(i)=Vec2(x+.18*std::cos(angle),y+.18*std::sin(angle));
  }
  return p;
}

TEST(IndoorEncounter, NewMechanismsAreOptIn) {
  const auto base=NeuPANPlanner::fromYaml(std::string(NEUPAN_TEST_DATA_DIR)+
      "/fw_mini_speed_v11_ipc_sim.yaml",std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin").config();
  EXPECT_FALSE(base.dynamic_avoidance.encounter_prediction);
  EXPECT_FALSE(base.adjust.check_jerk_horizon);
  EXPECT_TRUE(base.adjust.acceleration_change_weight.isZero());
  EXPECT_EQ(base.dynamic_avoidance.min_motion_points,4);
  EXPECT_EQ(base.dynamic_avoidance.coast_duration,0.);
  EXPECT_EQ(base.dynamic_avoidance.crossing_entry_preview,0.);
  EXPECT_EQ(base.dual.reference_linear_jerk,0.);
  EXPECT_EQ(base.dual.reference_forward_acceleration,0.);
  EXPECT_EQ(base.dynamic_avoidance.crossing_commit_time,0.);
  const auto c=experiment();
  EXPECT_TRUE(c.dynamic_avoidance.nrmp_primary);
  EXPECT_FALSE(c.dynamic_avoidance.nrmp_static_recovery);
  EXPECT_DOUBLE_EQ(c.ref_speed,base.ref_speed);
  EXPECT_DOUBLE_EQ(c.max_speed.x(),base.max_speed.x());
  EXPECT_DOUBLE_EQ(c.collision_threshold,base.collision_threshold);
  EXPECT_DOUBLE_EQ(c.receding*c.step_time,2.25);
  auto invalid=c;
  invalid.dynamic_avoidance.coast_duration=.61;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  invalid=c;invalid.dynamic_avoidance.min_motion_points=3;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  invalid=c;invalid.adjust.encounter_weight=0.;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  invalid=c;invalid.adjust.acceleration_change_weight.x()=-1.;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  invalid=c;invalid.dynamic_avoidance.open_pass_after=.01;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  for (double t:{-.1,2.26,std::numeric_limits<double>::infinity()}) {
    invalid=c;invalid.dynamic_avoidance.crossing_entry_preview=t;
    EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  }
  invalid=c;invalid.dynamic_avoidance.acceleration_preview=0.;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  invalid=c;invalid.dual.reference_linear_jerk=c.dual.command_linear_jerk+.1;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  for (double value:{-.001,c.max_acce.x()+.01,std::numeric_limits<double>::quiet_NaN()}) {
    invalid=c;invalid.dual.reference_forward_acceleration=value;
    EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  }
  for (double value:{-.001,2.26,std::numeric_limits<double>::infinity()}) {
    invalid=c;invalid.dynamic_avoidance.crossing_commit_time=value;
    EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
  }
  invalid=c;invalid.adjust.adaptive_rho_ratio=1.;
  EXPECT_THROW(NeuPANPlanner{invalid},std::exception);
}

TEST(IndoorEncounter, ChangingVisibleSideOfBoxIsNotTranslation) {
  const auto c=experiment();
  DynamicPrediction tracker(c.dynamic_avoidance);
  // Seven scans around a fixed right angle, in mm along the two faces.
  // The centroid moves more than 5 cm while the visible side changes.
  const std::vector<std::vector<int>> distances={
    {-33,20,48,76,104,133,162,191,221,251,281,312,344,376,408,441},
    {-127,-19,22,50,78,107,136,165,194,224,255,286,317,349,382},
    {-341,-223,-119,-26,19,47,76,104,133,163,193,223,254,286,318},
    {-323,-221,-129,-46,11,39,68,96,126,156,186,217,248},
    {-324,-233,-150,-74,-5,26,55,84,114,144,175},
    {-337,-254,-178,-107,-43,9,38,67,97},
    {-358,-281,-209,-143,-82,-24,16}};
  for (std::size_t i=0;i<distances.size();++i) {
    Mat2X points(2,distances[i].size());
    for (std::size_t n=0;n<distances[i].size();++n) {
      const int mm=distances[i][n];
      points.col(n)=Vec2(.001*std::max(0,mm),.001*std::min(0,mm));
    }
    const auto& obs=tracker.update(points,1.3+.1*i);
    EXPECT_EQ(obs.moving_tracks,0) << i;
    EXPECT_TRUE(obs.route_points.isApprox(points));
  }
  // A real displacement normal to a flat surface is still detectable.
  tracker.reset();
  Mat2X translating(2,8);
  for (int i=0;i<6;++i) {
    for (int k=0;k<8;++k) translating.col(k)=Vec2(1.-.05*i,k*.03);
    tracker.update(translating,.1*i);
  }
  EXPECT_EQ(tracker.lastOutput().moving_tracks,1);
  EXPECT_LT(tracker.lastOutput().velocities(0,0),-.3);
}

void expectStaticRim(const std::vector<std::vector<int>>& rim) {
  const auto c=experiment();
  DynamicPrediction tracker(c.dynamic_avoidance);
  for (std::size_t i=0;i<rim.size();++i) {
    Mat2X scan(2,rim[i].size());
    for (std::size_t k=0;k<rim[i].size();++k) {
      const double x=.001*rim[i][k];
      scan.col(k)=Vec2(std::max(x,0.),std::min(x,0.));
    }
    const auto& o=tracker.update(scan,1.+i*.1);
    EXPECT_EQ(o.moving_tracks,0) << i;
    EXPECT_TRUE(o.route_points.isApprox(scan));
    EXPECT_TRUE(o.velocities.isZero());
  }
}

TEST(IndoorEncounter, VisibleRimOfAStaticCornerCanLeaveOldFaceCompletely) {
  // Seven 100 ms scans from a turn at a right angle. Signed millimetres
  // unwrap the two faces. The previous frame supports the last face,
  // but the earliest frames have no overlap with it.
  const std::vector<std::vector<int>> rim={
    {-10,-20,-30,-41,-51,-61,-70,-80,-90,-100,-110,-119,-129,-139,-148,-158,-167,-177,-187,-196,-206,-216,-225,-235,-245,-255,-265,-274},
    {-6,-16,-25,-35,-44,-53,-63,-72,-81,-91,-100,-109,-118,-128,-137,-146,-156,-165,-175,-184,-194,-203,-213},
    {0,-9,-18,-27,-36,-45,-54,-63,-72,-81,-90,-99,-108,-117,-126,-136,-145,-154},
    {135,0,-10,-18,-27,-36,-44,-53,-62,-71,-80,-89,-98},
    {337,234,154,90,38,0,-10,-18,-27,-36,-44},
    {380,309,249,197,152,113,78,47,20},
    {387,334,288,246,209,176,145}};
  expectStaticRim(rim);
}

TEST(IndoorEncounter, OccludedCornerMayRetainTwoReturnsOnShortFace) {
  expectStaticRim({
    {294,144,17,-23,-51,-79,-107,-136,-165,-194,-224,-254,-285,-316,-347,-379,-412,-445},
    {363,223,102,0,-28,-56,-84,-113,-142,-171,-201,-231,-261,-292,-324,-356,-388},
    {309,193,90,0,-28,-56,-84,-113,-142,-172,-202,-232,-263,-295,-327},
    {402,289,188,97,15,-22,-50,-79,-108,-137,-167,-197,-228,-260},
    {386,286,196,114,40,-12,-40,-69,-98,-128,-158,-189},
    {387,297,215,139,70,6,-25,-55,-84,-114},
    {398,316,240,169,104,44,-6,-36},
    {416,339,268,201,139,82}});
}

TEST(IndoorEncounter, AccelerationEvidenceStaysWithObservedArc) {
  const auto c=experiment();
  DynamicPrediction tracker(c.dynamic_avoidance);
  std::size_t id=0;
  for (int i=0;i<=10;++i) {
    const double advance=i<=8 ? 0. : (i==9 ? .004 : .016);
    const auto& result=tracker.update(arc(1.,-.6+advance),.1*i);
    ASSERT_EQ(result.surfaces.size(),1u);
    const auto& s=result.surfaces[0];
    if (!i) id=s.track_id;
    EXPECT_NE(id,0u);
    EXPECT_EQ(s.track_id,id);
    if (i<10) EXPECT_TRUE(s.growth.isZero());
    else {
      EXPECT_GT(s.growth.y(),c.dynamic_avoidance.moving_speed);
      EXPECT_GT(s.observed_velocity.y(),0.);
      EXPECT_TRUE(s.velocity.isZero());
      EXPECT_TRUE(result.velocities.isZero());
      EXPECT_LE((s.growth+s.observed_velocity).norm(),c.dynamic_avoidance.max_speed+1.e-6);
    }
  }
  const auto& jumped=tracker.update(arc(1.2,-.584),1.1);
  ASSERT_EQ(jumped.surfaces.size(),1u);
  const auto next=jumped.surfaces[0].track_id;
  EXPECT_NE(next,id);
  EXPECT_TRUE(jumped.surfaces[0].growth.isZero());
  tracker.reset();
  const auto& fresh=tracker.update(arc(1.2,-.584),1.2);
  ASSERT_EQ(fresh.surfaces.size(),1u);
  EXPECT_NE(fresh.surfaces[0].track_id,next);
  EXPECT_FALSE(fresh.surfaces[0].moved);
}

TEST(IndoorEncounter, SparseHitsRemainInMeasuredCloud) {
  const auto c=experiment();
  DynamicPrediction tracker(c.dynamic_avoidance);
  for (int i=0;i<12;++i) {
    const Mat2X small=arc(1.,.04*i).leftCols(5);
    const auto& o=tracker.update(small,.1*i);
    EXPECT_EQ(o.moving_tracks,0);
    EXPECT_EQ(o.velocities.cols(),5);
    EXPECT_TRUE(o.route_points.isApprox(small));
    EXPECT_TRUE(o.surfaces.empty());
    EXPECT_TRUE(o.occluded.empty());
  }
}

TEST(IndoorEncounter, ObservedAccelerationAndShortDropout) {
  const auto c=experiment();
  DynamicPrediction tracker(c.dynamic_avoidance);
  for (int i=0;i<6;++i) tracker.update(arc(1.,-.5+.015*i+.003*i*i),.1*i);
  const auto& moving=tracker.lastOutput();
  ASSERT_EQ(moving.moving_tracks,1);
  ASSERT_EQ(moving.surfaces.size(),1u);
  EXPECT_NEAR(moving.surfaces.front().radius,.18,1.e-6);
  EXPECT_NEAR(moving.surfaces.front().center.x(),1.,1.e-6);
  ASSERT_EQ(moving.speed_growth.cols(),24);
  EXPECT_GT(moving.speed_growth(1,0),.01);
  EXPECT_LE((moving.speed_growth.col(0)+moving.velocities.col(0)).norm(),
            c.dynamic_avoidance.max_speed+1.e-6);
  const Mat2X visible=arc(3.,-1.);
  const auto& hidden=tracker.update(visible,.6);
  ASSERT_EQ(hidden.occluded.size(),1u);
  EXPECT_TRUE(hidden.route_points.isApprox(visible));
  EXPECT_TRUE(hidden.velocities.isZero());
  EXPECT_NEAR(hidden.occluded[0].center.x(),1.,1.e-6);
  for (int i=7;i<=11;++i) tracker.update(visible,.1*i);
  EXPECT_TRUE(tracker.lastOutput().occluded.empty());
  const auto& duplicate=tracker.update(visible.leftCols(8),1.1);
  EXPECT_EQ(duplicate.speed_growth.cols(),8);
  EXPECT_TRUE(duplicate.speed_growth.isZero());
  EXPECT_TRUE(duplicate.occluded.empty());
  tracker.reset();
  EXPECT_TRUE(tracker.lastOutput().surfaces.empty());
}

Robot vehicle(const NeuPANPlanner::Config& c) {
  auto r=Robot::rectangle(c.kinematics,c.receding,c.step_time,c.max_speed,c.max_acce,c.length,c.width);
  r.dual=c.dual;
  return r;
}

TEST(IndoorEncounter, OncomingPedestrianGetsARollingReferenceWithVisibleShoulders) {
  const auto c=experiment();
  NeuPANPlanner planner(c);
  planner.updateInitialPathFromGoal(Vec3::Zero(),Vec3(9.,0.,0.));
  planner.setCommandInterval(.1);
  planner.setScanAge(.2);
  NeuPANPlanner::Info info;
  Vec3 pose=Vec3::Zero();
  Vec2 motion=Vec2::Zero();
  bool observed=false;
  for (int j=0;j<32;++j) {
    // The lidar sees the same disc approach along a clear aisle, with
    // both walls measured. It has no future information about the disc.
    const double x=5.9-.07*j;
    Mat2X cloud(2,24+2*81);
    cloud.leftCols(24)=arc(x,0.);
    for (int i=0;i<81;++i) {
      cloud.col(24+i)=Vec2(.08*i,2.3);
      cloud.col(105+i)=Vec2(.08*i,-2.3);
    }
    planner.setObstacleTimestamp(.1*j);
    planner.setMeasuredMotion(motion);
    motion=planner.forward(pose,cloud,info);
    ASSERT_TRUE(info.solved) << j;
    ASSERT_FALSE(info.stop);
    const double distance=x-pose.x();
    if (distance>2.9 && distance<3.3) {
      EXPECT_TRUE(info.crossing_conflict) << j;
      const double free=distance-.18-c.length*.5-c.dynamic_avoidance.encounter_margin;
      const double allowance=free-.7*(.2+c.receding*c.step_time);
      const double reference=info.ref_s(0,c.receding)-pose.x();
      EXPECT_GT(reference,.05);
      EXPECT_LE(reference,allowance+.03) << j;
      EXPECT_GT(motion.x(),.05);
      observed=true;
    }
    pose.head<2>()+=.1*motion.x()*Vec2(std::cos(pose.z()),std::sin(pose.z()));
    pose.z()+=.1*motion.y();
  }
  EXPECT_TRUE(observed);
}

TEST(IndoorEncounter, EmptyScanRetainsFutureArcButNoMeasuredObstacle) {
  const auto c=experiment();
  auto robot=vehicle(c);
  PAN pan(robot,c.dune_checkpoint,c.adjust,c.pan);
  const int T=c.receding;
  Mat3X s=Mat3X::Zero(3,T+1);
  Mat2X u=Mat2X::Zero(2,T);
  u.row(0).setConstant(c.ref_speed);
  for (int i=0;i<T;++i) s.col(i+1)=robot.predict(s.col(i),u.col(i));
  const Vec desired=Vec::Constant(T,c.ref_speed);
  const Vec2 v(.35,0.),a=Vec2::Zero();
  std::vector<DynamicPrediction::OccludedArc> arcs;
  auto solve=[&]() {
    return pan.forward(s,u,s,desired,Mat2X(2,0),&v,.1,&a,nullptr,.2,nullptr,&arcs);
  };
  const auto empty=solve();
  ASSERT_TRUE(empty.solved);
  arcs.push_back({Vec2(.86,-.24),Vec2(0.,.22),.18});
  for (int frame=0;frame<2;++frame) {
    const auto crossing=solve();
    ASSERT_TRUE(crossing.solved);
    EXPECT_EQ(crossing.dune_points.cols(),0);
    EXPECT_EQ(crossing.nrmp_points.cols(),0);
    EXPECT_TRUE(std::isinf(crossing.min_distance));
    // PAN alone can steer around or advance before an arc. Check the
    // complete solution against the same forecast with an irrelevant
    // distant return, and verify that it differs from the empty aisle.
    Mat2X far(2,1);
    far.col(0)=Vec2(7.,0.);
    PAN comparison(robot,c.dune_checkpoint,c.adjust,c.pan);
    const auto visible=comparison.forward(s,u,s,desired,far,&v,.1,&a,nullptr,.2,nullptr,&arcs);
    ASSERT_TRUE(visible.solved);
    EXPECT_GT((crossing.opt_s-empty.opt_s).norm(),.1);
    EXPECT_LT((crossing.opt_s-visible.opt_s).norm(),.025);
  }
  arcs.clear();
  const auto cleared=solve();
  ASSERT_TRUE(cleared.solved);
  EXPECT_NEAR(cleared.opt_s(0,10),empty.opt_s(0,10),1.e-3);
  arcs.push_back({Vec2::Zero(),Vec2::Zero(),-.1});
  EXPECT_THROW(solve(),std::invalid_argument);
}

TEST(IndoorEncounter, KeepYieldForHiddenTrackOnlyWhileCoasting) {
  const auto c=experiment();
  NeuPANPlanner planner(c);
  planner.updateInitialPathFromGoal(Vec3::Zero(),Vec3(5.,0.,0.));
  planner.setCommandInterval(.1);
  NeuPANPlanner::Info info;
  Vec3 pose=Vec3::Zero();
  Vec2 motion=Vec2::Zero();
  for (int j=0;j<15;++j) {
    planner.setObstacleTimestamp(.1*j);
    planner.setMeasuredMotion(motion);
    const Mat2X cloud=j<8 ? arc(1.,-.82+.06*j) : Mat2X(2,0);
    motion=planner.forward(pose,cloud,info);
    ASSERT_TRUE(info.solved) << j;
    ASSERT_FALSE(info.stop);
    if (j>=7 && j<13) {
      EXPECT_TRUE(info.crossing_conflict) << j;
      EXPECT_LT(info.opt_s(0,7),.57) << j;
    }
    if (j>=8) {
      EXPECT_TRUE(std::isinf(info.min_distance));
      EXPECT_EQ(info.dune_points.cols(),0);
      EXPECT_EQ(info.nrmp_points.cols(),0);
    }
    if (j>=13) EXPECT_FALSE(info.crossing_conflict);
    pose.head<2>()+=.1*motion.x()*Vec2(std::cos(pose.z()),std::sin(pose.z()));
    pose.z()+=.1*motion.y();
  }
}

TEST(IndoorEncounter, SoftPlaneClearsWithoutStaleBound) {
  const auto c=experiment();
  const auto robot=vehicle(c);
  NRMP qp(robot,c.adjust);
  const int T=c.receding;
  Mat3X s=Mat3X::Zero(3,T+1);
  Mat2X u=Mat2X::Zero(2,T);
  u.row(0).setConstant(c.ref_speed);
  for (int i=0;i<T;++i) s.col(i+1)=robot.predict(s.col(i),u.col(i));
  const Vec desired=Vec::Constant(T,c.ref_speed);
  const Vec2 zero=Vec2::Zero();
  auto solve=[&](){return qp.solve(s,u,s,desired,{},{},&zero,.10,&zero);};
  std::vector<double> cap(T,0.);
  EXPECT_THROW(qp.setEncounter(zero,cap),std::invalid_argument);
  cap[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(qp.setEncounter(Vec2::UnitX(),cap),std::invalid_argument);
  cap[0]=0.;
  qp.setEncounter(Vec2::UnitX(),cap);
  const auto wait=solve();
  ASSERT_TRUE(wait.success);
  EXPECT_LT(wait.u(0,0),.01);
  qp.clearEncounter();
  const auto go=solve();
  ASSERT_TRUE(go.success);
  EXPECT_GT(go.u(0,0),.02);
  EXPECT_GT(go.s(0,T),1.);
  EXPECT_LE(go.u(0,0),robot.dual.command_linear_jerk*.01+.001);
  auto changed=c.adjust;
  changed.check_jerk_horizon=false;changed.encounter_weight=0.;
  qp.updateParams(changed);
  EXPECT_FALSE(qp.hasEncounter());
  EXPECT_TRUE(solve().success);
}

TEST(IndoorEncounter, WaitingForMeasuredRollDoesNotWindUpReference) {
  NeuPANPlanner p(experiment());
  p.updateInitialPathFromGoal(Vec3::Zero(),Vec3(4.,0.,0.));
  p.setCommandInterval(.1);
  NeuPANPlanner::Info info;
  Vec2 action=Vec2::Zero();
  for (int k=0;k<10;++k) {
    p.setMeasuredMotion(Vec2::Zero());
    action=p.forward(Vec3::Zero(),Mat2X(2,0),info);
    ASSERT_TRUE(info.solved) << k;
    ASSERT_FALSE(info.stop);
    // The drive setpoint must survive steering alignment, but should
    // not accumulate a full-speed horizon while the wheels stand still.
    if (k>0) EXPECT_LT(info.ref_s.row(0).maxCoeff(),.25);
    EXPECT_GT(action.x(),.002);
    EXPECT_LT(action.x(),.12);
  }
  Vec3 pose=Vec3::Zero();
  for (int k=0;k<20;++k) {
    p.setMeasuredMotion(action);
    pose.x()+=.1*action.x();
    action=p.forward(pose,Mat2X(2,0),info);
    ASSERT_TRUE(info.solved);
    ASSERT_FALSE(info.stop);
  }
  EXPECT_GT(action.x(),.5);
}

TEST(IndoorEncounter, ForwardArcCannotEscapeByTurningAcrossOccupiedRoute) {
  const auto c=experiment();
  const auto robot=vehicle(c);
  const int n=robot.T;
  NRMP qp(robot,c.adjust);
  Mat3X s=Mat3X::Zero(3,n+1);
  Mat2X u=Mat2X::Zero(2,n);
  u.row(0).setConstant(.4);
  // A vehicle perpendicular to the route makes no projected progress.
  // Its arc distance still consumes the remaining free space.
  const Vec2 axis=Vec2::UnitY();
  s.col(0)=Vec3(-2.,3.,0.);
  for (int i=0;i<n;++i) s.col(i+1)=robot.predict(s.col(i),u.col(i));
  const Vec desired=u.row(0).transpose(),d=Vec::Constant(n,c.adjust.d_min);
  const auto cost=[&](){return qp.objective(s,u,d,s,s,desired,{},{});};
  const double initial=cost();
  const double free_distance=.15;
  std::vector<double> limits(n,std::numeric_limits<double>::infinity());
  double squared=0.;
  for (int t=0;t<n;t+=2) {
    limits[t]=s(1,0)+free_distance;
    squared+=std::pow(std::max(0.,(t+1)*robot.dt*.4-free_distance),2);
  }
  qp.setEncounter(axis,limits);
  EXPECT_NEAR(cost()-initial,.5*c.adjust.encounter_weight*squared,1.e-8);
  const Vec2 rest=Vec2::Zero();
  const auto waiting=qp.solve(s,u,s,desired,{},{},&rest,.1,&rest);
  ASSERT_TRUE(waiting.success);
  qp.clearEncounter();
  const auto clear=qp.solve(s,u,s,desired,{},{},&rest,.1,&rest);
  ASSERT_TRUE(clear.success);
  EXPECT_LT(waiting.u.row(0).sum()*robot.dt,free_distance+.05);
  EXPECT_GT(clear.u.row(0).sum()*robot.dt,free_distance+.4);
  EXPECT_NEAR(cost(),initial,1.e-9);
}

TEST(IndoorEncounter, JerkReserveRemainsFeasibleOnSuccessiveControlTicks) {
  const auto c=experiment();
  const auto robot=vehicle(c);
  const int T=c.receding;
  const Mat3X s=Mat3X::Zero(3,T+1);
  const Mat2X u=Mat2X::Zero(2,T);
  const Vec target=Vec::Zero(T);
  for (int sign:{-1,1}) {
    NRMP qp(robot,c.adjust);
    // Measured deceleration as the rolling cone contracts. The old
    // one-tick test allowed an unrecoverable change of yaw-rate sign.
    Vec2 prior(.199083,sign*.312709),accel(-1.3,sign*-.52882);
    for (int i=0;i<6;++i) {
      const auto r=qp.solve(s,u,s,target,{},{},&prior,.1,&accel);
      ASSERT_TRUE(r.success) << i;
      const Vec2 command=r.u.col(0);
      EXPECT_LE(std::abs(command.y()),robot.dual.rollingCurvature()*command.x()+.001);
      const Vec2 a=(command-prior)/.1;
      EXPECT_LE(std::abs(a.x()),c.max_acce.x()+.005);
      EXPECT_LE(std::abs(a.y()),c.max_acce.y()+.005);
      if (!qp.jerkBoundaryRecovery()) {
        EXPECT_LE(std::abs(a.x()-accel.x()),.1*robot.dual.command_linear_jerk+.005);
        EXPECT_LE(std::abs(a.y()-accel.y()),.1*robot.dual.command_angular_jerk+.005);
      }
      accel=a;prior=command;
    }
  }
}

TEST(IndoorEncounter, VariableTickUpdatesAccelerationConstraints) {
  const auto c=experiment();
  auto p=c.adjust;
  p.solver_eps=1.e-6;
  const auto robot=vehicle(c);
  NRMP warm(robot,p);
  const int T=c.receding;
  const Mat3X s=Mat3X::Zero(3,T+1);
  const Mat2X u=Mat2X::Zero(2,T);
  const Vec target=Vec::Constant(T,.4);
  const Vec2 prev(.4,.005),accel(-.12,.02);
  for (double h:{.10,.075,.12,.10}) {
    NRMP fresh(robot,p);
    const auto a=warm.solve(s,u,s,target,{},{},&prev,h,&accel);
    const auto b=fresh.solve(s,u,s,target,{},{},&prev,h,&accel);
    ASSERT_TRUE(a.success && b.success);
    EXPECT_LT((a.u-b.u).cwiseAbs().maxCoeff(),2.e-4);
    EXPECT_NEAR(a.objective,b.objective,2.e-4);
  }
}

TEST(IndoorEncounter, AccelerationVariablesMatchDirectDifferenceCost) {
  const auto c=experiment();
  const auto robot=vehicle(c);
  const int n=c.receding;
  auto p=c.adjust;
  p.solver_eps=1.e-7;
  p.q_s.setZero();
  p.bk=0.;
  p.p_u=1.;
  p.control_change_weight.setZero();
  p.acceleration_change_weight.setZero();
  const Mat3X s=Mat3X::Zero(3,n+1);
  const Mat2X u=Mat2X::Zero(2,n);
  const Vec ref=Vec::LinSpaced(n,.345,.4);
  const Vec2 prev(.35,0.),accel(.02,0.);
  NRMP qp(robot,p);
  // Compare to a dense, unconstrained direct solution for small steps well
  // inside the kinematic limits. Exercise both changes of axis count.
  for (const auto& weights:{Vec2(4.,0.),Vec2(2.,.8),Vec2(.8,.2),Vec2(0.,0.)}) {
    p.acceleration_change_weight=weights;
    qp.updateParams(p);
    for (double h:{.10,.08,.12}) {
      Mat delta=Mat::Identity(n,n);
      delta.diagonal(-1).setConstant(-1.);
      Mat rate=delta/robot.dt;
      rate(0,0)=1./h;
      const Mat change=delta*rate;
      Vec bias=Vec::Zero(n);
      bias(0)=-prev.x()/h-accel.x();
      bias(1)=prev.x()/h;
      const Mat hessian=2.*Mat::Identity(n,n)+weights.x()*change.transpose()*change;
      const Vec command=hessian.ldlt().solve(2.*ref-weights.x()*change.transpose()*bias);
      const auto r=qp.solve(s,u,s,ref,{},{},&prev,h,&accel);
      ASSERT_TRUE(r.success);
      EXPECT_LT((command-r.u.row(0).transpose()).cwiseAbs().maxCoeff(),1.e-5);
      EXPECT_LT(r.u.row(1).cwiseAbs().maxCoeff(),1.e-6);
    }
  }
}
}  // namespace

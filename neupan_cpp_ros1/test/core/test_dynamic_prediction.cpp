// SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "neupan/dynamic_prediction.hpp"
#include "neupan/pan.hpp"
#include "../../src/dynamic_approach.hpp"
#include <cmath>

namespace {
neupan::Mat2X disc(double x,double y) {
  neupan::Mat2X p(2,24);
  for (int i=0;i<24;++i) {
    const double a=2.*std::acos(-1.)*i/24.;
    p.col(i)=neupan::Vec2(x+.18*std::cos(a),y+.18*std::sin(a));
  }
  return p;
}
}
TEST(DynamicPrediction, EstimatesWorldMotionWithoutGroundTruthVelocity) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  for (int k=0;k<8;++k) p.update(disc(2.,.04*k),.1*k);
  const auto& r=p.update(disc(2.,.32),.8);
  ASSERT_EQ(r.moving_tracks,1);EXPECT_NEAR(r.velocities.row(1).mean(),.4,.02);
  EXPECT_GT(r.route_points.cols(),24);
  EXPECT_LT(r.route_points.row(1).minCoeff(),.32-.18);
}
TEST(ApproachSpeed, SlowsOnlyForClosingReturnsAndRampsBackToNominal) {
  neupan::NeuPANPlanner::Config cfg;
  cfg.ref_speed=.12; cfg.length=.495; cfg.width=.36;
  cfg.dual.braking_acceleration=.1; cfg.dual.reaction_time=.3;
  cfg.local_avoidance.clearance_margin=.1;
  cfg.dynamic_avoidance.moving_speed=.12;
  // Robot points along world +y. An object crosses the front from its left.
  const neupan::Vec3 pose(2.,1.,std::acos(-1.)/2);
  neupan::Mat2X p(2,1),v(2,1);
  p.col(0)=neupan::Vec2(1.4,1.45);
  fw_mini::ApproachSpeed cap;
  auto update=[&](double vx) {
    v.col(0)=neupan::Vec2(vx,0.);
    cap.update(cfg,pose,p,v,.12,.1);
    return cap.reference;
  };
  EXPECT_DOUBLE_EQ(update(0.),cfg.ref_speed);
  EXPECT_DOUBLE_EQ(update(-.6),cfg.ref_speed);
  EXPECT_NEAR(update(.6),.048,1e-8);
  EXPECT_NEAR(update(0.),.058,1e-8);
  for (int i=0;i<10;++i) update(0.);
  EXPECT_DOUBLE_EQ(cap.reference,cfg.ref_speed);
  p(1,0)=.9;
  EXPECT_DOUBLE_EQ(update(.6),cfg.ref_speed);
  p(1,0)=2.5;
  EXPECT_DOUBLE_EQ(update(.6),cfg.ref_speed);
}
TEST(ApproachSpeed, CruiseReserveIsOptInAndDoesNotExceedNominal) {
  neupan::NeuPANPlanner::Config cfg;
  cfg.ref_speed=.15;cfg.width=.36;cfg.length=.495;
  cfg.local_avoidance.enabled=true;
  cfg.local_avoidance.min_cruise_speed=.10;
  cfg.dual.braking_acceleration=.10;cfg.step_time=.1;
  cfg.dynamic_avoidance.moving_speed=.12;
  neupan::Mat2X p(2,1),v(2,1);
  p.col(0)=neupan::Vec2(.6,0.);v.col(0)=neupan::Vec2(-.4,0.);
  fw_mini::ApproachSpeed cap;
  cap.update(cfg,neupan::Vec3::Zero(),p,v,.15,.1);
  EXPECT_NEAR(cap.reference,.12,1e-8);
  cfg.ref_speed=.11;
  cap.update(cfg,neupan::Vec3::Zero(),p,v,.11,.1);
  EXPECT_NEAR(cap.reference,.11,1e-8);
}
TEST(DynamicPrediction, StaticPointsHaveZeroVelocityAndNoInflation) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  for (int k=0;k<20;++k) {
    const auto& r=p.update(disc(2.,.2),.1*k);
    EXPECT_EQ(r.moving_tracks,0);EXPECT_EQ(r.route_points.cols(),24);
    EXPECT_EQ(r.velocities.squaredNorm(),0.);
  }
}
TEST(DynamicPrediction, ChangingViewOfStaticSurfaceIsNotObstacleMotion) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  const auto full=disc(2.,.2);
  for (int k=0;k<30;++k) {
    neupan::Mat2X partial(2,18);
    for (int j=0;j<18;++j) partial.col(j)=full.col((j+3*(k%4))%24);
    const auto& r=p.update(partial,.1*k);
    EXPECT_EQ(r.moving_tracks,0);EXPECT_EQ(r.route_points.cols(),18);
    EXPECT_EQ(r.velocities.squaredNorm(),0.);
  }
}
TEST(DynamicPrediction, SingleCentroidJumpDoesNotLatchDynamicMode) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  for (int k=0;k<20;++k) p.update(disc(2.,0.),.1*k);
  for (int k=20;k<30;++k) {
    const auto& r=p.update(disc(2.,.16),.1*k);
    EXPECT_EQ(r.moving_tracks,0);
  }
}
TEST(DynamicPrediction, DuplicateFramesAreNotMotionEvidenceAndGapsReset) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  p.update(disc(2.,0.),1.);
  for (int k=0;k<5;++k) EXPECT_EQ(p.update(disc(2.,.3),1.).moving_tracks,0);
  p.update(disc(2.,.1),1.1);p.update(disc(2.,.2),1.2);
  EXPECT_GT(p.update(disc(2.,.3),1.3).moving_tracks,0);
  EXPECT_EQ(p.update(disc(2.,.3),2.).moving_tracks,0);
}
TEST(DynamicPrediction, ChangedDuplicateFrameDoesNotReuseMismatchedVelocities) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  for (int k=0;k<8;++k) p.update(disc(2.,.04*k),.1*k);
  neupan::Mat2X changed=disc(2.,.28).leftCols(17);
  const auto& duplicate=p.update(changed,.7);
  EXPECT_EQ(duplicate.velocities.cols(),17);EXPECT_EQ(duplicate.route_points.cols(),17);
  EXPECT_EQ(duplicate.velocities.norm(),0.);EXPECT_EQ(duplicate.moving_tracks,0);
}
TEST(DynamicPrediction, MissingReturnsAreNotReplacedByGhostObstacles) {
  neupan::DynamicPredictionOptions o;o.enabled=true;neupan::DynamicPrediction p(o);
  for (int k=0;k<8;++k) p.update(disc(2.,.04*k),.1*k);
  const auto& r=p.update(neupan::Mat2X(2,0),.8);
  EXPECT_EQ(r.route_points.cols(),0);EXPECT_EQ(r.velocities.cols(),0);
  EXPECT_TRUE(r.moving_centers.empty());
}
TEST(DynamicPrediction, BriefPauseRetainsObservedSweepThenReturnsToStatic) {
  neupan::DynamicPredictionOptions o;o.enabled=true;o.uncertainty=.08;
  neupan::DynamicPrediction p(o);
  for (int k=0;k<=8;++k) p.update(disc(2.,.04*k),.1*k);
  for (int k=9;k<=13;++k) p.update(disc(2.,.32),.1*k);
  const auto& paused=p.update(disc(2.,.32),1.4);
  ASSERT_EQ(paused.moving_centers.size(),1u);
  EXPECT_NEAR(paused.moving_centers[0].y(),.32,1e-8);
  EXPECT_LT(paused.route_points.row(1).minCoeff(),0.);
  // The observation history is only a route buffer; PAN still sees the
  // current points' velocities, and a genuinely stationary object settles.
  EXPECT_LT(paused.velocities.norm(),.05);
  for (int k=15;k<=40;++k) p.update(disc(2.,.32),.1*k);
  const auto& settled=p.update(disc(2.,.32),4.1);
  EXPECT_EQ(settled.moving_tracks,0);EXPECT_EQ(settled.route_points.cols(),24);
}
TEST(DynamicPointFlow, ZeroVelocityMatchesLegacyAndStageZeroRemainsMeasured) {
  using namespace neupan;
  const auto robot=Robot::diffRectangle(10,.1,Vec2(8.,1.),Vec2(8.,3.),1.6,2.);
  const std::string model=std::string(NEUPAN_MODEL_DIR)+"/diff_default.bin";
  PAN a(robot,model,NRMPParams{},PAN::Options{}),b(robot,model,NRMPParams{},PAN::Options{});
  Mat3X s=Mat3X::Zero(3,11);Mat2X u=Mat2X::Zero(2,10);u.row(0).setConstant(.15);
  for (int i=0;i<11;++i) s(0,i)=.015*i;
  const Vec speed=Vec::Constant(10,.15);const Mat2X p=disc(3.,0.);
  Mat2X velocity=Mat2X::Zero(2,p.cols());
  const auto legacy=a.forward(s,u,s,speed,p);
  const auto stationary=b.forward(s,u,s,speed,p,nullptr,0.,nullptr,&velocity);
  EXPECT_TRUE(legacy.opt_u.isApprox(stationary.opt_u,1e-8));
  EXPECT_NEAR(legacy.min_distance,stationary.min_distance,1e-8);
  b.reset();velocity.row(0).setConstant(-.8);
  const auto moving=b.forward(s,u,s,speed,p,nullptr,0.,nullptr,&velocity);
  EXPECT_NEAR(legacy.min_distance,moving.min_distance,1e-6);
  velocity.conservativeResize(2,p.cols()-1);
  EXPECT_THROW(b.forward(s,u,s,speed,p,nullptr,0.,nullptr,&velocity),std::invalid_argument);
}

TEST(CrossingGuard, HoldsPausedCrossingAndNeedsDistinctClearScans) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.crossing_horizon=1.5;o.moving_hold=8.;
  DynamicPrediction tracker(o);
  CrossingGuard guard;
  auto sample=[&](double t,double y) {
    Mat2X scan(2,48);
    scan.leftCols(24)=disc(.75,y);scan.rightCols(24)=disc(2.,-.8);
    const auto& p=tracker.update(scan,t);
    guard.update(p,t,Vec3::Zero(),.495,.36,.14,.15,.20,o);
    EXPECT_EQ(p.velocities.cols(),48);
    return guard.waiting();
  };
  for (int i=0;i<12;++i) sample(.1*i,-.48+.04*i);
  ASSERT_TRUE(sample(1.2,0.));
  for (int i=13;i<=52;++i) EXPECT_TRUE(sample(.1*i,0.));
  ASSERT_EQ(guard.routePoints().cols(),24);
  EXPECT_TRUE(guard.routePoints().isApprox(disc(2.,-.8)));
  for (int i=1;i<=12;++i) EXPECT_TRUE(sample(5.2+.1*i,.04*i));
  EXPECT_TRUE(sample(6.5,.52));EXPECT_FALSE(guard.conflict());
  EXPECT_TRUE(sample(6.5,.52));EXPECT_EQ(guard.clearFrames(),1);
  EXPECT_FALSE(sample(6.6,.56));
}

TEST(CrossingGuard, LongitudinalMotionStaysInDetourSearch) {
  using namespace neupan;
  DynamicPredictionOptions o;o.enabled=true;o.crossing_horizon=1.5;
  DynamicPrediction tracker(o);
  CrossingGuard guard;
  for (int i=0;i<=12;++i) {
    const auto& p=tracker.update(disc(1.2-.04*i,0.),.1*i);
    guard.update(p,.1*i,Vec3::Zero(),.495,.36,.14,.15,.20,o);
    EXPECT_FALSE(guard.waiting());
    EXPECT_TRUE(guard.routePoints().isApprox(p.route_points));
  }
  EXPECT_GT(guard.routePoints().cols(),24);
}

TEST(CrossingGuard, DistantCrossingDoesNotCauseImmediateStop) {
  using namespace neupan;
  DynamicPredictionOptions o;o.enabled=true;o.crossing_horizon=1.5;
  DynamicPrediction tracker(o);
  CrossingGuard guard;
  for (int i=0;i<=12;++i) {
    const auto& p=tracker.update(disc(-.48+.04*i,2.),.1*i);
    guard.update(p,.1*i,Vec3(0.,0.,std::acos(-1.)/2),.495,.36,.14,.15,.20,o);
    EXPECT_FALSE(guard.waiting());
  }
}

TEST(CrossingGuard, UsesFreshClearFramesAndPreservesIndependentProximityCheck) {
  using namespace neupan;
  auto planner=NeuPANPlanner::fromYaml(std::string(NEUPAN_CONFIG_DIR)+
      "/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v4.yaml",
      std::string(NEUPAN_MODEL_DIR)+"/fw_mini.bin");
  planner.setInitialPath({{0.,0.,0.,1.},{4.,0.,0.,1.}});
  NeuPANPlanner::Info info;
  planner.setMeasuredMotion(Vec2::Zero());
  auto update=[&](int k,const Mat2X& points) {
    planner.setObstacleTimestamp(k*.1);
    return planner.forward(Vec3::Zero(),points,info);
  };
  for (int i=0;i<=12;++i) update(i,disc(.75,-.48+.04*i));
  EXPECT_TRUE(info.crossing_conflict);
  EXPECT_EQ(info.motion_phase,"local_avoidance_waiting");
  EXPECT_EQ(info.local_avoidance_reason,"crossing_occupied");
  update(13,Mat2X(2,0));
  EXPECT_EQ(info.motion_phase,"local_avoidance_waiting");
  update(14,disc(2.,1.));
  EXPECT_TRUE(info.local_avoidance_blocked);
  update(15,disc(2.,1.));
  EXPECT_EQ(info.motion_phase,"local_avoidance_recovering");
  EXPECT_FALSE(info.local_avoidance_blocked);
  EXPECT_FALSE(info.stop);
  const auto stop=update(16,disc(.4,0.));
  EXPECT_TRUE(info.stop);EXPECT_DOUBLE_EQ(stop.norm(),0.);
}

TEST(DynamicPrediction, OncomingSideSweepRetainsReturnsAndRejectsMergingTracks) {
  using namespace neupan;
  DynamicPredictionOptions opt;
  opt.enabled=true;opt.crossing_horizon=1.5;opt.horizon=.35;opt.oncoming_side_buffer=.04;
  for (double side:{-.5,.5,0.}) {
    DynamicPrediction tracker(opt);
    for (int k=0;k<8;++k) tracker.update(disc(2.-.04*k,side),k*.1);
    const Mat2X pts=disc(1.68,side);
    const auto& pred=tracker.update(pts,.8);
    ASSERT_EQ(pred.flows.size(),1u);
    CrossingGuard guard;
    guard.update(pred,.8,Vec3::Zero(),.495,.36,.14,.15,.2,opt);
    const auto& route=guard.routePoints();
    ASSERT_GE(route.cols(),pts.cols());
    EXPECT_TRUE(route.leftCols(pts.cols()).isApprox(pts));
    EXPECT_NEAR(pred.velocities.row(0).mean(),-.4,.01);
    if (side==0.) {
      EXPECT_TRUE(route.isApprox(pred.route_points));
    } else {
      EXPECT_NEAR((route.row(1)*std::copysign(1.,side)).minCoeff(),.28,1e-6);
      EXPECT_LT(route.row(0).minCoeff(),pts.row(0).minCoeff()-.13);
    }
    auto cut=pred;
    cut.flows[0].direction=Vec2(-1.,side>0.?-.35:.35).normalized();
    guard.update(cut,.9,Vec3::Zero(),.495,.36,.14,.15,.2,opt);
    EXPECT_TRUE(guard.routePoints().isApprox(pred.route_points));
  }
}

TEST(CrossingGuard, ObservesThenRoutesAroundAnObservedStop) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  o.oncoming_side_buffer=.04;
  DynamicPrediction tracker(o);
  CrossingGuard g;
  auto step=[&](double stamp,double y,Vec3 pose=Vec3::Zero()) {
    const auto& p=tracker.update(disc(1.9,y),stamp);
    g.update(p,stamp,pose,.495,.36,.14,.15,.20,o);
    EXPECT_FALSE(g.waiting());
  };
  for (int i=0;i<=16;++i) step(.1*i,.64-.04*i);
  EXPECT_TRUE(g.observing());
  EXPECT_NEAR(g.forwardGap(),1.9-.18-.495/2.,1e-6);
  EXPECT_EQ(g.routePoints().cols(),0);
  for (int i=17;i<=25;++i) step(.1*i,0.);
  for (int i=0;i<25;++i) step(2.5,0.);
  EXPECT_TRUE(g.observing());EXPECT_FALSE(g.bypassing());
  for (int i=26;i<=34;++i) step(.1*i,0.);
  EXPECT_FALSE(g.observing());EXPECT_TRUE(g.bypassing());
  EXPECT_TRUE(g.routePoints().isApprox(disc(1.9,0.)));
  step(3.5,0.,Vec3(1.9,.65,0.));EXPECT_TRUE(g.bypassing());
  step(3.6,0.,Vec3(2.6,.65,0.));EXPECT_FALSE(g.bypassing());
}

TEST(CrossingGuard, LeavingOrReversingDoesNotCountAsPermanentBlockage) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  for (double dir:{-1.,1.}) {
    DynamicPrediction tracker(o);CrossingGuard g;
    for (int i=0;i<=40;++i) {
      const double y=i<16 ? .64-.04*i : dir*.04*std::max(0,i-19);
      const auto& p=tracker.update(disc(1.6,y),i*.1);
      g.update(p,.1*i,Vec3::Zero(),.495,.36,.14,.15,.20,o);
      if (i==16) EXPECT_TRUE(g.observing());
      EXPECT_FALSE(g.bypassing());
    }
    EXPECT_FALSE(g.observing());
  }
}

TEST(CrossingGuard, SlowOncomingMotionKeepsItsLaneThroughLowVelocitySamples) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  o.oncoming_side_buffer=.04;
  for (double y:{-.5,.5}) {
    DynamicPrediction tracker(o);CrossingGuard g;
    for (int i=0;i<30;++i) {
      double x=2.-.02*i+(i%2 ? .007 : 0.);
      const auto& p=tracker.update(disc(x,y),i*.1);
      g.update(p,i*.1,Vec3::Zero(),.495,.36,.14,.15,.20,o);
      if (i>=15) {
        EXPECT_TRUE(g.oncoming());EXPECT_FALSE(g.observing());
        EXPECT_FALSE(g.waiting());EXPECT_FALSE(g.bypassing());
      }
    }
  }
}

TEST(CrossingGuard, SlowApproachBelowSingleScanNoiseFloor) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  DynamicPrediction tracker(o);CrossingGuard g;
  for (int i=0;i<=30;++i) {
    // Every displacement is below the 1 cm per-scan static surface gate.
    const auto& p=tracker.update(disc(1.9,-.54+.008*i),i*.1);
    g.update(p,i*.1,Vec3::Zero(),.495,.36,.18,.15,.2,o);
    if (i>=15) {
      EXPECT_TRUE(g.observing());
      EXPECT_FALSE(g.bypassing());EXPECT_FALSE(g.waiting());
      EXPECT_GT(p.velocities.row(1).mean(),.05);
    }
  }
}

TEST(CrossingGuard, OriginalRouteStillOccupiedAfterSmallSteeringAdjustment) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  o.oncoming_side_buffer=.04;
  DynamicPrediction tracker(o);CrossingGuard g;
  const Vec2 origin(-2.,0.),goal(3.,0.);
  for (int i=0;i<=36;++i) {
    const double offset=std::max(0,16-i)*.03;
    const auto& p=tracker.update(disc(1.9+offset,offset),i*.1);
    g.update(p,i*.1,Vec3(0.,-.08,-.37),.495,.36,.18,.15,.2,o,&origin,&goal);
    if (i==16) {
      EXPECT_TRUE(g.observing());EXPECT_FALSE(g.oncoming());
      EXPECT_FALSE(g.waiting());EXPECT_FALSE(g.bypassing());
      EXPECT_NEAR(g.forwardGap(),1.9-.18-.495/2.,1e-6);
    }
  }
  EXPECT_FALSE(g.observing());EXPECT_TRUE(g.bypassing());
}

TEST(CrossingGuard, TurningTowardARoadsideObjectDoesNotRestartBypass) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  DynamicPrediction tracker(o);CrossingGuard g;
  const Vec2 start(-2.,0.),end(3.,0.);
  for (int i=0;i<=40;++i) {
    double y=-.95-.04*std::max(0,16-i);
    const auto& p=tracker.update(disc(1.85,y),i*.1);
    g.update(p,i*.1,Vec3(0.,.4,0.),.495,.36,.18,.15,.2,o,&start,&end);
    EXPECT_FALSE(g.bypassing());
  }
  auto points=disc(1.85,-.95);
  const auto& p=tracker.update(points,4.1);
  ASSERT_EQ(p.flows.size(),1u);
  ASSERT_TRUE(p.flows[0].stationary);
  g.update(p,4.1,Vec3(1.,.4,-.9),.495,.36,.18,.15,.2,o,&start,&end);
  EXPECT_FALSE(g.bypassing());
  EXPECT_TRUE(g.routePoints().isApprox(points));
}

TEST(CrossingGuard, NearbyCrossingPauseEndsOnDepartureOrBoundedStillness) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  o.close_yield_hold=5.;
  for (bool leaves:{false,true}) {
    DynamicPrediction tracker(o);CrossingGuard g;
    for (int i=0;i<=90;++i) {
      const double y=.04*(std::max(0,16-i)+(leaves ? std::max(0,i-46) : 0));
      const auto& p=tracker.update(disc(.94,y),i*.1);
      g.update(p,i*.1,Vec3::Zero(),.495,.36,.18,.15,.20,o);
      if (i>=33 && i<=46) {
        EXPECT_TRUE(g.waiting());EXPECT_TRUE(g.yieldingStopped());
        EXPECT_FALSE(g.bypassing());
        EXPECT_TRUE(g.routePoints().isApprox(disc(.94,y)));
      }
      if (leaves) EXPECT_FALSE(g.bypassing());
      if (!leaves && i>=46 && i<82) EXPECT_TRUE(g.waiting());
      if (i>=85) {
        EXPECT_FALSE(g.waiting());EXPECT_FALSE(g.yieldingStopped());
        EXPECT_EQ(g.bypassing(),!leaves);
      }
    }
  }
}

TEST(DynamicPrediction, SlidingWindowOnFixedWallIsNotAnOncomingObject) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  o.oncoming_side_buffer=.04;
  DynamicPrediction tracker(o);
  // Consecutive beams hit different locations as a doorway reveals a wall.
  // The centroid translates at 0.24 m/s, but all points lie on the same wall.
  for (int k=0;k<32;++k) {
    Mat2X p(2,10);
    for (int j=0;j<p.cols();++j) p.col(j)=Vec2(2.-.024*k+.065*j,1.2);
    const auto& result=tracker.update(p,k*.1);
    EXPECT_TRUE(result.flows.empty());
    EXPECT_EQ(result.moving_tracks,0);
    EXPECT_TRUE(result.route_points.isApprox(p));
    EXPECT_TRUE(result.velocities.isZero());
  }
}

TEST(DynamicPrediction, FlatObstacleMovingAcrossTheRouteRemainsVisible) {
  using namespace neupan;
  DynamicPredictionOptions o;
  o.enabled=true;o.stationary_confirm=1.6;o.history_horizon=1.8;o.crossing_horizon=1.5;
  DynamicPrediction tracker(o);
  for (int k=0;k<20;++k) {
    Mat2X p(2,10);
    for (int j=0;j<p.cols();++j) p.col(j)=Vec2(1.2+.05*j,.6-.03*k);
    const auto& result=tracker.update(p,k*.1);
    if (k>=7) {
      ASSERT_EQ(result.flows.size(),1u);
      EXPECT_LT(result.flows.front().velocity.y(),-.24);
      EXPECT_FALSE(result.flows.front().stationary);
    }
  }
}

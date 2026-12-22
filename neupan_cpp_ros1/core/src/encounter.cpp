// SPDX-License-Identifier: GPL-3.0-or-later
#include "neupan/neupan_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace neupan {

Vec2 NeuPANPlanner::LaneCurve::shift(const Vec2& point) const {
  const double s=(point-origin).dot(forward);
  const auto blend=[](double t) {
    t=std::clamp(t,0.,1.);
    return t*t*(3.-2.*t);
  };
  const double y=s<s1 ? y0+(y1-y0)*blend((s-s0)/(s1-s0))
                      : y1*(1.-blend((s-s1)/(s2-s1)));
  return Vec2(-forward.y(),forward.x())*y;
}

// Use the measured track and path tangent in world coordinates. An approaching
// return can stop or reverse inside the lane. Keep the near side of that
// space-time slice until it clears or an observed stop allows a spatial pass.
// NRMP optimizes all controls. No command or velocity limit is applied here.
void NeuPANPlanner::encounterReference(const Vec3& state, const Mat2X& points,
    const DynamicPrediction::Output& prediction, InitialPath::NomRef& nom, Info& info) {
  auto& qp=pan_.nrmp();
  std::vector<std::size_t> previous_tracks;
  previous_tracks.swap(yielding_tracks_);
  qp.clearEncounter();
  const auto previous=passing_center_;
  passing_center_.reset();
  const auto& options=cfg_.dynamic_avoidance;
  if (stopped_turn_track_ && std::none_of(prediction.surfaces.begin(),prediction.surfaces.end(),
      [&](const auto& s){return s.track_id==stopped_turn_track_ && s.velocity.isZero() &&
                                    s.quiet_time>=options.stationary_confirm;}))
    stopped_turn_track_=0;
  // A new heading can require stopping before a spin even if no obstacle
  // was detected. Penalize advancing through the turn anchor in the same
  // soft QP rows. This is a reference, not a command or a crossing event.
  if (options.encounter_prediction && dual_phase_==DualPhase::BrakeToTurn &&
      last_command_.x()>1.e-6) {
    const Vec2 axis(std::cos(state.z()),std::sin(state.z()));
    const double v=last_command_.x();
    const double advance=.5*v*v/cfg_.dual.braking_acceleration;
    qp.setEncounter(axis,std::vector<double>(robot_.T,axis.dot(state.head<2>())+advance));
    return;
  }
  if (!options.encounter_prediction || dual_phase_!=DualPhase::Drive ||
      dual_segment_+1>=dual_route_.size()) return;
  const Vec2 xy=state.head<2>();
  const Vec2 a=dual_route_[dual_segment_], b=dual_route_[dual_segment_+1];
  const Vec2 f=(b-a).normalized(),side(-f.y(),f.x());
  const double here=xy.dot(f), lateral=(xy-a).dot(side);
  const double half_width=cfg_.width*.5, half_length=cfg_.length*.5;
  const double ahead=(b-xy).dot(f);
  const double margin=options.encounter_margin;
  const double reach=robot_.dt*robot_.T*cfg_.max_speed.x()+half_length+margin;
  std::vector<double> limits(robot_.T,std::numeric_limits<double>::infinity());
  double guide=0.,guide_at=std::numeric_limits<double>::infinity();
  double nearest=guide_at;
  double approach_speed=guide_at;
  bool occupied=false;
  std::optional<LaneAnchor> anchor;
  std::size_t turn_track=0;
  double turn_angle=0.;
  std::optional<Vec2> continued;
  const auto measured=prediction.surfaces.size();
  for (std::size_t k=0;k<measured+prediction.occluded.size();++k) {
    // A missed scan may sustain an existing yield, but cannot establish
    // a new one or justify making a lateral pass. Track identity is
    // stable until the tracker expires or the route is reset.
    const bool hidden=k>=measured;
    DynamicPrediction::Surface forecast;
    if (hidden) {
      const auto& arc=prediction.occluded[k-measured];
      forecast={arc.center,arc.velocity,arc.radius,0.,true,Vec2::Zero(),arc.velocity,arc.track_id};
    }
    const auto& item=hidden ? forecast : prediction.surfaces[k];
    const bool previously_yielding=std::find(previous_tracks.begin(),previous_tracks.end(),
                                             item.track_id)!=previous_tracks.end();
    if (hidden && !previously_yielding) continue;
    const double x=(item.center-xy).dot(f),y=(item.center-a).dot(side);
    const double padding=options.wide_arc_padding*
        std::clamp((item.radius-half_length)/half_width,0.,1.);
    // Before pulling away from a stop, let the *edge* of a moving
    // neighbour clear the swept corners, not just its measured centre.
    // A settled occupant must instead leave both sides available for
    // planning a spatial pass. Keep the original DUNE geometry as well.
    if (padding>0. && !hidden && item.moved && item.quiet_time<options.stationary_confirm &&
        std::abs(last_command_.x())<options.moving_speed && std::abs(x)<half_length+item.radius+margin &&
        std::abs(y-lateral)<std::hypot(half_width,half_length)+item.radius+cfg_.collision_threshold+padding) {
      const double radius=item.radius+std::hypot(half_width,half_length)+cfg_.collision_threshold+padding;
      if (std::hypot(x,y-lateral)<radius) {
        for (double& limit:limits) limit=std::min(limit,here);
        if (std::abs(x)<nearest) {
          nearest=std::abs(x);
          info.local_avoidance_reason="clearing_flank";
        }
        occupied=true;
        yielding_tracks_.push_back(item.track_id);
        continue;
      }
    }
    if (x<=-half_length || x>std::min(options.preview_distance,ahead+half_length)) continue;
    // A consistent acceleration of the same fitted arc can precede the
    // normal static-to-moving transition. Only use it to forecast lane
    // entry. A slow lateral drift or longitudinal approach must not turn
    // into a different PAN flow field.
    const bool entering_fast=options.crossing_entry_preview>0. &&
        std::abs(side.dot(item.growth))>std::max(options.moving_speed,std::abs(f.dot(item.growth))) &&
        side.dot(item.growth)*(y-lateral)<0.;
    const Vec2 velocity=entering_fast ? item.observed_velocity : item.velocity;
    const double vx=f.dot(velocity),vy=side.dot(velocity);
    double growth=0.;
    if (entering_fast) {
      const double reserve=std::max(0.,options.max_speed-velocity.norm());
      growth=side.dot(item.growth)*std::min(options.crossing_entry_preview/options.acceleration_preview,
                                             reserve/item.growth.norm());
    }
    const double width=half_width+item.radius;
    const double extent=half_length+item.radius;
    const bool overlap=std::abs(y-lateral)<width+cfg_.collision_threshold;
    // Measure both escape intervals around a blockage, excluding only the
    // fitted surface itself. A cluster beside the free lane is not a blocker.
    // A circle outside the physical collision band can still occupy the
    // future DUNE clearance band. After a confirmed stop, give NRMP a
    // lateral target for the entire band it is being asked to clear.
    const bool settled=!item.moved || item.quiet_time>=options.stationary_confirm;
    const double side_gap=(padding>0. && settled) ?
        std::max(cfg_.collision_threshold,cfg_.adjust.d_min+padding) : cfg_.collision_threshold;
    const bool in_lane=std::abs(y)<width+side_gap;
    double room[2]={options.maximum_offset,options.maximum_offset};
    // A shorter observation interval is only considered if both shoulders
    // have been seen and leave a complete rolling turn in addition to the
    // normal passage clearance. Absence of lidar returns is not clearance.
    const double turn_room=1./robot_.dual.rollingCurvature();
    const double needed=cfg_.width+2.*cfg_.adjust.d_min;
    const double clear_band=item.radius+needed+2.*turn_room;
    const bool check_room=!hidden && options.open_pass_after>0. && item.moved;
    bool distant[2]={false,false}, confined=false;
    if (in_lane || check_room) {
      for (int j=0;j<points.cols();++j) {
        const Vec2 r=points.col(j)-item.center;
        if (r.squaredNorm()<std::pow(item.radius+.025,2)) continue;
        const double dx=std::abs(r.dot(f)), dy=r.dot(side);
        if (check_room && dx<extent+turn_room) {
          if (std::abs(dy+y)<clear_band) confined=true;
          else distant[dy+y>0.]=true;
        }
        if (dx>extent+.04) continue;
        double& space=room[dy>0.];
        space=std::min(space,std::abs(dy)-item.radius);
      }
    }
    const bool open=check_room && !confined && distant[0] && distant[1];
    // Once the turn has begun a forward-facing scanner no longer sees
    // both shoulders. Continue only for the same, still observed, stationary
    // obstacle. A new displacement or another conflict cancels this memory.
    const bool committed=check_room && previous &&
        (item.center-*previous).norm()<2.5*options.static_match_distance;
    const double dwell=(open || committed) ? options.open_pass_after : options.pause_memory;
    const bool recent=hidden || entering_fast || (item.moved && item.quiet_time<dwell);
    const bool closed=in_lane && std::max(room[0],room[1])<needed;
    const bool incoming=vx<-.04 && std::abs(vx)>std::abs(vy);
    // If a participant gives way on the opposite side, maintain the
    // feasible side clearance instead of steering back between the two.
    const bool separate=!hidden && in_lane && !closed && std::abs(y)>.5*width &&
        y*vy>=-.004 && (incoming || lateral*y<-.008);
    // A late cut-in can already be alongside the front bumper. Do not
    // impose a *behind* halfspace after its separating plane has been
    // crossed. DUNE retains both current and time-projected side returns.
    const double passing=extent+margin+options.crossing_commit_time*std::abs(last_command_.x());
    bool alongside=!previously_yielding && !overlap && x<passing && std::abs(last_command_.x())>.42;
    if (options.continuous_crossings && !alongside && !previously_yielding &&
        !overlap && !hidden && x>0. && x<passing+half_length && last_command_.x()>.42 &&
        vy*(y-lateral)<0. && std::abs(vy)>std::abs(vx)) {
      // Stopping at the leading edge of the next crossing can leave the
      // whole vehicle inside a preceding one. Only omit the behind-plane
      // if the next participant is still far enough to clear the tail.
      // Keep every measured and predicted surface in DUNE in either case.
      const double close=std::min(options.max_speed,std::abs(vy)+std::abs(side.dot(item.growth)));
      // Read the previous NRMP rollout from this pose. A guessed cruise
      // speed is especially misleading during a speed or steering ramp.
      const double tail=x+extent+cfg_.collision_threshold;
      double transit=std::numeric_limits<double>::infinity();
      double advance=0.,last_rate=0.;
      for (int i=1;i<=robot_.T;++i) {
        const double s=(nom.nom_s.col(i).head<2>()-xy).dot(f);
        last_rate=(s-advance)/robot_.dt;
        if (s>=tail) {
          transit=scan_age_+robot_.dt*(i-1+(tail-advance)/(s-advance));
          break;
        }
        advance=s;
      }
      // Only a short tail of a rolling vehicle may extend beyond the
      // final sample. Never extrapolate from a stopped terminal state.
      if (!std::isfinite(transit) && last_rate>0. && ref_speed_>0. && tail-advance<half_length)
        transit=scan_age_+robot_.T*robot_.dt+(tail-advance)/std::min(ref_speed_,last_rate);
      // Growth is a change in velocity over the acceleration preview.
      // Integrate the ramp, rather than applying its end speed at t=0.
      const double ramp=std::min(transit,options.acceleration_preview);
      const double travel=close*transit-.5*ramp*std::max(0.,close-std::abs(vy));
      if (std::isfinite(transit) && std::abs(y-lateral)>width+cfg_.collision_threshold+travel) {
        for (const auto& other:prediction.surfaces) {
          const double dx=(other.center-xy).dot(f),dy=(other.center-xy).dot(side);
          const double v=side.dot(other.velocity);
          if (!other.moved || std::abs(v)<=options.moving_speed || v*dy>=0. ||
              std::abs(dx)>half_length+other.radius+margin || dx>=x-item.radius ||
              x-dx>cfg_.length+other.radius+item.radius+2.*margin) continue;
          if (std::abs(dy)<=half_width+other.radius+margin+
              std::abs(v)*(scan_age_+robot_.T*robot_.dt)) {
            alongside=true;
            break;
          }
        }
      }
    }
    // Consider a closing-speed increase only on an observed, open
    // approach. It brings the soft reference forward in time, without
    // changing the measured velocity used for the separation budget.
    const bool approaching=incoming && open;
    const double closing_growth=approaching ? std::max(0.,-f.dot(item.growth)) : 0.;
    const double closing_speed=std::max(0.,-vx)+closing_growth;
    if (x>0. && x<=reach+closing_speed*robot_.dt*robot_.T &&
        (recent || closed) && !separate && !alongside) {
      // Retain a crossing participant's lane while decelerating into it. On
      // exit the predicted release advances through the horizon, rather than
      // holding a full-length wall until a fixed release timer expires.
      bool contributed=false;
      // A confirmed transverse track also has arrival-time uncertainty
      // without fitted acceleration. Use PAN's leading sample for entry,
      // and the measured trajectory alone when deciding to release.
      const bool lateral_motion=item.moved && std::abs(vy)>std::max(options.moving_speed,std::abs(vx));
      const double offset=std::clamp(lateral,-half_width,half_width);
      for (int i=0;i<robot_.T;++i) {
        const double dt=(i+1)*robot_.dt+scan_age_;
        const double dy=y-offset;
        const double side_at=dy+vy*dt;
        const double band=width+cfg_.collision_threshold+.035;
        // Extend the PAN acceleration estimate only for lane entry. A
        // late accelerating return can deflect the nominal toward the front
        // of the pedestrian before the centre velocity predicts conflict.
        // Keep the measured hypothesis for exit, even if the lead is clear.
        const double lead=side_at+dt*growth+
            std::min(dt,cfg_.pan.flow_time_band)*vy;
        const bool entering=(entering_fast || lateral_motion) && dy*vy<0. &&
                            (dy*lead<=0. || std::abs(lead)<band);
        const bool crosses=entering || dy*side_at<=0. || std::abs(side_at)<band;
        const bool still=std::abs(vy)<.035 && std::abs(dy)<band;
        if (!crosses && !still && !(closed && overlap && std::abs(vy)<.05)) continue;
        // Parallel oncoming traffic outside the footprint remains a normal
        // DUNE side constraint.
        if (incoming && !overlap && !in_lane) continue;
        // Keep enough forward travel to start a rolling detour if an
        // initially moving obstacle becomes stationary in the open.
        const double settle=in_lane ? turn_room*std::max(0.,1.-std::abs(vy)/.20) : 0.;
        const double reserve=closed ? 0. : std::max(settle,
            (open || !check_room) ? options.turn_reserve : 0.);
        // Treat forward travel and stopping at the measured location
        // as alternatives in an open, two-sided passing area. Leave a
        // full turning reserve at the observed position. The forecast
        // still includes the footprint and the entire encounter margin.
        const double approach_room=approaching ? std::max(0.,reserve+vx*dt) : reserve;
        // Keep space to turn around a moving surface wider than the
        // vehicle length if it stops. The reserve saturates at one body
        // width of excess diameter and vanishes on a settled obstacle.
        const double wide=recent ? options.wide_arc_reserve*
            std::clamp((item.radius-half_length)/half_width,0.,1.) : 0.;
        const double front=x+std::min(0.,vx)*dt-extent-margin-approach_room-wide;
        if (approaching && in_lane && -vx>options.moving_speed && ahead>=reach) {
          const double glide=front-closing_growth*dt;
          approach_speed=std::min(approach_speed,std::max(0.,glide)/((i+1)*robot_.dt));
        }
        if (front<limits[i]-here) {
          limits[i]=here+front;
          if (x<nearest) {
            nearest=x;
            info.local_avoidance_reason=hidden ? "occluded_track" : closed ? "occupied_gap" :
                incoming ? "oncoming" : item.quiet_time>.2 ? "paused_crossing" : "crossing";
          }
          occupied=true;contributed=true;
        }
      }
      if (contributed) yielding_tracks_.push_back(item.track_id);
    }
    if ((!recent || separate) && !closed && in_lane && options.passage_bias>0. &&
        x<guide_at && x<options.passage_bias+reach) {
      // Compare free intervals and continuity to break the left/right
      // symmetry of a stopped obstacle. Select a feasible lateral aim; PAN
      // still sees all sensor points and the global route is not changed.
      int preferred=0;
      if (room[0]<needed || (room[1]>=needed && lateral-y>.03)) preferred=1;
      if (options.passage_route_weight>0. && !item.moved && !recent &&
          std::min(room[0],room[1])>=needed) {
        // A previous detour can put the chassis on the centre line of
        // the next obstacle. Compare the lateral effort from the current
        // pose AND back to the route. Fade the latter as the front closes
        // so we never ask for a last-second switch of side.
        const double free=std::max(0.,x-extent);
        const double progress=std::min(1.,free/options.passage_bias);
        const double weight=options.passage_route_weight*progress*progress;
        const double from=lateral/(1.+weight);
        preferred=from-y>.03;
      }
      const double sign=preferred ? 1. : -1.;
      const double shift=std::min(room[preferred]-half_width-cfg_.adjust.d_min,
                                  half_width+margin+padding);
      guide=y+sign*(item.radius+shift);
      guide_at=x;
      turn_track=0;
      if (options.stopped_turn_delay>0. && rotation_clearance_known_ && !recent &&
          item.moved && item.quiet_time>=options.stationary_confirm && item.velocity.isZero() &&
          item.track_id!=stopped_turn_track_ && x>0. &&
          solved_zero_seconds_>=options.stopped_turn_delay &&
          std::abs(last_command_.x())<.003 && std::abs(last_command_.y())<.008 &&
          (!measured_motion_mode_ || (std::abs(measured_motion_.x())<.003 &&
                                      std::abs(measured_motion_.y())<.008))) {
        // A parked arc can lie too close to start a forward rolling turn.
        // Aim at the forward tangent of its swept-body exclusion circle,
        // never at a fixed spin angle. The normal coverage gate still applies.
        const double dist=std::hypot(x,y-lateral);
        const double sweep=std::hypot(half_length,half_width);
        const double tangent=std::asin(std::min(1.,(item.radius+sweep+cfg_.adjust.d_min)/dist));
        // Allow the steering to unwind before driving back towards the
        // nominal. A grazing tangent leaves no reserve on the first roll.
        const double release=std::atan2(margin+padding,dist);
        const double theta=std::atan2(y-lateral,x)+sign*(tangent+release);
        const double change=wrapToPi(std::atan2(f.y(),f.x())+theta-state.z());
        if (points.cols()>0 && std::abs(theta)<cfg_.dual.heading_enter &&
            std::abs(change)>cfg_.dual.heading_exit && dist>item.radius+sweep+cfg_.collision_threshold &&
            (points.colwise()-xy).colwise().norm().minCoeff()>sweep+cfg_.collision_threshold) {
          turn_track=item.track_id;
          turn_angle=state.z()+change;
        }
      }
      anchor.reset();
      if (options.passage_return>0. && !item.moved && !recent)
        anchor=LaneAnchor{item.center,guide,dual_segment_};
      continued.reset();
      if ((open || committed) && item.quiet_time>=dwell)
        continued=committed ? *previous : item.center;
    }
  }
  if (turn_track && !occupied) {
    stopped_turn_track_=turn_track;
    dual_target_yaw_=turn_angle;
    dual_corner_pending_=false;
    dual_phase_=DualPhase::BrakeToTurn;
    cur_vel_array_.setZero();
    pan_.reset();
    nom=dualReference(state);
    info.passage_offset=guide;
    info.local_avoidance_strategy="nrmp_turn";
    info.local_avoidance_reason="stopped_arc_tangent";
    return;
  }
  if (options.passage_return>0.) {
    // Retain only the offset of a static arc we have already reached.
    // A lost observation ahead cannot authorize an unseen passage.
    const auto along=[&](const LaneAnchor& p) {return (p.center-xy).dot(f);};
    if (next_anchor_ && next_anchor_->segment==dual_segment_ && along(*next_anchor_)<=0.)
      rear_anchor_=next_anchor_;
    next_anchor_=anchor;
    if (rear_anchor_ && (rear_anchor_->segment!=dual_segment_ ||
        along(*rear_anchor_)<=-options.passage_return || along(*rear_anchor_)>0.))
      rear_anchor_.reset();
    const bool tail=rear_anchor_ && !std::isfinite(guide_at);
    if (!occupied && (anchor || tail) && ahead>cfg_.dual.lookahead) {
      const auto& pivot=anchor ? *anchor : *rear_anchor_;
      const double at=along(pivot);
      LaneCurve curve{xy,f,at-options.passage_bias,0.,at,pivot.offset,
                      std::min(at+options.passage_return,std::max(at+half_length,ahead))};
      if (anchor && rear_anchor_ && at-along(*rear_anchor_)>cfg_.length &&
          at-along(*rear_anchor_)<=options.passage_return+options.passage_bias) {
        curve.s0=along(*rear_anchor_);
        curve.y0=rear_anchor_->offset;
      }
      Vec2 target=xy+cfg_.dual.lookahead*f-lateral*side;
      target+=curve.shift(target);
      const Vec2 delta=target-xy;
      driveReference(state,nom,target,std::atan2(delta.y(),delta.x()),Vec2::Zero(),&curve);
      info.passage_offset=pivot.offset;
      info.local_avoidance_strategy=anchor ? "nrmp_pass" : "nrmp_rejoin";
      info.local_avoidance_reason=anchor ? "stationary_in_lane" : "stationary_passed";
      return;
    }
  }
  if (occupied) {
    // Spread the available travel over this straight segment. With
    // only the crossing cost the optimizer can try to track cruise
    // until the final moment. This changes a soft reference, leaving
    // every velocity, steering, acceleration and clearance row intact.
    if (std::isfinite(approach_speed)) {
      for (int i=0;i<robot_.T;++i) {
        nom.ref_us(i)=std::min(nom.ref_us(i),approach_speed);
        auto point=nom.ref_s.block<2,1>(0,i+1);
        const double excess=(point-xy).dot(f)-approach_speed*(i+1)*robot_.dt;
        if (excess>0.) point-=excess*f;
      }
    }
    qp.setEncounter(f,limits);
    info.crossing_conflict=true;
    info.local_avoidance_strategy="nrmp_yield";
  } else if (std::isfinite(guide_at)) {
    passing_center_=continued;
    const double span=options.passage_bias;
    const double base=std::atan2(f.y(),f.x());
    for (int i=1;i<=robot_.T;++i) {
      const double remaining=guide_at-(nom.ref_s.col(i).head<2>()-xy).dot(f);
      const double u=std::clamp(1.-remaining/span,0.,1.);
      const double lane=guide*u*u*(3.-2.*u);
      const double slope=guide*6.*u*(1.-u)/span;
      const double actual=(nom.ref_s.col(i).head<2>()-a).dot(side);
      nom.ref_s.col(i).head<2>()+=(lane-actual)*side;
      nom.ref_s(2,i)=state.z()+wrapToPi(base+std::atan(slope)-state.z());
    }
    info.passage_offset=guide;
    info.local_avoidance_strategy="nrmp_pass";
    info.local_avoidance_reason="stationary_in_lane";
  }
}
}  // namespace neupan

// SPDX-License-Identifier: GPL-3.0-or-later
#include "neupan/local_avoidance.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>

namespace neupan {
namespace {
double cross(const Vec2& a, const Vec2& b) { return a.x()*b.y()-a.y()*b.x(); }

double gap(const Vec2& xy, double yaw, const Mat2X& points,
           double half_length, double half_width) {
  const double c=std::cos(yaw),s=std::sin(yaw);
  double best_squared=std::numeric_limits<double>::infinity();
  for (int i=0;i<points.cols();++i) {
    const double dx=points(0,i)-xy.x(),dy=points(1,i)-xy.y();
    const double x=std::max(0.,std::abs(c*dx+s*dy)-half_length);
    if (x*x>=best_squared) continue;
    const double y=std::max(0.,std::abs(-s*dx+c*dy)-half_width);
    best_squared=std::min(best_squared,x*x+y*y);
    if (best_squared==0.) break;
  }
  return std::sqrt(best_squared);
}

struct Sample {
  Vec2 xy, tangent;
  size_t segment;
};
std::vector<Vec2> connector(const Vec3& state,const Sample& goal,double scale,
                           double spacing,double curvature_limit);
Sample sample(const std::vector<Vec2>& path,size_t segment,Vec2 start,double distance) {
  while (segment+1<path.size()) {
    const Vec2 delta=path[segment+1]-start;
    const double length=delta.norm();
    if (length>distance && length>1e-9)
      return {start+distance*delta/length,delta/length,segment};
    distance-=length;start=path[++segment];
  }
  const Vec2 tangent=(path.back()-path[path.size()-2]).normalized();
  return {path.back(),tangent,path.size()-2};
}

struct Clearance { double gap,margin; };
Clearance routeClearance(const std::vector<Vec2>& path,const Mat2X& obstacles,
                double half_length,double half_width,double initial_yaw,
                double threshold,double required,bool reject_early=false) {
  const double first=gap(path.front(),initial_yaw,obstacles,half_length,half_width);
  Clearance result{first,first-threshold};double distance=0.;
  for (size_t i=0;i+1<path.size();++i) {
    // Only candidate rejection may short-circuit. Accepted candidates and
    // nominal clearance diagnostics still cover the complete sampled path.
    if (reject_early && result.margin<0.) return result;
    const Vec2 delta=path[i+1]-path[i];
    if (delta.norm()<1e-9) continue;
    const double yaw=std::atan2(delta.y(),delta.x());
    const double value=gap(path[i],yaw,obstacles,half_length,half_width);
    // A vehicle already inside the extra planning buffer may still steer
    // away. Ramp only that EXTRA buffer; the hardware threshold is never
    // relaxed. Requiring the full buffer at s=0 would deadlock any escape.
    const double limit=threshold+(required-threshold)*std::min(1.,distance/.6);
    result.gap=std::min(result.gap,value);
    result.margin=std::min(result.margin,value-limit);
    distance+=delta.norm();
  }
  if (path.size()>1) {
    const Vec2 delta=path.back()-path[path.size()-2];
    const double value=gap(path.back(),std::atan2(delta.y(),delta.x()),obstacles,half_length,half_width);
    result.gap=std::min(result.gap,value);
    result.margin=std::min(result.margin,value-threshold-(required-threshold)*std::min(1.,distance/.6));
  }
  return result;
}

// Bounded SE(2) search for short/cluttered approaches where a single lateral
// bow cannot fit. Every primitive rolls FORWARD with bounded curvature.
// Occupied points are indexed spatially; no global occupancy map is required.
std::vector<Vec2> searchDetour(const Vec3& state,const Vec2& goal,double goal_yaw,
    bool final_goal,const Mat2X& points,double half_length,double half_width,
    double threshold,double required,double curvature_limit,const LocalAvoidanceOptions& opt,
    double budget_ms,LocalDetour& stats) {
  ++stats.search_attempts;
  const double cell=.5,step=.16;
  const Vec2 forward(std::cos(goal_yaw),std::sin(goal_yaw)),normal(-forward.y(),forward.x());
  const auto cellKey=[](int x,int y) {
    return (std::uint64_t(std::uint32_t(x))<<32)|std::uint32_t(y);
  };
  std::unordered_map<std::uint64_t,std::vector<Vec2>> buckets;
  for (int i=0;i<points.cols();++i)
    buckets[cellKey(static_cast<int>(std::floor(points(0,i)/cell)),
                    static_cast<int>(std::floor(points(1,i)/cell)))].push_back(points.col(i));
  const double radius=std::hypot(half_length,half_width)+required;
  const auto clear=[&](const Vec3& pose,double travelled) {
    const double margin=threshold+(required-threshold)*std::min(1.,travelled/.6);
    const double c=std::cos(pose(2)),s=std::sin(pose(2));
    const int x0=static_cast<int>(std::floor((pose.x()-radius)/cell));
    const int x1=static_cast<int>(std::floor((pose.x()+radius)/cell));
    const int y0=static_cast<int>(std::floor((pose.y()-radius)/cell));
    const int y1=static_cast<int>(std::floor((pose.y()+radius)/cell));
    for (int x=x0;x<=x1;++x) for (int y=y0;y<=y1;++y) {
      const auto it=buckets.find(cellKey(x,y));if(it==buckets.end()) continue;
      for (const auto& p:it->second) {
        const double dx=p.x()-pose.x(),dy=p.y()-pose.y();
        const double bx=std::max(0.,std::abs(c*dx+s*dy)-half_length);
        const double by=std::max(0.,std::abs(-s*dx+c*dy)-half_width);
        if (bx*bx+by*by<margin*margin) return false;
      }
    }
    return true;
  };
  struct Node {Vec3 pose;double cost,distance;int parent,level;};
  if (!clear(state,0.)) {stats.reason="start_inside_stop_clearance";return {};}
  if (!clear(Vec3(goal.x(),goal.y(),goal_yaw),(goal-state.head<2>()).norm())) {
    stats.reason="rejoin_anchor_blocked";return {};
  }
  std::vector<Node> nodes;nodes.reserve(6000);nodes.push_back({state,0.,0.,-1,2});
  using Entry=std::pair<double,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> open;
  open.emplace((goal-state.head<2>()).norm(),0);
  std::unordered_map<std::uint64_t,double> visited;
  const auto key=[&](const Vec3& pose,int level) {
    const auto x=static_cast<std::uint64_t>(std::lround((pose.x()-state.x())/.08)+256);
    const auto y=static_cast<std::uint64_t>(std::lround((pose.y()-state.y())/.08)+256);
    const auto angle=static_cast<std::uint64_t>(std::lround((std::remainder(pose(2),2.*std::acos(-1.))+std::acos(-1.))*72./(2.*std::acos(-1.))))%72;
    return (((x<<10)|y)*72+angle)*5+level;
  };
  const auto advance=[](const Vec3& p,double curvature,double distance) {
    Vec3 q=p;
    if (std::abs(curvature)<1e-9) q.head<2>()+=distance*Vec2(std::cos(p(2)),std::sin(p(2)));
    else {
      q.x()+=(std::sin(p(2)+curvature*distance)-std::sin(p(2)))/curvature;
      q.y()+=(-std::cos(p(2)+curvature*distance)+std::cos(p(2)))/curvature;
    }
    q(2)=std::remainder(p(2)+curvature*distance,2.*std::acos(-1.));return q;
  };
  visited[key(state,2)]=0.;
  const auto begin=std::chrono::steady_clock::now();
  int end=-1,expanded=0;std::vector<Vec2> terminal;
  while (!open.empty() && expanded<2500 && nodes.size()<16000) {
    if ((expanded%32)==0 && std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()>budget_ms) {
      stats.reason="search_budget_exhausted";break;
    }
    const int index=open.top().second;open.pop();const Node node=nodes[index];
    const auto old=visited.find(key(node.pose,node.level));
    if (old!=visited.end() && old->second<node.cost-1e-8) continue;
    ++expanded;
    if ((node.pose.head<2>()-goal).norm()<.45) {
      const Vec2 delta=goal-node.pose.head<2>();
      const double yaw=final_goal ? std::atan2(delta.y(),delta.x()) : goal_yaw;
      const Sample target{goal,Vec2(std::cos(yaw),std::sin(yaw)),0};
      for (double scale:{.8,1.2,1.6}) {
        auto tail=connector(node.pose,target,scale,std::min(.025,opt.sample_spacing),curvature_limit);
        if (tail.empty()) continue;
        bool safe=true;double travelled=node.distance;
        for (size_t i=1;i<tail.size();++i) {
          const Vec2 d=tail[i]-tail[i-1];travelled+=d.norm();
          if (!clear(Vec3(tail[i].x(),tail[i].y(),std::atan2(d.y(),d.x())),travelled)) {safe=false;break;}
        }
        if (safe) {terminal=std::move(tail);end=index;break;}
      }
      if (end>=0) break;
    }
    for (int level=0;level<5;++level) {
      if (std::abs(level-node.level)>2) continue;
      const double curvature=(level-2)*.5*curvature_limit*.95;
      const Vec3 next=advance(node.pose,curvature,step);
      const Vec2 relative=next.head<2>()-state.head<2>();
      if (relative.dot(forward)<-.6 || relative.dot(forward)>opt.preview_distance+.8 ||
          std::abs(relative.dot(normal))>opt.maximum_offset) {++stats.bounds_rejected;continue;}
      bool safe=true;
      for (int i=1;i<=3;++i)
        if (!clear(advance(node.pose,curvature,step*i/3.),node.distance+step*i/3.)) {safe=false;break;}
      if (!safe) continue;
      const double cost=node.cost+step+.015*std::abs(level-node.level)+.003*std::abs(level-2);
      const auto id=key(next,level);const auto previous=visited.find(id);
      if (previous!=visited.end() && previous->second<=cost) continue;
      visited[id]=cost;nodes.push_back({next,cost,node.distance+step,index,level});
      open.emplace(cost+1.35*(next.head<2>()-goal).norm(),static_cast<int>(nodes.size()-1));
    }
  }
  stats.expanded+=expanded;
  if (end<0) {
    if (stats.reason!="search_budget_exhausted") stats.reason=
        expanded>=2500 || nodes.size()>=16000 ? "search_node_limit" : "no_forward_route_in_window";
    return {};
  }
  std::vector<int> chain;
  for (int i=end;i>=0;i=nodes[i].parent) chain.push_back(i);
  std::reverse(chain.begin(),chain.end());std::vector<Vec2> path{state.head<2>()};
  for (size_t i=1;i<chain.size();++i) {
    const Node& a=nodes[chain[i-1]];const Node& b=nodes[chain[i]];
    const double curvature=(b.level-2)*.5*curvature_limit*.95;
    for (int sample=1;sample<=3;++sample) path.push_back(advance(a.pose,curvature,step*sample/3.).head<2>());
  }
  // Never snap the last lattice pose to the anchor: even a 4 cm snap can
  // insert a near-180-degree kink and command a forbidden stationary turn.
  for (size_t i=1;i<terminal.size();++i) path.push_back(terminal[i]);
  stats.reason="repaired";stats.strategy="hybrid_forward";
  return path;
}

double pathLength(const std::vector<Vec2>& path) {
  double length=0.;for (size_t i=1;i<path.size();++i) length+=(path[i]-path[i-1]).norm();return length;
}

void appendTail(std::vector<Vec2>& path,const std::vector<Vec2>& route,size_t segment) {
  for (size_t i=segment+1;i<route.size();++i)
    if ((route[i]-path.back()).norm()>1e-8) path.push_back(route[i]);
}

// A quintic connector has the requested position/tangent and zero endpoint
// curvature. It avoids the false "heading > 0.6" veto without spinning.
std::vector<Vec2> connector(const Vec3& state,const Sample& goal,double scale,
                            double spacing,double curvature_limit) {
  const Vec2 delta=goal.xy-state.head<2>();const double distance=delta.norm();
  if (distance<spacing) return {};
  const Vec2 v0=distance*scale*Vec2(std::cos(state(2)),std::sin(state(2)));
  const Vec2 v1=distance*scale*goal.tangent;
  const Vec2 a3=10.*delta-6.*v0-4.*v1,a4=-15.*delta+8.*v0+7.*v1,a5=6.*delta-3.*v0-3.*v1;
  std::vector<Vec2> path;const int n=std::max(20,static_cast<int>(std::ceil(2.*distance/spacing)));
  for (int i=0;i<=n;++i) {
    const double t=static_cast<double>(i)/n;
    const Vec2 first=v0+3.*a3*t*t+4.*a4*t*t*t+5.*a5*t*t*t*t;
    const Vec2 second=6.*a3*t+12.*a4*t*t+20.*a5*t*t*t;
    if (first.norm()<1e-6 || std::abs(cross(first,second))/std::pow(first.norm(),3)>.95*curvature_limit)
      return {};
    path.push_back(state.head<2>()+v0*t+a3*t*t*t+a4*t*t*t*t+a5*t*t*t*t*t);
  }
  if (pathLength(path)>2.*distance) return {};
  return path;
}
}  // namespace

double Passage::sideClearance(const Vec3& pose,double length,double width) const {
  const Vec2 normal(-axis.y(),axis.x()),forward(std::cos(pose.z()),std::sin(pose.z()));
  const double lateral=(pose.head<2>()-center).dot(normal);
  const double half=.5*(std::abs(forward.dot(axis))*width+std::abs(forward.dot(normal))*length);
  return std::min(right+lateral,left-lateral)-half;
}

Passage findPassage(const Vec3& pose,const Vec2& start,const Vec2& end,
    const Mat2X& points,double length,double width,double threshold,
    double curvature_limit,const LocalAvoidanceOptions& opt) {
  Passage result;
  if (opt.passage_width<=0. || (end-start).norm()<length || curvature_limit<=0.) return result;
  const Vec2 axis=(end-start).normalized(),left(-axis.y(),axis.x());
  if (axis.dot(Vec2(std::cos(pose.z()),std::sin(pose.z())))<.95) return result;
  const Vec2 base=start+(pose.head<2>()-start).dot(axis)*axis;
  const double view=std::min(opt.preview_distance,(end-base).dot(axis));
  if (view<length) return result;
  // Adjacent half-body slices tolerate the front arc of two round legs.
  struct Slice {
    double edge=std::numeric_limits<double>::infinity(),x=0.;
    int count=0;
  };
  const double bin=.5*length;
  std::vector<std::array<Slice,2>> slices(2+size_t(view/bin));
  const double half=.5*width+threshold+opt.passage_min_margin;
  for (int i=0;i<points.cols();++i) {
    const Vec2 delta=points.col(i)-base;
    const double x=delta.dot(axis),y=delta.dot(left);
    if (!delta.allFinite() || x<length || x>view || std::abs(y)<half ||
        std::abs(y)>.5*opt.passage_width) continue;
    for (size_t k:{size_t(x/bin),size_t(x/bin)+1}) {
      auto& s=slices[k][y>0.];
      ++s.count;
      if (std::abs(y)<s.edge) {s.edge=std::abs(y);s.x=x;}
    }
  }
  double best=std::numeric_limits<double>::infinity();
  for (const auto& pair:slices) {
    const auto& right=pair[0];const auto& left_edge=pair[1];
    if (right.count<3 || left_edge.count<3 || std::abs(right.x-left_edge.x)>bin ||
        std::abs(right.edge-left_edge.edge)>bin) continue;
    const double gap=right.edge+left_edge.edge;
    const double x=.5*(right.x+left_edge.x);
    if (gap>opt.passage_width || gap>=best || (result.active() && x>result.ahead(pose)+length)) continue;
    // Compare the usable surfaces THROUGH the exit, beyond the two legs.
    // A centreline return is handled by braking, not by assigning a side.
    double r=right.edge,l=left_edge.edge;
    for (int j=0;j<points.cols();++j) {
      const Vec2 d=points.col(j)-base;
      const double ahead=d.dot(axis)-x,y=d.dot(left);
      if (!d.allFinite() || ahead< -length || ahead>3.*length || std::abs(y)<half) continue;
      auto& edge=y>0. ? l : r;
      edge=std::min(edge,std::abs(y));
    }
    // Split the free space between the wall and the centre line. Right is
    // only a tie-breaker; a blocked right exit reverses the preferred side.
    const double reserve=threshold+std::min(opt.clearance_margin,2.*opt.replan_margin);
    const bool use_left=l>r+opt.passage_min_margin;
    const double room=(use_left ? l : r)-.5*width;
    const double bias=std::min({opt.passage_max_offset,.5*room,room-reserve});
    if (bias<=0. || (use_left ? r : l)+bias<.5*width+reserve) continue;
    // The quintic smoothstep's maximum second derivative is < 6.
    const double span=length+std::max(2.4*length,std::sqrt(6.*bias/(.9*curvature_limit)));
    if (x<span || (end-base).dot(axis)-x<span) continue;
    result.center=base+x*axis;result.axis=axis;
    result.right=r;result.left=l;
    result.offset=use_left ? -bias : bias;result.span=span;best=gap;
  }
  return result;
}

std::vector<Vec2> passageRoute(const Passage& p,const std::vector<Vec2>& original,
                              size_t segment,double spacing,double length) {
  std::vector<Vec2> path;
  const Vec2 right(p.axis.y(),-p.axis.x());
  const int samples=int(std::ceil(2.*p.span/spacing));
  for (int i=0;i<=samples;++i) {
    const double x=p.span*(2.*i/samples-1.);
    const double u=std::clamp((p.span-std::abs(x))/(p.span-length),0.,1.);
    const double weight=u*u*u*(10.+u*(-15.+6.*u));
    path.push_back(p.center+x*p.axis+p.offset*weight*right);
  }
  if ((path.front()-original[segment]).dot(p.axis)>1e-6)
    path.insert(path.begin(),original[segment]);
  appendTail(path,original,segment);
  return path;
}

PassingBay findPassingBay(const Vec3& pose,const Vec2& goal,const Mat2X& points,
    double length,double width,double threshold,double curvature_limit,
    const LocalAvoidanceOptions& opt) {
  PassingBay result;
  const Vec2 start=pose.head<2>(),delta=goal-start;
  const double margin=threshold+opt.replan_margin;
  if (opt.passing_standoff<=0. || delta.norm()<opt.passing_standoff+length) return result;
  const Vec2 axis=delta.normalized(),normal(-axis.y(),axis.x());
  if (axis.dot(Vec2(std::cos(pose.z()),std::sin(pose.z())))<.97) return result;
  // The near faces must admit the ego footprint, but not two abreast with
  // clearance from each other and both side boundaries. Ignore the far wall.
  const double half=.5*width+margin;
  const double span=std::min(opt.preview_distance,delta.norm()-.5*length-margin);
  const double window=.5*length;
  if (span<=opt.passing_standoff) return result;
  const int bins=1+int(std::ceil(span/window));
  std::vector<double> left(bins,span),right(bins,span);
  std::vector<double> obstructions;
  for (int i=0;i<points.cols();++i) {
    const Vec2 p=points.col(i)-start;
    const double x=axis.dot(p),y=normal.dot(p);
    if (x<opt.passing_standoff || x>span) continue;
    if (std::abs(y)<half) {obstructions.push_back(x);continue;}
    auto& d=(y>0 ? left : right)[int(x/window)];
    d=std::min(d,std::abs(y));
  }
  for (int i=1;i<bins;++i) {
    const double l=std::min(left[i],left[i-1]),r=std::min(right[i],right[i-1]);
    if (l+r>2.*width+3.*threshold) continue;
    const double gate=i*window;
    if (gate-opt.passing_standoff<length ||
        std::any_of(obstructions.begin(),obstructions.end(),[&](double x){return x<gate+window;}))
      continue;
    const int returns=std::count_if(obstructions.begin(),obstructions.end(),
        [&](double x){return x>gate+window && x<gate+opt.passing_standoff+length;});
    if (returns<3) continue;
    // Stay outside the centre strip. Test both sides with the full rotated
    // body and reserve room for the opposite rolling connector at the gate.
    const double offset=std::min(opt.maximum_offset,width+2.*margin);
    if (offset<width+margin) return result;
    double best=-1.;
    for (int sign:{1,-1}) for (double shift:{0.,window,2.*window}) {
      const double along=gate-opt.passing_standoff+shift;
      if (along>gate-2.*length) continue;
      const Sample target{start+along*axis+sign*offset*normal,axis,0};
      for (double scale:{1.,.85,1.15}) {
        auto path=connector(pose,target,scale,opt.sample_spacing,curvature_limit);
        if (path.empty()) continue;
        const auto check=routeClearance(path,points,.5*length,.5*width,pose.z(),
            threshold,threshold+std::min(opt.clearance_margin,2.*opt.replan_margin));
        if (check.margin<0. || check.gap-shift<=best) continue;
        best=check.gap-shift;
        result.approach=std::move(path);result.side=sign;
        result.opening=start+gate*axis;result.axis=axis;
      }
    }
    if (!result.approach.empty()) return result;
  }
  return result;
}

LocalDetour proposeLocalDetour(const Vec3& state,
    const std::vector<Vec2>& route,size_t segment,const Mat2X& points,
    double length,double width,double collision_threshold,double curvature_limit,
    const LocalAvoidanceOptions& opt,int preferred_side,bool allow_search) {
  LocalDetour result;
  if (!opt.enabled || points.cols()==0 || segment+1>=route.size()) return result;
  const Vec2 xy=state.head<2>(),direction=(route[segment+1]-route[segment]).normalized();
  const double fraction=std::clamp((xy-route[segment]).dot(direction),0.,(route[segment+1]-route[segment]).norm());
  const Vec2 projection=route[segment]+fraction*direction;
  double available=(route[segment+1]-projection).norm();
  for (size_t i=segment+1;i+1<route.size();++i) available+=(route[i+1]-route[i]).norm();
  const double preview=std::min(opt.preview_distance,available);
  if (preview<opt.sample_spacing) return result;
  std::vector<Vec2> nominal;
  const int samples=std::max(2,static_cast<int>(std::ceil(preview/opt.sample_spacing)));
  for (int i=0;i<=samples;++i) nominal.push_back(sample(route,segment,projection,preview*i/samples).xy);
  nominal.front()=xy;
  const double required=collision_threshold+opt.clearance_margin;
  // Replan hysteresis: a clear narrow corridor must not become impassable
  // merely because the desired detour buffer is larger than its side gaps.
  const auto nominal_clearance=routeClearance(nominal,points,length/2.,width/2.,state(2),
      collision_threshold,collision_threshold+opt.replan_margin);
  result.clearance=nominal_clearance.gap;
  result.blocked=nominal_clearance.margin<0.;
  if (!result.blocked) return result;

  // Only the analytic bow assumes a forward-facing approach. SE(2) recovery
  // below starts from the actual heading and must not inherit this gate.
  const double heading_error=std::remainder(state(2)-std::atan2(direction.y(),direction.x()),2.*std::acos(-1.));
  result.heading_error=heading_error;
  if (!allow_search) {result.reason="retry_deferred";return result;}
  const Vec2 normal(-direction.y(),direction.x());
  const double initial_offset=(xy-projection).dot(normal);
  double best=std::numeric_limits<double>::infinity();
  const double fallback=collision_threshold+std::min(opt.clearance_margin,2.*opt.replan_margin);
  // A small correction can fit between two obstacles even when the smallest
  // regular bow jumps past the centre of the gap. Check these paths against
  // the same footprint and fallback clearance already used by SE(2) search.
  const int fine=opt.fine_offset_step>0. ? int(std::ceil(.3/opt.fine_offset_step))-1 : 0;
  for (double factor:{1.,.85,.70}) {
    // These restrictions apply to the bow formula only, NOT to SE(2) search.
    if (std::abs(heading_error)>.6) break;
    const double span=preview*factor;
    if (span<.8) continue;
    const int count=std::max(2,static_cast<int>(std::ceil(span/opt.sample_spacing)));
    const int levels=static_cast<int>(std::ceil((opt.maximum_offset-.3)/.2));
    for (int shape:{0,1}) for (int sign:{1,-1}) for (int level=-fine;level<=levels;++level) {
      const double amplitude=level<0 ? (fine+level+1)*opt.fine_offset_step :
          std::min(opt.maximum_offset,.3+.2*level);
      ++result.candidates;
      std::vector<Vec2> candidate;
      for (int i=0;i<=count;++i) {
        const double t=static_cast<double>(i)/count,s=span*t;
        const auto base=sample(route,segment,projection,s);
        const Vec2 n(-base.tangent.y(),base.tangent.x());
        const double blend=t*t*t*(10.+t*(-15.+6.*t));
        const double phase=shape==0 ? t : (t<.4 ? t/.8 : (t>.6 ? (1.-t)/.8 : .5));
        const double offset=sign*amplitude*std::pow(std::sin(std::acos(-1.)*phase),2)+
            initial_offset*(1.-blend)+std::tan(heading_error)*s*std::pow(1.-t,2);
        candidate.push_back(base.xy+n*offset);
      }
      candidate.front()=xy;
      double distance=0.,max_curvature=0.;bool feasible=true;
      for (size_t i=0;i+1<candidate.size();++i) {
        const Vec2 delta=candidate[i+1]-candidate[i];distance+=delta.norm();
        if (delta.norm()<1e-8 || delta.dot(direction)<=.1*delta.norm()) {feasible=false;break;}
        if (i>0) {
          const Vec2 previous=candidate[i]-candidate[i-1];
          const double turn=std::atan2(cross(previous,delta),previous.dot(delta));
          const double curvature=2.*std::abs(turn)/(previous.norm()+delta.norm());
          max_curvature=std::max(max_curvature,curvature);
          if (curvature>.85*curvature_limit) {feasible=false;break;}
        }
      }
      if (!feasible) continue;
      // A short repair must not rejoin straight into another visible obstacle
      // that is still within this same preview interval.
      auto checked=candidate;
      for (double s=span+opt.sample_spacing;s<preview+opt.sample_spacing*.5;s+=opt.sample_spacing)
        checked.push_back(sample(route,segment,projection,std::min(s,preview)).xy);
      const auto clearance=routeClearance(checked,points,length/2.,width/2.,state(2),
                                          collision_threshold,level<0 ? fallback : required,true);
      if (clearance.margin<0.) continue;
      const double shortfall=level<0 ? std::max(0.,required-clearance.gap) : 0.;
      const double cost=distance+.6*amplitude*amplitude+.05*max_curvature*max_curvature+10.*shortfall*shortfall+
          (preferred_side!=0 && sign!=preferred_side ? .4 : 0.);
      if (cost>=best) continue;
      best=cost;result.changed=true;result.side=sign;result.clearance=clearance.gap;
      result.strategy=level<0 ? "fine_bow" : "analytic_bow";result.reason="repaired";
      result.route=std::move(candidate);
      const auto join=sample(route,segment,projection,span);
      for (size_t i=join.segment+1;i<route.size();++i)
        if ((route[i]-result.route.back()).norm()>1e-8) result.route.push_back(route[i]);
    }
  }
  if (!result.changed) {
    // Prefer the extra buffer, while allowing a bounded search to use a
    // smaller planning buffer. The configured hardware stop is unchanged.
    const double smaller=fallback;
    for (int pass=0;pass<(smaller<required-1e-8 ? 2 : 1);++pass) {
      const double search_required=pass==0 ? required : smaller;
      const auto begin=std::chrono::steady_clock::now();
      const double budget=search_required<required-1e-8 ? 10. : 25.;
      for (double factor:{1.,.8,.6}) {
        const double span=preview*factor;
        if (span<opt.sample_spacing) continue;
        const auto join=sample(route,segment,projection,span);
        // Rejoining before an obstacle on the unchanged tail is not a repair.
        std::vector<Vec2> tail{join.xy};
        for (double s=span+opt.sample_spacing;s<preview+opt.sample_spacing*.5;s+=opt.sample_spacing)
          tail.push_back(sample(route,segment,projection,std::min(s,preview)).xy);
        if (routeClearance(tail,points,length/2.,width/2.,std::atan2(join.tangent.y(),join.tangent.x()),
                           collision_threshold,search_required).margin<0.) continue;
        const double left=budget-std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        if (left<=0.) {result.reason="search_budget_exhausted";break;}
        auto path=searchDetour(state,join.xy,std::atan2(join.tangent.y(),join.tangent.x()),
            available<=span+1e-6,points,length/2.,width/2.,collision_threshold,
            search_required,curvature_limit,opt,left,result);
        if (path.empty()) continue;
        result.changed=true;result.route=std::move(path);result.side=preferred_side;
        result.clearance=routeClearance(result.route,points,length/2.,width/2.,state(2),
                                       collision_threshold,search_required).gap;
        appendTail(result.route,route,join.segment);break;
      }
      if (result.changed) break;
    }
  }
  if (!result.changed && result.reason=="clear") result.reason="no_clear_rejoin_anchor";
  return result;
}

LocalDetour reconnectLocalRoute(const Vec3& state,const std::vector<Vec2>& original,
    size_t segment,const Mat2X& points,double length,double width,double threshold,
    double curvature_limit,const LocalAvoidanceOptions& opt,double corner_angle,bool require_original_clear) {
  LocalDetour result;result.reason="no_original_rejoin";
  if (original.size()<2 || points.cols()==0) return result;
  // Find nearby forward progress on the ORIGINAL path, bounded by the same
  // preview and without skipping an intentional >100-degree turn.
  segment=std::min(segment,original.size()-2);double walked=0.,nearest=std::numeric_limits<double>::infinity();
  Vec2 projection=original[segment];size_t chosen=segment;
  for (size_t i=segment;i+1<original.size();++i) {
    const Vec2 d=original[i+1]-original[i];if (d.norm()<1e-9) continue;
    const Vec2 p=original[i]+std::clamp((state.head<2>()-original[i]).dot(d)/d.squaredNorm(),0.,1.)*d;
    if ((state.head<2>()-p).squaredNorm()<nearest) {nearest=(state.head<2>()-p).squaredNorm();projection=p;chosen=i;}
    walked+=d.norm();
    if (walked>opt.preview_distance) break;
    if (i+2<original.size()) {
      const Vec2 next=original[i+2]-original[i+1];
      if (std::abs(std::atan2(cross(d,next),d.dot(next)))>corner_angle) break;
    }
  }
  result.original_segment=chosen;
  double available=(original[chosen+1]-projection).norm();
  for (size_t i=chosen+1;i+1<original.size();++i) {
    const Vec2 a=original[i]-original[i-1],b=original[i+1]-original[i];
    if (std::abs(std::atan2(cross(a,b),a.dot(b)))>corner_angle) break;
    available+=b.norm();
  }
  const double preview=std::min(opt.preview_distance,available);
  if (preview<opt.sample_spacing) return result;
  const double required=threshold+opt.clearance_margin;
  if (require_original_clear) {
    std::vector<Vec2> nominal;
    for (double s=0.;s<preview+opt.sample_spacing*.5;s+=opt.sample_spacing)
      nominal.push_back(sample(original,chosen,projection,std::min(s,preview)).xy);
    const Vec2 direction=original[chosen+1]-original[chosen];
    if (routeClearance(nominal,points,length/2.,width/2.,std::atan2(direction.y(),direction.x()),
                       threshold,threshold+opt.replan_margin).margin<0.) {
      result.reason="original_still_blocked";return result;
    }
  }
  double best=std::numeric_limits<double>::infinity();
  const Vec2 forward(std::cos(state(2)),std::sin(state(2)));
  // A different forward anchor avoids the single fixed endpoint trap. The
  // configured preview/maximum_offset and vehicle limits are NOT enlarged.
  for (double span:{std::min(.8,preview),std::min(1.4,preview),std::min(2.2,preview),preview}) {
    const auto join=sample(original,chosen,projection,span);
    if ((join.xy-state.head<2>()).dot(forward)<opt.sample_spacing) continue;
    if (std::sqrt(nearest)>opt.maximum_offset) {result.reason="original_outside_window";continue;}
    for (double scale:{.8,1.2,1.6}) {
      ++result.candidates;
      auto path=connector(state,join,scale,opt.sample_spacing,curvature_limit);
      if (path.empty()) continue;
      // Bound the entire connector relative to the original path's local strip.
      bool inside=true;
      for (const auto& p:path) {
        double distance=std::numeric_limits<double>::infinity();
        const size_t last=sample(original,chosen,projection,preview).segment;
        for (size_t i=chosen;i<=last && i+1<original.size();++i) {
          const Vec2 d=original[i+1]-original[i];if (d.norm()<1e-9) continue;
          const Vec2 q=original[i]+std::clamp((p-original[i]).dot(d)/d.squaredNorm(),0.,1.)*d;
          distance=std::min(distance,(p-q).norm());
        }
        if (distance>opt.maximum_offset) {inside=false;break;}
      }
      if (!inside) continue;
      auto checked=path;
      for (double s=span+opt.sample_spacing;s<preview+opt.sample_spacing*.5;s+=opt.sample_spacing)
        checked.push_back(sample(original,chosen,projection,std::min(s,preview)).xy);
      const auto clearance=routeClearance(checked,points,length/2.,width/2.,state(2),threshold,required,true);
      if (clearance.margin<0.) continue;
      appendTail(path,original,join.segment);
      const double cost=pathLength(path);
      if (cost>=best) continue;
      best=cost;result.route=std::move(path);result.changed=true;result.clearance=clearance.gap;
      result.reason="rejoined_original";result.strategy="original_quintic";
    }
  }
  if (!result.changed) {
    // Curved/cluttered connectors may need SE(2) rather than a single spline.
    // Share ONE bounded budget across anchors; retry frequency is controlled
    // by the planner so an unresolved scene does not monopolize every frame.
    const auto begin=std::chrono::steady_clock::now();
    for (double span:{preview,std::min(2.2,preview),std::min(1.4,preview)}) {
      const auto join=sample(original,chosen,projection,span);
      if ((join.xy-state.head<2>()).dot(forward)<opt.sample_spacing || std::sqrt(nearest)>opt.maximum_offset) continue;
      std::vector<Vec2> tail{join.xy};
      for (double s=span+opt.sample_spacing;s<preview+opt.sample_spacing*.5;s+=opt.sample_spacing)
        tail.push_back(sample(original,chosen,projection,std::min(s,preview)).xy);
      const double yaw=std::atan2(join.tangent.y(),join.tangent.x());
      if (routeClearance(tail,points,length/2.,width/2.,yaw,threshold,required).margin<0.) continue;
      const double left=15.-std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
      if (left<=0.) {result.reason="search_budget_exhausted";break;}
      auto path=searchDetour(state,join.xy,yaw,available<=span+1e-6,points,length/2.,width/2.,
          threshold,required,curvature_limit,opt,left,result);
      if (path.empty()) continue;
      result.clearance=routeClearance(path,points,length/2.,width/2.,state(2),threshold,required).gap;
      appendTail(path,original,join.segment);result.route=std::move(path);result.changed=true;
      result.strategy="original_hybrid";result.reason="rejoined_original";break;
    }
  }
  return result;
}
}  // namespace neupan

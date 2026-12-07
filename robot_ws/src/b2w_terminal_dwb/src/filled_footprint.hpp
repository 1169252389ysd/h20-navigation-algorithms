#pragma once
#include <cmath>
#include <algorithm>
#include "motion_envelope.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "dwb_core/exceptions.hpp"
namespace b2w_terminal_dwb {
// Rectangle versus occupied cell SAT, including the interior. The local rollout
// is sampled at <=1cm / <=1deg; 1.5cm covers the space between sample poses.
inline double footprintCost(nav2_costmap_2d::Costmap2DROS & ros,double x,double y,double a,double guard=.015) {
 auto * map=ros.getCostmap(); double hl=0.,hw=0.;
 for(const auto & p:ros.getRobotFootprint()) {hl=std::max(hl,std::abs(p.x));hw=std::max(hw,std::abs(p.y));}
 if(hl<.549-1e-5 || hw<.275-1e-5) throw std::runtime_error("Invalid B2W footprint");
 hl+=guard;hw+=guard;double c=std::cos(a),s=std::sin(a),h=map->getResolution()/2;
 double ex=hl*std::abs(c)+hw*std::abs(s),ey=hl*std::abs(s)+hw*std::abs(c);
 unsigned int lx,ly,hx,hy;
 if(!map->worldToMap(x-ex,y-ey,lx,ly)||!map->worldToMap(x+ex,y+ey,hx,hy))return -1.;
 double cost=0.;
 for(unsigned int j=ly;j<=hy;++j)for(unsigned int i=lx;i<=hx;++i){
  auto v=map->getCost(i,j);if(v==0)continue;
  double px,py;map->mapToWorld(i,j,px,py);double dx=px-x,dy=py-y;
  if(std::abs(dx*c+dy*s)>hl+h*(std::abs(c)+std::abs(s)) ||
     std::abs(-dx*s+dy*c)>hw+h*(std::abs(c)+std::abs(s)))continue;
  if(v>=254)return -1.;cost=std::max(cost,double(v));
 }
 return cost;
}
// For a collision-free rectangle, the nearest occupied cell lies on the
// occupied region's boundary. Keep all cells for hard collision tests above;
// omit only interior cells from the soft distance calculation.
inline bool obstacleBoundary(const nav2_costmap_2d::Costmap2D & map,unsigned int x,unsigned int y) {
 if(map.getCost(x,y)<254)return false;
 if(x==0 || y==0 || x+1==map.getSizeInCellsX() || y+1==map.getSizeInCellsY())return true;
 for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
  if(map.getCost(x+dx,y+dy)<254)return true;
 return false;
}
class FilledFootprintCritic:public dwb_core::TrajectoryCritic {
 std::vector<std::pair<double,double>> obstacles_;double hl_=0,hw_=0;
 public:
 bool prepare(const geometry_msgs::msg::Pose2D & pose,const nav_2d_msgs::msg::Twist2D &,
  const geometry_msgs::msg::Pose2D &,const nav_2d_msgs::msg::Path2D &) override {
  obstacles_.clear();auto * m=costmap_ros_->getCostmap();hl_=hw_=0.;
  for(const auto & p:costmap_ros_->getRobotFootprint()){hl_=std::max(hl_,std::abs(p.x));hw_=std::max(hw_,std::abs(p.y));}
  for(unsigned int y=0;y<m->getSizeInCellsY();++y)for(unsigned int x=0;x<m->getSizeInCellsX();++x){
   if(!obstacleBoundary(*m,x,y))continue;double wx,wy;m->mapToWorld(x,y,wx,wy);
   if(std::hypot(wx-pose.x,wy-pose.y)<3.)obstacles_.emplace_back(wx,wy);
  }return true;
 }
 double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override {
  double cost=0.,soft=0.;
  for(size_t k=0;k<traj.poses.size();++k){
   const auto & p=traj.poses[k];const auto & q=traj.poses[k ? k-1:0];
   double da=std::atan2(std::sin(p.theta-q.theta),std::cos(p.theta-q.theta));
   int n=std::max({1,int(std::ceil(std::hypot(p.x-q.x,p.y-q.y)/.01)),int(std::ceil(std::abs(da)/(.0174532925)))});
   for(int j=0;j<=n;++j){double u=double(j)/n;double v=footprintCost(*costmap_ros_,q.x+u*(p.x-q.x),q.y+u*(p.y-q.y),q.theta+u*da);
    if(v<0)throw dwb_core::IllegalTrajectoryException(name_,"local footprint collision");cost=std::max(cost,v);}
   double clearance=1.;
   const double c=std::cos(p.theta),s=std::sin(p.theta),r=costmap_ros_->getCostmap()->getResolution()/std::sqrt(2.);
   for(const auto & ob:obstacles_){double dx=ob.first-p.x,dy=ob.second-p.y;
    clearance=std::min(clearance,std::hypot(std::max(0.,std::abs(dx*c+dy*s)-hl_),std::max(0.,std::abs(-dx*s+dy*c)-hw_))-r);}
   soft+=100./(.10+std::max(0.,clearance));
  }
  return cost+soft/std::max(size_t(1),traj.poses.size());
 }
};
class ExactGoalCritic:public dwb_core::TrajectoryCritic {
 geometry_msgs::msg::Pose2D goal_;
 bool near_goal_=false;
 public:
 bool prepare(const geometry_msgs::msg::Pose2D & pose,const nav_2d_msgs::msg::Twist2D &,
  const geometry_msgs::msg::Pose2D & goal,const nav_2d_msgs::msg::Path2D &) override {
   goal_=goal;near_goal_=std::hypot(goal.x-pose.x,goal.y-pose.y)<kSlowdownDistance;return true;
 }
 double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override {
  if(traj.poses.empty())throw dwb_core::IllegalTrajectoryException(name_,"empty trajectory");
  if(!near_goal_)return 0.; // Cruise follows the path; precise attraction is terminal-only.
  const auto & p=traj.poses.back();double dx=goal_.x-p.x,dy=goal_.y-p.y,d=std::hypot(dx,dy);
  double a=std::atan2(dy,dx)-p.theta;
  return d + (d<.6 && d>.03 ? .15*std::abs(std::atan2(std::sin(a),std::cos(a))):0.);
 }
};
}

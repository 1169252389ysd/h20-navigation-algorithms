#include "filled_footprint.hpp"
#include "motion_envelope.hpp"
#include "terminal_policy.hpp"
#include <cassert>
#include <iostream>
int main(){
 using namespace b2w_terminal_dwb;
 ExactGoalCritic critic;geometry_msgs::msg::Pose2D pose,goal;nav_2d_msgs::msg::Twist2D v;nav_2d_msgs::msg::Path2D path;
 goal.x=3.;critic.prepare(pose,v,goal,path);
 dwb_msgs::msg::Trajectory2D a,b;geometry_msgs::msg::Pose2D p;p.x=.8;a.poses.push_back(p);p.y=.4;b.poses.push_back(p);
 assert(critic.scoreTrajectory(a)==0. && critic.scoreTrajectory(b)==0.);
 pose.x=2.5;critic.prepare(pose,v,goal,path);a.poses[0].x=2.8;b.poses[0].x=2.7;
 assert(critic.scoreTrajectory(a)<critic.scoreTrajectory(b));
 TerminalPolicy terminal;terminal.update(.02,1.,0.,0.,0.);
 auto turn=terminal.update(.02,1.,0.,0.,.5);assert(turn.active && std::abs(turn.wz-.3)<1e-9);
 auto brake=terminal.update(.02,.06,0.,.3,.6);assert(brake.wz==0.);
 nav2_costmap_2d::Costmap2D grid(80,80,.05,-2.,-2.,0);
 for(unsigned int y=0;y<80;++y)for(unsigned int x=50;x<80;++x)grid.setCost(x,y,254);
 size_t all=0,boundary=0;
 for(unsigned int y=0;y<80;++y)for(unsigned int x=0;x<80;++x){if(grid.getCost(x,y)>=254)++all;if(obstacleBoundary(grid,x,y))++boundary;}
 assert(boundary<all/4);
 for(double yaw=-1.;yaw<=1.;yaw+=.2)for(double py=-1.;py<=1.;py+=.2){
  double ref=10.,fast=10.;
  for(unsigned int y=0;y<80;++y)for(unsigned int x=0;x<80;++x){
   if(grid.getCost(x,y)<254)continue;double wx,wy;grid.mapToWorld(x,y,wx,wy);
   double dx=wx+1.,dy=wy-py,c=std::cos(yaw),s=std::sin(yaw);
   double d=std::hypot(std::max(0.,std::abs(dx*c+dy*s)-.649),std::max(0.,std::abs(-dx*s+dy*c)-.375));
   ref=std::min(ref,d);if(obstacleBoundary(grid,x,y))fast=std::min(fast,d);
  }
  assert(std::abs(ref-fast)<1e-9);
 }
 assert(kYawMax==.3);std::cout<<"Cruise does not cut towards endpoint; terminal precision retained; yaw .3 PASS\n";
}

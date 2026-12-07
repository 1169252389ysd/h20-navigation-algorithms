#pragma once
#include "dwb_plugins/standard_traj_generator.hpp"
#include "motion_envelope.hpp"
namespace b2w_terminal_dwb {
// Sample only body setpoints supported by the already reviewed adapter/gate.
// The horizon contracts near the goal; retaining a long horizon there would
// prefer zero velocity before entering the 3cm position latch.
class BodyGenerator:public dwb_plugins::StandardTrajectoryGenerator {
 public:
 void horizon(double distance, double speed_cap = kCruiseMax) {
  sample_cap_=std::min(bodySpeedCap(distance), speed_cap);
  sim_time_=rolloutHorizon(distance);
 }
 void startNewIteration(const nav_2d_msgs::msg::Twist2D & v) override {ready_=false;StandardTrajectoryGenerator::startNewIteration(v);}
 bool hasMoreTwists() override {
  if(ready_)return true;
  while(StandardTrajectoryGenerator::hasMoreTwists()){
   cached_=StandardTrajectoryGenerator::nextTwist();
   if((std::abs(cached_.x)<1e-9 || cached_.x>=.03-1e-9) && cached_.x<=sample_cap_+1e-9){ready_=true;return true;}
  }return false;
 }
 nav_2d_msgs::msg::Twist2D nextTwist() override {if(!hasMoreTwists())throw std::runtime_error("No body sample");ready_=false;return cached_;}
 protected:
 geometry_msgs::msg::Pose2D computeNewPosition(const geometry_msgs::msg::Pose2D p,
   const nav_2d_msgs::msg::Twist2D & v,const double dt) override {
  auto q=p;const double da=v.theta*dt;
  if(std::abs(v.theta)<1e-8){q.x+=v.x*std::cos(p.theta)*dt;q.y+=v.x*std::sin(p.theta)*dt;}
  else{q.x+=v.x/v.theta*(std::sin(p.theta+da)-std::sin(p.theta));q.y-=v.x/v.theta*(std::cos(p.theta+da)-std::cos(p.theta));}
  q.theta+=da;return q;
 }
 private:double sample_cap_=kCruiseMax;bool ready_=false;nav_2d_msgs::msg::Twist2D cached_;
};
}

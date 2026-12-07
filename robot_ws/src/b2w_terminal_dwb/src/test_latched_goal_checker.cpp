#include "latched_goal_checker.hpp"
#include <cassert>
#include <iostream>
using namespace b2w_terminal_dwb;
int main(){
 TerminalPolicy p;LatchedGoalChecker c;
 geometry_msgs::msg::Pose at,goal;geometry_msgs::msg::Twist v;
 at.orientation.w=goal.orientation.w=1.;at.position.x=.25;
 c.bind(&p);assert(!c.isGoalReached(at,goal,v));
 p.update(.02,.4,0,0,0);p.update(.25,.4,0,0,.5);
 assert(!c.isGoalReached(at,goal,v));
 p.update(.25,0,0,0,1);p.update(.25,0,0,0,1.6);
 c.reset();assert(!c.isGoalReached(at,goal,v));
 c.bind(&p);v.angular.z=.1;assert(!c.isGoalReached(at,goal,v));
 v.angular.z=0;v.linear.x=.02;assert(!c.isGoalReached(at,goal,v));
 v.linear.x=0;assert(c.isGoalReached(at,goal,v));assert(p.completed());
 p.reset();c.reset();c.bind(&p);
 p.update(.25,0,0,0,2);assert(!c.isGoalReached(at,goal,v));
 p.update(.02,0,0,0,3);p.update(.15,0,0,0,3.5);p.update(.15,0,0,0,4.1);
 goal.orientation.z=std::sin(.2/2);goal.orientation.w=std::cos(.2/2);
 assert(!c.isGoalReached(at,goal,v));
 p.waypointMode(true);
 p.update(.19,2.,.05,.1,5.);
 geometry_msgs::msg::Pose tol;geometry_msgs::msg::Twist speed_tol;
 assert(c.getTolerances(tol,speed_tol));
 assert(std::abs(tol.position.x-.20)<1e-12);
 assert(!c.isGoalReached(at,goal,v));  // Current distance is still 0.25 m.
 at.position.x=.19;goal.orientation.z=1.;goal.orientation.w=0.;
 v.linear.x=.05;v.angular.z=std::numeric_limits<double>::quiet_NaN();
 assert(!c.isGoalReached(at,goal,v));
 v.angular.z=.1;
 assert(c.isGoalReached(at,goal,v));
 std::cout<<"Position-only waypoint and final settled pose checks PASS\n";
}

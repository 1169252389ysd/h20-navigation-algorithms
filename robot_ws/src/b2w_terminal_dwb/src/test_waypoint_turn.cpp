#include "terminal_policy.hpp"
#include "start_heading.hpp"
#include <cassert>
#include <iostream>
using namespace b2w_terminal_dwb;
constexpr double rad(double x){return x*3.14159265358979323846/180.;}

int main(){
  for(double sign : {-1.,1.}){
    StartHeading start;
    assert(start.update(sign*rad(179),0,0,0).hold_translation);
    assert(start.update(sign*rad(179),.1,0,.5).angular_velocity==0.);
    start.update(sign*rad(179),0,0,.6);
    auto first=start.update(sign*rad(179),0,0,1.1);
    assert(first.angular_velocity*sign>0. && first.remaining_arc*sign>rad(170));
    assert(start.update(-sign*rad(179),0,0,1.2).angular_velocity*sign>0.);
    assert(start.update(sign*rad(8.01),0,0,2.).angular_velocity*sign>0.);
    assert(start.update(sign*rad(8),0,sign*.2,2.1).angular_velocity==0.);
    assert(start.update(sign*rad(9),0,0,2.2).hold_translation);
    assert(start.update(sign*rad(10),0,0,2.6).hold_translation);
    // Leaving the acceptance band before settling cancels the pending release.
    assert(start.update(sign*rad(10.01),0,0,2.7).hold_translation);
    start.update(sign*rad(10.01),0,0,2.8);
    assert(start.update(sign*rad(10.01),0,0,3.3).angular_velocity*sign>0.);
    assert(start.update(sign*rad(8),0,0,3.4).hold_translation);
    assert(!start.update(sign*rad(10),0,0,4.).hold_translation && start.finished());

    StartHeading aligned;
    assert(aligned.update(sign*rad(10),0,.1,0).hold_translation);
    assert(aligned.update(sign*rad(10),0,0,.6).hold_translation);
    assert(!aligned.update(sign*rad(10),0,0,1.2).hold_translation);

    StartHeading outside;
    outside.update(sign*rad(10.01),0,0,0);
    assert(outside.update(sign*rad(10.01),0,0,.5).angular_velocity*sign>0.);
  }
  for(double deg : {0.,10.,-90.,179.}) {
    TerminalPolicy p;
    p.waypointMode(true);
    assert(!p.update(.201,rad(deg),.1,.2,0).active);
    auto reached=p.update(.20,rad(deg),.1,.2,.1);
    assert(reached.active && reached.wz==0. && p.ready());
    assert(!p.update(.21,rad(deg),.1,.2,.2).active && !p.ready());
    p.setWaypointRadius(.12);
    assert(!p.update(.13,rad(deg),0,0,.3).active);
    assert(p.update(.12,rad(deg),0,0,.4).active);
  }
  TerminalPolicy final;
  assert(final.headingTolerance()==.1);
  final.update(.01,rad(6),0,0,0);
  assert(final.update(.1,rad(6),0,0,.5).wz>0);
  std::cout<<"Position-only waypoint, exact terminal pose and path start alignment PASS\n";
}

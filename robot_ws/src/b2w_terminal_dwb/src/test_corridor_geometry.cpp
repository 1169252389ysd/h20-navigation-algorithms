#include "corridor_geometry.hpp"

#include <cassert>
#include <fstream>
#include <iostream>

using namespace b2w_terminal_dwb;
using Map = nav2_costmap_2d::Costmap2D;
using Pose = geometry_msgs::msg::Pose2D;
using Path = nav_2d_msgs::msg::Path2D;

Pose point(double x, double y = 0., double yaw = 0.) {
  Pose p; p.x = x; p.y = y; p.theta = yaw; return p;
}
Path path(Pose start = point(0.), Pose end = point(3.)) {
  Path p; p.poses = {start, start, end}; return p;
}
Map emptyMap() { return Map(160, 160, .05, -4., -4., 0); }
void wall(Map & map, double from, double to, double y, unsigned char cost = 254) {
  for (unsigned int i = 0; i < map.getSizeInCellsX(); ++i) {
    double x, unused; map.mapToWorld(i, 0, x, unused);
    unsigned int mx, my;
    if (x >= from && x <= to && map.worldToMap(x, y, mx, my)) map.setCost(mx, my, cost);
  }
}
void walls(Map & map, double from, double to, double half_width, unsigned char cost = 254) {
  wall(map, from, to, -half_width, cost); wall(map, from, to, half_width, cost);
}
void checkEntryAndExit() {
  const auto p = point(0.); const auto route = path();
  auto open = emptyMap(), throat = emptyMap(), intermediate = emptyMap();
  walls(throat, .85, 2.4, .90); walls(intermediate, -.8, 2.4, 1.074);
  CorridorGate gate;
  assert(!gate.update(open,p,route,0.));
  assert(!gate.update(intermediate,p,route,.1));
  assert(gate.update(throat,p,route,.2));
  assert(gate.update(intermediate,p,route,.3));
  for (int step=0; step<9; ++step) assert(gate.update(open,p,route,1.+step*.1));
  assert(gate.update(throat,p,route,1.9));
  assert(gate.update(open,p,route,2.));
  // A missing update window cannot certify sustained open space.
  assert(gate.update(open,p,route,4.));
  for (int step=1; step<10; ++step) assert(gate.update(open,p,route,4.+step*.1));
  assert(!gate.update(open,p,route,5.01));
  assert(gate.update(throat,p,route,5.1));
  auto rear_only = emptyMap(); walls(rear_only,-.70,-.41,.84);
  for (int i=0;i<20;++i) assert(gate.update(rear_only,p,route,5.2+i*.1));
  gate.reset(); assert(!gate.update(open,p,route,8.));
  // Fresh FollowPath/WaypointTransition instance at a doorway: the front is
  // clear; the last few centimetres of its body are still between both walls.
  auto tail = emptyMap(); walls(tail,-3.,-.58,.90);
  assert(gate.update(tail,p,route,8.1));
  gate.reset(); auto behind = emptyMap(); walls(behind,-3.,-.73,.90);
  assert(!gate.update(behind,p,route,8.2));
  auto one_behind = emptyMap(); wall(one_behind,-3.,-.58,.90);
  assert(!gate.update(one_behind,p,route,8.3));
}
void checkCounterexamples() {
  const Pose p=point(0.); const auto route=path(); CorridorGate gate;
  auto m=emptyMap(); wall(m,-1,3,.8); assert(!gate.update(m,p,route,0));
  wall(m,.37,.43,-.85); assert(!gate.update(m,p,route,1));
  wall(m,-1,3,-.8,255); assert(!gate.update(m,p,route,2));
  wall(m,-1,3,-.75,254); assert(gate.update(m,p,route,3));
  auto unknown=emptyMap(); walls(unknown,-1,3,.7,255);
  for (int i=0;i<15;++i) assert(gate.update(unknown,p,route,4+i*.1));
  gate.reset(); assert(!gate.update(unknown,p,route,6));
  auto inflated=emptyMap(); walls(inflated,-1,3,.7,253); assert(!gate.update(inflated,p,route,7));
  auto wide=emptyMap(); walls(wide,-1,3,1.4); assert(!gate.update(wide,p,route,8));
  auto pair=emptyMap(); walls(pair,.17,.43,.85); assert(!gate.update(pair,p,route,9));
  auto narrow=emptyMap(); walls(narrow,-.8,3,.85);
  assert(!gate.update(narrow,p,path(point(1.),point(1.19)),10)); // Short path has no repeated evidence.
  Map cropped(40,36,.05,-.5,-.9,0); assert(!gate.update(cropped,p,route,11));
  auto crossing=emptyMap(); walls(crossing,.7,1.4,.8); wall(crossing,.65,1.5,0.,254);
  assert(!gate.update(crossing,p,route,12));  // Route center itself is blocked.
  auto sideways=emptyMap();
  for(unsigned int i=0; i<sideways.getSizeInCellsY(); ++i) {
    for(double x: {-.8,.8}) {unsigned int mx,my; double wx,wy; sideways.mapToWorld(0,i,wx,wy);
      assert(sideways.worldToMap(x,wy,mx,my)); sideways.setCost(mx,my,254);}
  }
  assert(gate.update(sideways,point(0.,0.,1.57),path(point(0.),point(0.,3.)),13));
}
// Optional replay of a saved frame from an external input archive. This mode reads
// the costmap without starting ROS and prints each measured two-sided width.
void checkFrame(const char * filename) {
  std::ifstream in(filename); double t,x,y,yaw,v,w,res,ox,oy; unsigned int nx,ny;
  in >> t >> x >> y >> yaw >> v >> w >> nx >> ny >> res >> ox >> oy; assert(in && nx && ny);
  Map m(nx,ny,res,ox,oy,0); int cell;
  for (unsigned int j=0;j<ny;++j) for (unsigned int i=0;i<nx;++i) {in>>cell; m.setCost(i,j,cell);}
  size_t n;in>>n; Path plan; for(size_t i=0;i<n;++i) {Pose p;in>>p.x>>p.y>>p.theta;plan.poses.push_back(p);} assert(in);
  const auto p=point(x,y,yaw); CorridorGate gate; assert(gate.update(m,p,plan,10.));
  using namespace corridor_geometry; std::array<Point,10> st; auto count=aheadStations(p,plan,st);
  std::cout<<filename;
  for (size_t i=0;i+1<count;++i) {const auto &a=st[i?i-1:0];const auto &b=st[i+1];const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
    const auto left=measureSide(m,st[i],{-dy/len,dx/len}),right=measureSide(m,st[i],{dy/len,-dx/len});
    if(left.hit_wall && right.hit_wall) std::cout<<"  s="<<i*kStationSpacing<<" width="<<left.distance+right.distance;}
  std::cout<<'\n';
}
int main(int argc, char ** argv) {checkEntryAndExit();checkCounterexamples();for(int i=1;i<argc;++i)checkFrame(argv[i]);}

#include "scan_gate.hpp"
#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

void frame(ScanGate &g, double t, double age=.12) {
  assert(g.accept(t,1000+t,static_cast<std::int64_t>(std::llround((1000+t-age)*1e9))));
}
int main(int argc,char**argv) {
  {
    ScanGate g; frame(g,0);frame(g,.1);frame(g,.21);assert(g.ready());
    g.update(.46,1000.46);assert(!g.ready()&&!g.latched());
    // Three batched frames over 4 ms cannot prove stable recovery.
    frame(g,.50,.19);frame(g,.502,.15);frame(g,.504,.12);
    assert(!g.ready()&&g.state().find("recovering")==0);
    assert(!g.resume(.505,1000.505));
    frame(g,.61);frame(g,.72);assert(g.state().find("waiting_resume")==0);
    assert(g.resume(.72,1000.72));assert(g.ready());
    // Repeated/future/old frames cannot refresh the watchdog.
    assert(!g.accept(.8,1000.8,static_cast<std::int64_t>(1000.60*1e9)));
    assert(!g.accept(.9,1000.9,static_cast<std::int64_t>(1002.0*1e9)));
    g.update(1.34,1001.34);assert(g.latched());
    assert(!g.accept(1.35,1001.35,static_cast<std::int64_t>(1001.23*1e9)));
    assert(!g.resume(1.35,1001.35));
  }
  {
    ScanGate g;frame(g,0);frame(g,.1);frame(g,.21);
    // Watchdog still ages the last scan with a frozen ROS clock.
    g.update(.50,1000.21);assert(!g.ready());
    g.update(.83,1000.21);assert(g.latched());
  }
  {
    ScanGate g;frame(g,0);frame(g,.1);frame(g,.21);
    // A fresh callback arriving after a hard outage must not erase it.
    assert(!g.accept(1.,1001.,static_cast<std::int64_t>(1000.88*1e9)));
    assert(g.latched());
  }
  std::cout<<"PASS deterministic: burst/frozen clock/late arrival/replay/explicit resume\n";
  if(argc>1) {
    std::ifstream in(argv[1]);double t,ros;std::int64_t stamp;char kind;
    ScanGate g;std::string prev;int paused=0,ready=0,waiting=0;
    while(in>>kind>>t>>ros>>stamp) {
      if(kind=='S')g.accept(t,ros,stamp);else g.update(t,ros);
      const auto s=g.state();if(s!=prev){std::cout<<t<<" "<<s<<"\n";prev=s;
        paused+=s.find("paused")==0;ready+=s.find("ready")==0;waiting+=s.find("waiting_resume")==0;}
      assert(!g.latched());
    }
    assert(paused>0&&waiting>0&&ready==1); // No automatic restart after first pause.
    std::cout<<"PASS field replay: paused="<<paused<<" waiting_resume="<<waiting<<"; no hard latch or automatic restart\n";
  }
}

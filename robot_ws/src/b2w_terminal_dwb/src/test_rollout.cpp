#include "filled_footprint.hpp"
#include "latched_goal_checker.hpp"
#include "pluginlib/class_loader.hpp"
#include "nav2_core/controller.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
int main(int argc,char **argv){
 rclcpp::init(argc,argv);int status=0;
 try{
 auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
 auto map=std::make_shared<nav2_costmap_2d::Costmap2DROS>("fixture_map");
 map->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
 map->set_parameter(rclcpp::Parameter("global_frame","map"));
 map->set_parameter(rclcpp::Parameter("footprint_padding",.10));
 map->configure();
 std::vector<geometry_msgs::msg::Point> fp;
 for(auto p:std::vector<std::pair<double,double>>{{.549,.275},{.549,-.275},{-.549,-.275},{-.549,.275}}){geometry_msgs::msg::Point v;v.x=p.first;v.y=p.second;fp.push_back(v);}map->setRobotFootprint(fp);
 std::ifstream grid(argv[1]);int nx,ny;double res,ox,oy;grid>>nx>>ny>>res>>ox>>oy;
 map->getCostmap()->resizeMap(nx,ny,res,ox,oy);
 for(int y=0;y<ny;++y)for(int x=0;x<nx;++x){int v;grid>>v;map->getCostmap()->setCost(x,y,v);}
 auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
 pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core","nav2_core::Controller");auto ctl=loader.createSharedInstance("b2w_terminal_dwb::TerminalDWB");
 ctl->configure(node,"FollowPath",tf,map);ctl->activate();
 b2w_terminal_dwb::LatchedGoalChecker checker;checker.initialize(node,"goal_checker",map);
 nav_msgs::msg::Path path;path.header.frame_id="map";std::ifstream pf(argv[2]);double x,y,a;
 while(pf>>x>>y>>a){geometry_msgs::msg::PoseStamped p;p.header=path.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.z=sin(a/2);p.pose.orientation.w=cos(a/2);path.poses.push_back(p);}
 ctl->setPlan(path);auto pose=path.poses.front();geometry_msgs::msg::Twist speed;std::ofstream out(argv[3]);out<<"t,x,y,yaw,v,w,compute_ms\n";
 double lastx=pose.pose.position.x,lasty=pose.pose.position.y;int stale=0;bool reached=false;double maxms=0.;int steps=0;std::string reason;
 for(int i=0;i<4000;++i){
  pose.header.stamp=node->now();auto start=std::chrono::steady_clock::now();
  geometry_msgs::msg::TwistStamped cmd;
  try{cmd=ctl->computeVelocityCommands(pose,speed,&checker);}catch(const nav2_core::PlannerException & e){reason=e.what();break;}
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();maxms=std::max(ms,maxms);
  x=pose.pose.position.x;y=pose.pose.position.y;a=tf2::getYaw(pose.pose.orientation);
  out<<i*.1<<","<<x<<","<<y<<","<<a<<","<<cmd.twist.linear.x<<","<<cmd.twist.angular.z<<","<<ms<<"\n";
  if(std::hypot(x-path.poses.back().pose.position.x,y-path.poses.back().pose.position.y)<=.03){reached=true;break;}
  if(std::hypot(x-lastx,y-lasty)<.0001 && std::abs(cmd.twist.angular.z)<.001)++stale;else stale=0;lastx=x;lasty=y;
  if(stale>50){reason="local minimum";break;}
  speed=cmd.twist;
  a+=speed.angular.z*.05;x+=speed.linear.x*cos(a)*.1;y+=speed.linear.x*sin(a)*.1;a+=speed.angular.z*.05;
  if(b2w_terminal_dwb::footprintCost(*map,x,y,a,0.)<0){reason="executed collision";break;}
  pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.orientation.z=sin(a/2);pose.pose.orientation.w=cos(a/2);steps=i;
 }
 std::cout<<"RESULT reached="<<reached<<" steps="<<steps<<" max_ms="<<maxms<<" reason="<<reason<<std::endl;
 if(std::getenv("B2W_EXPECT_OBSTACLE_STOP")){if(reached || reason=="executed collision" || pose.pose.position.x>.55 || (reason!="Local trajectory blocked" && reason!="local minimum"))status=1;}else if(std::getenv("B2W_EXPECT_BLOCKED")){if(reached||reason!="Local trajectory blocked"||steps!=0)status=1;}else if(!reached)status=1;ctl->deactivate();ctl->cleanup();map->cleanup();
 }catch(const std::exception & e){std::cerr<<e.what()<<std::endl;status=2;}
 rclcpp::shutdown();return status;
}

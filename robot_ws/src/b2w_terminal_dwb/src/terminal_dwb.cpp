#include "dwb_core/dwb_local_planner.hpp"
#include "dwb_core/illegal_trajectory_tracker.hpp"
#include "nav2_core/exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "terminal_policy.hpp"
#include "start_heading.hpp"
#include "latched_goal_checker.hpp"
#include "filled_footprint.hpp"
#include "body_generator.hpp"
#include "cruise_preference.hpp"
#include "corridor_geometry.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <mutex>
namespace b2w_terminal_dwb {
class TerminalDWB:public dwb_core::DWBLocalPlanner {
 public:
 explicit TerminalDWB(bool waypoint=false) { policy_.waypointMode(waypoint); }
 void activate() override {
  auto node = node_.lock();
  if (policy_.positionOnly()) {
    const auto key=dwb_plugin_name_+".waypoint_xy_tolerance";
    if (!node->has_parameter(key)) node->declare_parameter(key,policy_.positionTolerance());
    policy_.setWaypointRadius(node->get_parameter(key).as_double());
  }
  const std::string preference_param = dwb_plugin_name_ + ".use_cruise_forward_preference";
  if (!node->has_parameter(preference_param)) node->declare_parameter(preference_param, false);
  use_cruise_forward_preference_ = node->get_parameter(preference_param).as_bool();
  const std::string fallback_param = dwb_plugin_name_ + ".use_path_arc_fallback";
  if (!node->has_parameter(fallback_param)) node->declare_parameter(fallback_param, false);
  use_path_arc_fallback_ = node->get_parameter(fallback_param).as_bool();
  const std::string arc_param = dwb_plugin_name_ + ".use_cruise_path_arcs";
  if (!node->has_parameter(arc_param)) node->declare_parameter(arc_param, false);
  use_cruise_path_arcs_ = node->get_parameter(arc_param).as_bool();
  const std::string corridor_param = dwb_plugin_name_ + ".use_corridor_path_arcs";
  if (!node->has_parameter(corridor_param)) node->declare_parameter(corridor_param, false);
  use_corridor_path_arcs_ = node->get_parameter(corridor_param).as_bool();
  const std::string speed_param = dwb_plugin_name_ + ".corridor_max_forward_speed";
  if (!node->has_parameter(speed_param)) node->declare_parameter(speed_param, kPreferredForwardSpeed);
  corridor_max_forward_speed_ = node->get_parameter(speed_param).as_double();
  if (!std::isfinite(corridor_max_forward_speed_) || corridor_max_forward_speed_ < kPreferredForwardSpeed ||
      corridor_max_forward_speed_ > kMaxCorridorForwardSpeed) {
    throw nav2_core::PlannerException(speed_param + " must be between 0.05 and 0.10 m/s");
  }
  if (use_path_arc_fallback_ && (use_cruise_path_arcs_ || use_corridor_path_arcs_)) {
    throw nav2_core::PlannerException("Select either the path arc fallback or a capped arc profile");
  }
  RCLCPP_INFO(logger_, "%s cruise selection: %s", dwb_plugin_name_.c_str(),
    use_path_arc_fallback_ ? "path arc fallback at normal cruise speeds" :
    use_corridor_path_arcs_ ? "path arcs in narrow corridors" :
    use_cruise_path_arcs_ ? "path arcs (0.05 m/s cap)" :
    (use_cruise_forward_preference_ ? "0.5 score preference" : "native DWB"));
  corridor_gate_.reset();
  reported_corridor_.reset();
  if (use_corridor_path_arcs_ || use_path_arc_fallback_) {
    mode_pub_ = node->create_publisher<std_msgs::msg::String>(
      "/b2w_nav/corridor_mode", rclcpp::QoS(1).reliable().transient_local());
    mode_pub_->on_activate();
  }
  hold_=node_.lock()->create_publisher<std_msgs::msg::String>("/b2w_nav/controller_hold",10);hold_->on_activate();
  start_heading_=StartHeading{};policy_.reset();have_goal_=false;terminal_logged_=false;DWBLocalPlanner::activate();
  scales_.clear();for(const auto & c:critics_)scales_.push_back(node_.lock()->get_parameter(dwb_plugin_name_+"."+c->getName()+".scale").as_double());
 }
 void deactivate() override {
  if (mode_pub_) {
    mode_pub_->on_deactivate();
    mode_pub_.reset();
  }
  DWBLocalPlanner::deactivate();
 }
 void setPlan(const nav_msgs::msg::Path & path) override {
  std::lock_guard<std::mutex> lock(mutex_);
  if(path.poses.empty())throw nav2_core::PlannerException("Empty reference path");
  auto end=path.poses.back();end.header.frame_id=path.header.frame_id;
  double da=have_goal_?tf2::getYaw(end.pose.orientation)-tf2::getYaw(goal_.pose.orientation):0.;
  if(!have_goal_||policy_.completed()||end.header.frame_id!=goal_.header.frame_id ||
     std::hypot(end.pose.position.x-goal_.pose.position.x,end.pose.position.y-goal_.pose.position.y)>1e-5 ||
     (!policy_.positionOnly() && std::abs(std::atan2(std::sin(da),std::cos(da)))>1e-5)){
    start_heading_=StartHeading{};policy_.reset();zero_since_=-1.;terminal_logged_=false;
    corridor_gate_.reset();reported_corridor_.reset();
  }
  // Humble also calls setPlan for 1 Hz replans of an active goal. Only recheck
  // the start for a resumed control loop or after a blocked command.
  if (recheck_start_ || (last_control_>=0. && steadySeconds()-last_control_>1.)) {
    start_heading_=StartHeading{};
    recheck_start_=false;
  }
  // Checked plans start at the robot and may repeat positions for in-place turns.
  // Use the first half metre of path geometry, independent of goal orientation.
  if (!start_heading_.finished()) {
    lookahead_=end;
    double travelled=0.;
    for (size_t i=1;i<path.poses.size();++i) {
      const auto & from=path.poses[i-1].pose.position;
      const auto & to=path.poses[i].pose.position;
      const double length=std::hypot(to.x-from.x,to.y-from.y);
      if (travelled+length>=.5 && length>0.) {
        const double u=(.5-travelled)/length;
        lookahead_.pose.position.x=from.x+u*(to.x-from.x);
        lookahead_.pose.position.y=from.y+u*(to.y-from.y);
        break;
      }
      travelled+=length;
    }
  }
  goal_=end;have_goal_=true;DWBLocalPlanner::setPlan(path);
 }
 geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose,
   const geometry_msgs::msg::Twist & speed,nav2_core::GoalChecker * checker) override {
  std::lock_guard<std::mutex> lock(mutex_);
  auto * latched=dynamic_cast<LatchedGoalChecker *>(checker);
  if(!latched||!have_goal_)throw nav2_core::PlannerException("TerminalDWB requires goal and LatchedGoalChecker");
  latched->bind(&policy_);auto goal=goal_;goal.header.stamp=pose.header.stamp;
  try {if(goal.header.frame_id!=pose.header.frame_id)goal=tf_->transform(goal,pose.header.frame_id,tf2::durationFromSec(.2));}
  catch(const tf2::TransformException & e){throw nav2_core::PlannerException(e.what());}
  double d=std::hypot(goal.pose.position.x-pose.pose.position.x,goal.pose.position.y-pose.pose.position.y);
  double a=tf2::getYaw(goal.pose.orientation)-tf2::getYaw(pose.pose.orientation);a=std::atan2(std::sin(a),std::cos(a));
  const double now=steadySeconds();
  last_control_=now;
  auto decision=policy_.update(d,a,std::hypot(speed.linear.x,speed.linear.y),speed.angular.z,now);
  if(!decision.error.empty())throw nav2_core::PlannerException(decision.error);
  try {
   if(decision.active){
    if(!terminal_logged_){RCLCPP_INFO(logger_,"%s at %.6f m",policy_.positionOnly() ? "Waypoint position reached" : "Terminal position latched; aligning heading",d);terminal_logged_=true;}
    return rotationCommand(pose,speed.angular.z,decision.wz,0.);
   }
   if (!start_heading_.finished()) {
    auto target=lookahead_; target.header.stamp=pose.header.stamp;
    try {if (target.header.frame_id!=pose.header.frame_id)
      target=tf_->transform(target,pose.header.frame_id,tf2::durationFromSec(.2));}
    catch (const tf2::TransformException & e){throw nav2_core::PlannerException(e.what());}
    const double dx=target.pose.position.x-pose.pose.position.x;
    const double dy=target.pose.position.y-pose.pose.position.y;
    if (std::hypot(dx,dy)<1e-5) throw nav2_core::PlannerException("Undefined path start direction");
    const double angle=std::atan2(dy,dx)-tf2::getYaw(pose.pose.orientation);
    auto turn=start_heading_.update(std::atan2(std::sin(angle),std::cos(angle)),
                                    std::hypot(speed.linear.x,speed.linear.y),speed.angular.z,now);
    if (turn.hold_translation) {
      zero_since_=-1.;
      return rotationCommand(pose,speed.angular.z,turn.angular_velocity,turn.remaining_arc);
    }
   }
   cycle_goal_distance_ = d;
   // Within 60cm use exact endpoint distance/bearing, not raster-cell path
   // alignment; grid quantisation and the forward alignment point can oppose
   // the final approach outside the 3cm latch.
   for(size_t i=0;i<critics_.size();++i){auto name=critics_[i]->getName();
    if(name=="PathDist"||name=="GoalDist"||name=="PathAlign"||name=="GoalAlign")critics_[i]->setScale(d<.6?0.:scales_[i]);}

   auto cmd=DWBLocalPlanner::computeVelocityCommands(pose,speed,checker);
   if(cmd.twist.linear.x<0. || cmd.twist.linear.x>cycle_speed_cap_+1e-6 || std::abs(cmd.twist.angular.z)>kYawMax+1e-6)
    throw nav2_core::PlannerException("DWB command exceeds reviewed body limits");
   if(std::abs(cmd.twist.linear.x)<1e-6 && std::abs(cmd.twist.angular.z)<1e-6){
    if(zero_since_<0.)zero_since_=now;
    if(now-zero_since_>=1.){blocked();throw nav2_core::PlannerException("Local trajectory blocked");}
   }else zero_since_=-1.;
   return cmd;
  }catch(const dwb_core::NoLegalTrajectoriesException &){blocked();throw nav2_core::PlannerException("Local trajectory blocked");}
 }
 private:
 nav_2d_msgs::msg::Path2D transformGlobalPlan(
     const nav_2d_msgs::msg::Pose2DStamped & pose) override {
   auto plan = DWBLocalPlanner::transformGlobalPlan(pose);
   if ((use_path_arc_fallback_ || use_corridor_path_arcs_) &&
       (pose.header.frame_id != costmap_ros_->getGlobalFrameID() ||
        plan.header.frame_id != costmap_ros_->getGlobalFrameID())) {
     throw nav2_core::PlannerException("Arc path and pose must use the local costmap frame");
   }
   if (use_path_arc_fallback_ || use_corridor_path_arcs_ || use_cruise_path_arcs_ || use_cruise_forward_preference_) cruise_path_ = plan;
   return plan;
 }

 dwb_msgs::msg::TrajectoryScore scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj,
                                                double best_score) override {
   if (!cruise_enabled_ || !isCruiseAlternative(traj.velocity, arc_active_ ? cycle_speed_cap_ : kPreferredForwardSpeed)) {
     return DWBLocalPlanner::scoreTrajectory(traj, best_score);
   }
   // In the uncapped profile, arc eligibility only concerns the fallback.
   // Leave other samples in the native competition with its usual cutoff.
   if (use_path_arc_fallback_ &&
       (!arc_curvature_ || arcYawError(traj.velocity, *arc_curvature_) > kCruiseArcYawTolerance)) {
     return DWBLocalPlanner::scoreTrajectory(traj, best_score);
   }
   // In the legacy capped profile the faster tier must satisfy the same arc guards even when native DWB
   // would choose it outright. Lower-speed native samples remain available.
   if (!use_path_arc_fallback_ && traj.velocity.x > kPreferredForwardSpeed + 1e-6 &&
       (!arc_curvature_ || arcYawError(traj.velocity, *arc_curvature_) > kCruiseArcYawTolerance ||
        !advancesAlongPlan(traj, cruise_path_) || !hasCruiseClearance(*costmap_ros_, traj))) {
     throw dwb_core::IllegalTrajectoryException("CorridorArc", "Fast corridor arc lacks alignment, progress or clearance");
   }
   // Arc selection can use any eligible forward candidate, including one with
   // high soft cost. Score those candidates fully before considering them.
   const double cutoff = arc_active_ ? -1. :
     (best_score <= 0. ? best_score : best_score + kCruiseScoreMargin);
   auto score = DWBLocalPlanner::scoreTrajectory(traj, cutoff);
   if (score.scores.size() == critics_.size() && std::isfinite(score.total) && score.total >= 0. &&
       (arc_active_ || best_score < 0. || withinCruiseScore(score.total, best_score))) {
     forward_alternatives_.push_back(score);
   }
   return score;
 }

 dwb_msgs::msg::TrajectoryScore coreScoringAlgorithm(
     const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D velocity,
     std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override {
   // DWB has transformed this iteration's plan and holds the local costmap
   // mutex here. Apply the mode before the native generator samples any twist.
   arc_active_ = use_corridor_path_arcs_ ?
     corridor_gate_.update(*costmap_ros_->getCostmap(), pose, cruise_path_, steadySeconds()) :
     (use_path_arc_fallback_ || use_cruise_path_arcs_);
   cycle_speed_cap_ = bodySpeedCap(cycle_goal_distance_);
   if (arc_active_ && !use_path_arc_fallback_) {
     // Keep the existing slow approach and the legacy all-route arc profile.
     const bool corridor_cruise = use_corridor_path_arcs_ && cycle_goal_distance_ > kSlowdownDistance;
     cycle_speed_cap_ = std::min(cycle_speed_cap_, corridor_cruise ? corridor_max_forward_speed_ : kPreferredForwardSpeed);
   }
   auto * generator=dynamic_cast<BodyGenerator *>(traj_generator_.get());
   if(!generator)throw nav2_core::PlannerException("Reviewed body generator required");
   generator->horizon(cycle_goal_distance_, cycle_speed_cap_);
   cruise_enabled_ = cycle_goal_distance_ > kSlowdownDistance &&
     (arc_active_ || (!use_corridor_path_arcs_ && use_cruise_forward_preference_));
   const bool report_active = use_path_arc_fallback_ ? cruise_enabled_ : arc_active_;
   if (mode_pub_ && reported_corridor_ != std::optional<bool>(report_active)) {
     const char * mode = use_path_arc_fallback_ ? (cruise_enabled_ ? "path_arc_fallback" : "approach") :
       (arc_active_ ? "corridor" : "open");
     std_msgs::msg::String msg;
     msg.data = "{\"plugin\":\"" + dwb_plugin_name_ + "\",\"mode\":\"" + mode +
       "\",\"linear_cap_mps\":" + std::to_string(cycle_speed_cap_) + "}";
     mode_pub_->publish(msg);
     RCLCPP_INFO(logger_, "%s mode=%s linear cap=%.3f m/s", dwb_plugin_name_.c_str(), mode, cycle_speed_cap_);
     reported_corridor_ = report_active;
   }
   arc_curvature_ = arc_active_ && cruise_enabled_ ? cruiseArcCurvature(pose, cruise_path_) : std::nullopt;
   forward_alternatives_.clear();
   auto nominal = DWBLocalPlanner::coreScoringAlgorithm(pose, velocity, results);
   if (!cruise_enabled_ || std::abs(nominal.traj.velocity.x) > 1e-6) return nominal;
   if (arc_active_ && !arc_curvature_) return nominal;
   std::stable_sort(forward_alternatives_.begin(), forward_alternatives_.end(),
     [&](const auto & a, const auto & b) {
       if (arc_curvature_) {
         if (a.traj.velocity.x != b.traj.velocity.x) return a.traj.velocity.x > b.traj.velocity.x;
         const double a_error = arcYawError(a.traj.velocity, *arc_curvature_);
         const double b_error = arcYawError(b.traj.velocity, *arc_curvature_);
         if (a_error != b_error) return a_error < b_error;
       }
       return a.total < b.total;
     });
   for (const auto & candidate : forward_alternatives_) {
     if (!arc_curvature_ && !withinCruiseScore(candidate.total, nominal.total)) break;
     // Only the legacy capped profile prechecks faster samples during scoring.
     if ((use_path_arc_fallback_ || candidate.traj.velocity.x <= kPreferredForwardSpeed + 1e-6) &&
         ((arc_curvature_ && arcYawError(candidate.traj.velocity, *arc_curvature_) > kCruiseArcYawTolerance) ||
          !advancesAlongPlan(candidate.traj, cruise_path_) ||
          !hasCruiseClearance(*costmap_ros_, candidate.traj))) continue;
     // This hook runs under DWB's costmap lock, before critic debrief and
     // publication of the winning local plan. Keep debug evaluation in sync.
     if (results) {
       const auto entry = std::find(results->twists.begin(), results->twists.end(), candidate);
       if (entry == results->twists.end()) return nominal;
       results->best_index = static_cast<uint16_t>(entry - results->twists.begin());
     }
     RCLCPP_DEBUG(logger_, "Path forward fallback selected vx=%.3f wz=%.3f",
       candidate.traj.velocity.x, candidate.traj.velocity.theta);
     return candidate;
   }
   return nominal;
 }

 bool use_path_arc_fallback_ = false;
 bool use_cruise_forward_preference_ = false;
 bool use_cruise_path_arcs_ = false;
 bool use_corridor_path_arcs_ = false;
 double corridor_max_forward_speed_ = kPreferredForwardSpeed;
 std::optional<double> arc_curvature_;
 bool arc_active_ = false;
 bool cruise_enabled_ = false;
 double cycle_goal_distance_ = 0.;
 double cycle_speed_cap_ = 0.;
 CorridorGate corridor_gate_;
 std::optional<bool> reported_corridor_;
 rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr mode_pub_;
 nav_2d_msgs::msg::Path2D cruise_path_;
 std::vector<dwb_msgs::msg::TrajectoryScore> forward_alternatives_;

 geometry_msgs::msg::TwistStamped rotationCommand(
     const geometry_msgs::msg::PoseStamped & pose,double measured,double requested,double remaining) {
   std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_ros_->getCostmap()->getMutex());
   const double yaw=tf2::getYaw(pose.pose.orientation);
   const double braking=.2*std::abs(measured)+measured*measured/(2.*.5);
   auto check=[&](double arc) {
     const int steps=std::max(1,static_cast<int>(std::ceil(std::abs(arc)/.01)));
     for(int i=0;i<=steps;++i) {
       if(footprintCost(*costmap_ros_,pose.pose.position.x,pose.pose.position.y,yaw+arc*i/steps)<0.) {
         blocked();
         throw nav2_core::PlannerException("Local trajectory blocked");
       }
     }
   };
   // Account for motion still braking even if the new command reverses.
   if (measured*requested<0.) check(std::copysign(braking,measured));
   const double stop_arc=std::copysign(braking+std::abs(requested),requested==0.?measured:requested);
   if (remaining*stop_arc<0.) {check(stop_arc);check(remaining);}
   else check(std::abs(remaining)>std::abs(stop_arc)?remaining:stop_arc);
   geometry_msgs::msg::TwistStamped cmd;
   cmd.header=pose.header; cmd.twist.angular.z=requested;
   return cmd;
 }
 StartHeading start_heading_;
 geometry_msgs::msg::PoseStamped lookahead_;
 static double steadySeconds() {
   return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
 }
 bool recheck_start_=false;
 double last_control_=-1.;
 void blocked(){recheck_start_=true;std_msgs::msg::String m;m.data="{\"state\":\"controller_blocked\",\"reason\":\"Local trajectory blocked\"}";hold_->publish(m);}
 std::vector<double> scales_;
 bool terminal_logged_=false;
 double zero_since_=-1.;
 std::mutex mutex_;TerminalPolicy policy_;geometry_msgs::msg::PoseStamped goal_;bool have_goal_=false;
 rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr hold_;
};
class WaypointDWB : public TerminalDWB { public: WaypointDWB():TerminalDWB(true) {} };
}
PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::TerminalDWB,nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::LatchedGoalChecker,nav2_core::GoalChecker)
PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::FilledFootprintCritic,dwb_core::TrajectoryCritic)

PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::BodyGenerator,dwb_core::TrajectoryGenerator)

PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::ExactGoalCritic,dwb_core::TrajectoryCritic)

PLUGINLIB_EXPORT_CLASS(b2w_terminal_dwb::WaypointDWB,nav2_core::Controller)

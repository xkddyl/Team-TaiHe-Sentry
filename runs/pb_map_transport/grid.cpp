#include <iostream>
#include "nav2_theta_star_planner/theta_star.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/smoother.hpp"
#include "pluginlib/class_loader.hpp"

int main() {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core","nav2_core::GlobalPlanner");
  try {
    planners.createSharedInstance("nav2_theta_star_planner/ThetaStarPlanner");
    return 2;
  } catch (const pluginlib::PluginlibException &error) {
    std::cout << error.what() << std::endl;
  }
  auto planner = planners.createSharedInstance("nav2_theta_star_planner::ThetaStarPlanner");
  pluginlib::ClassLoader<nav2_core::Smoother> smoothers("nav2_core","nav2_core::Smoother");
  auto smoother = smoothers.createSharedInstance("nav2_smoother::SimpleSmoother");
  std::cout << "Constructed both installed plugin classes" << std::endl;
  nav2_costmap_2d::Costmap2D grid(10,10,1,0,0,0);
  theta_star::ThetaStar lesson;
  lesson.costmap_=&grid;
  lesson.size_x_=0; lesson.size_y_=0;
  lesson.w_euc_cost_=1; lesson.w_heuristic_cost_=1; lesson.w_traversal_cost_=1;
  lesson.how_many_corners_=8; lesson.terminal_checking_interval_=100; lesson.allow_unknown_=false;
  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.position.x=start.pose.position.y=1.5;
  goal.pose.position.x=goal.pose.position.y=7.5;
  lesson.setStartAndGoal(start,goal);
  std::vector<coordsW> path;
  if (!lesson.generatePath(path,[]{return false;}) || path.empty()) return 1;
  for (const auto &p:path) std::cout << p.x << "," << p.y << "\n";
}

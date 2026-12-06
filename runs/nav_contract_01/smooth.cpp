#include <iostream>
#include "rclcpp/rclcpp.hpp"
#include "nav2_smoother/simple_smoother.hpp"

class Lesson : public nav2_smoother::SimpleSmoother {
public:
  using nav2_smoother::SimpleSmoother::smoothImpl;
};
int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("smooth_lesson");
  Lesson smoother;
  auto reader=std::make_shared<rclcpp::Node>("map_input");
  auto subscriber=std::make_shared<nav2_costmap_2d::CostmapSubscriber>(reader,"lesson_costmap");
  auto message=std::make_shared<nav2_msgs::msg::Costmap>();
  message->header.frame_id="map";
  message->metadata.size_x=40; message->metadata.size_y=40; message->metadata.resolution=.1;
  message->metadata.origin.orientation.w=1;
  message->data.resize(1600,0);
  subscriber->costmapCallback(message);
  smoother.configure(node,"lesson",nullptr,subscriber,nullptr);
  nav2_costmap_2d::Costmap2D map(40,40,.1,0,0,0);
  for (double budget : {1.,-1.}) {
    nav_msgs::msg::Path path;
    path.header.frame_id="map";
    for(int i=0;i<(argc>1?std::stoi(argv[1]):12);i++){
      geometry_msgs::msg::PoseStamped p;
      p.header=path.header;
      p.pose.position.x=.5+i*.1;
      p.pose.position.y=1.+.03*(i%2);
      p.pose.orientation.w=1;
      path.poses.push_back(p);
    }
    auto before=path;
    bool reversing=false;
    try {
      if (path.poses.empty() && !(argc>2 && std::string(argv[2])=="--raw")) throw std::invalid_argument("empty path rejected before plugin call");
      auto result=smoother.smooth(path,rclcpp::Duration::from_seconds(budget));
      std::cout<<"result "<<result<<std::endl;
      std::cout<<"budget "<<budget<<" returned, points "<<path.poses.size()
               <<" endpoints "<<(path.poses.empty() || (path.poses.front().pose.position==before.poses.front().pose.position &&
                  path.poses.back().pose.position==before.poses.back().pose.position))<<std::endl;
      for(size_t i=0;i<path.poses.size();i++) std::cout<<i<<","<<before.poses[i].pose.position.y<<","<<path.poses[i].pose.position.y<<std::endl;
    } catch(const std::exception&e) {std::cout<<"budget "<<budget<<" exception "<<e.what()<<std::endl;}
  }
  rclcpp::shutdown();
}

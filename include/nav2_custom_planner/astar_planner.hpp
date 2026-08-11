#ifndef ASTAR_PLANNER_HPP_
#define ASTAR_PLANNER_HPP_

#include <string>
#include <vector>
#include <unordered_map>
#include <queue>
#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace nav2_custom_planner
{

// A*节点结构体
struct AStarNode
{
  unsigned int x;
  unsigned int y;
  double g;  // 起点到当前点的实际代价
  double h;  // 当前点到终点的启发式估计
  double f;  // g + h
  int parent_x;
  int parent_y;

  AStarNode() : x(0), y(0), g(0), h(0), f(0), parent_x(-1), parent_y(-1) {}
};

// 优先队列比较器（f值小的优先）
struct CompareF
{
  bool operator()(const AStarNode & a, const AStarNode & b)
  {
    return a.f > b.f;
  }
};

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
  AStarPlanner() = default;
  ~AStarPlanner() = default;

  // 接口必须实现的5个方法
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // 核心：规划路径
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker)  override;

private:
  // 计算启发式距离（曼哈顿距离）
  double heuristic(unsigned int x1, unsigned int y1, unsigned int x2, unsigned int y2);

  // 检查格子是否可通行（非障碍物）
  bool isFree(unsigned int mx, unsigned int my);

  // 世界坐标转栅格坐标
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my);

  // 栅格坐标转世界坐标
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy);

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  std::string name_;
  bool initialized_;
  int max_iterations_;
  double tolerance_;
};

}  // namespace nav2_custom_planner

#endif  // ASTAR_PLANNER_HPP_

#include "nav2_custom_planner/astar_planner.hpp"
#include <cmath>

namespace nav2_custom_planner
{

// ==================== 初始化 ====================
void AStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  (void)tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  name_ = name;

  auto node = parent.lock();
  if (node) {
    node->declare_parameter(name_ + ".max_iterations", 100000);
    node->declare_parameter(name_ + ".tolerance", 0.25);
    node->get_parameter(name_ + ".max_iterations", max_iterations_);
    node->get_parameter(name_ + ".tolerance", tolerance_);
  }

  initialized_ = true;
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "A*规划器已初始化！");
}

void AStarPlanner::cleanup()
{
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "清理A*规划器");
  initialized_ = false;
}

void AStarPlanner::activate()
{
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "激活A*规划器");
}

void AStarPlanner::deactivate()
{
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "停用A*规划器");
}

// ==================== 坐标转换 ====================
bool AStarPlanner::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my)
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

void AStarPlanner::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy)
{
  costmap_->mapToWorld(mx, my, wx, wy);
}

// ==================== 启发式函数 ====================
double AStarPlanner::heuristic(unsigned int x1, unsigned int y1, unsigned int x2, unsigned int y2)
{
  // 曼哈顿距离：|dx| + |dy|
  return static_cast<double>(abs(static_cast<int>(x1) - static_cast<int>(x2)) +
                             abs(static_cast<int>(y1) - static_cast<int>(y2)));
}

// ==================== 检查格子是否可通行 ====================
bool AStarPlanner::isFree(unsigned int mx, unsigned int my)
{
  // 越界检查
  if (mx >= costmap_->getSizeInCellsX() || my >= costmap_->getSizeInCellsY()) {
    return false;
  }
  // costmap中代价 >= 128 视为障碍物
  unsigned char cost = costmap_->getCost(mx, my);
  return cost < 240;
}

// ==================== 核心：A*路径规划 ====================
nav_msgs::msg::Path AStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  (void)cancel_checker;
  nav_msgs::msg::Path global_path;
  global_path.header.stamp = costmap_ros_->now();
  global_path.header.frame_id = costmap_ros_->getGlobalFrameID();

  // 1. 世界坐标转栅格坐标
  unsigned int start_mx, start_my, goal_mx, goal_my;
  if (!worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my)) {
    RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), "起点不在地图范围内");
    return global_path;
  }
  if (!worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my)) {
    RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), "终点不在地图范围内");
    return global_path;
  }

  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"),
    "开始规划: (%u,%u) -> (%u,%u)", start_mx, start_my, goal_mx, goal_my);

  // 2. A*搜索数据结构
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
  std::unordered_map<int, AStarNode> closed_set;
  std::unordered_map<int, AStarNode> all_nodes;

  // 3. 把起点放入open_set
  AStarNode start_node;
  start_node.x = start_mx;
  start_node.y = start_my;
  start_node.g = 0;
  start_node.h = heuristic(start_mx, start_my, goal_mx, goal_my);
  start_node.f = start_node.g + start_node.h;
  start_node.parent_x = -1;
  start_node.parent_y = -1;
  open_set.push(start_node);

  // 8个方向：右、左、上、下、右上、右下、左上、左下
  int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  // 对角线移动代价1.414，直线移动代价1.0
  double move_cost[8] = {1.0, 1.0, 1.0, 1.0, 1.414, 1.414, 1.414, 1.414};

  bool found = false;
  int found_key = 0;
  int iterations = 0;
  int map_width = static_cast<int>(costmap_->getSizeInCellsX());

  // 4. A*主循环
  while (!open_set.empty() && iterations < max_iterations_) {
    iterations++;

    // 取出f值最小的节点
    AStarNode current = open_set.top();
    open_set.pop();

    int current_key = current.y * map_width + current.x;

    // 如果已经在closed_set中，跳过
    if (closed_set.find(current_key) != closed_set.end()) {
      continue;
    }

    closed_set[current_key] = current;
    all_nodes[current_key] = current;

    // 到达终点（在容差范围内）
    if (abs(static_cast<int>(current.x) - static_cast<int>(goal_mx)) <= 1 &&
        abs(static_cast<int>(current.y) - static_cast<int>(goal_my)) <= 1) {
      found = true;
      found_key = current_key;
      RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"),
        "找到路径！迭代次数: %d", iterations);
      break;
    }

    // 扩展8个邻居
    for (int i = 0; i < 8; i++) {
      int nx = static_cast<int>(current.x) + dx[i];
      int ny = static_cast<int>(current.y) + dy[i];

      // 越界检查
      if (nx < 0 || ny < 0 ||
          nx >= static_cast<int>(costmap_->getSizeInCellsX()) ||
          ny >= static_cast<int>(costmap_->getSizeInCellsY())) {
        continue;
      }

      unsigned int unx = static_cast<unsigned int>(nx);
      unsigned int uny = static_cast<unsigned int>(ny);

      // 障碍物检查
      if (!isFree(unx, uny)) {
        continue;
      }

      int neighbor_key = ny * map_width + unx;

      // 已经在closed_set中，跳过
      if (closed_set.find(neighbor_key) != closed_set.end()) {
        continue;
      }

      // 计算g、h、f
      AStarNode neighbor;
      neighbor.x = unx;
      neighbor.y = uny;
      neighbor.g = current.g + move_cost[i];
      neighbor.h = heuristic(unx, uny, goal_mx, goal_my);
      neighbor.f = neighbor.g + neighbor.h;
      neighbor.parent_x = static_cast<int>(current.x);
      neighbor.parent_y = static_cast<int>(current.y);

      open_set.push(neighbor);
    }
  }

  // 5. 没找到路径
  if (!found) {
    RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"),
      "未找到路径！迭代次数: %d", iterations);
    return global_path;
  }

  // 6. 回溯路径（从找到的终点到起点）
  std::vector<AStarNode> path_nodes;

  AStarNode node = closed_set[found_key];
  while (node.parent_x != -1) {
    path_nodes.push_back(node);
    int pkey = node.parent_y * map_width + node.parent_x;
    if (all_nodes.find(pkey) != all_nodes.end()) {
      node = all_nodes[pkey];
    } else {
      break;
    }
  }
  // 加上起点
  path_nodes.push_back(node);


  // 7. 反转路径（起点在前，终点在后），并转换为世界坐标
  std::reverse(path_nodes.begin(), path_nodes.end());

  for (const auto & pn : path_nodes) {
    double wx, wy;
    mapToWorld(pn.x, pn.y, wx, wy);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = global_path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    global_path.poses.push_back(pose);
  }

  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"),
    "路径规划完成，路径点数: %zu", global_path.poses.size());

  return global_path;
}

}  // namespace nav2_custom_planner

// ==================== 注册插件 ====================
// 这行宏告诉pluginlib：这个类是一个Nav2规划器插件，插件名叫"nav2_custom_planner/AStarPlanner"
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_planner::AStarPlanner, nav2_core::GlobalPlanner)

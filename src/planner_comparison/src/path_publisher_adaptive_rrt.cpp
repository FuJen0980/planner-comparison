#include <memory>
#include <utility>
#include <vector>
#include <array>
#include <fstream>
#include <cmath>
#include <limits>
#include <algorithm>

#include <ompl/base/PlannerData.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRT.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class PathPublisher : public rclcpp::Node
{
public:
  struct RectObstacle
  {
    double cx;
    double cy;
    double width;
    double height;
  };

  PathPublisher() : Node("path_publisher_adaptive_rrt"), animation_index_(1)
  {
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/plan", 10);
    obstacle_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>("/obstacle_markers", 10);
    start_goal_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>("/start_goal_markers", 10);
    tree_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/rrt_tree", 10);

    obstacles_ = {
      {5.0, -0.1, 10.4, 0.2},
      {5.0,  8.1, 10.4, 0.2},
      {-0.1, 4.0, 0.2, 8.4},
      {10.1, 4.0, 0.2, 8.4},

      {2.0, 2.5, 0.3, 5.0},
      {4.0, 5.5, 0.3, 5.0},
      {6.0, 2.5, 0.3, 5.0},
      {8.0, 5.5, 0.3, 5.0},

      {3.0, 1.5, 2.0, 0.3},
      {5.0, 6.5, 2.0, 0.3},
      {7.0, 1.5, 2.0, 0.3}
    };

    start_x_ = 0.8;
    start_y_ = 0.8;
    goal_x_ = 9.2;
    goal_y_ = 7.2;

    cached_path_ = compute_path();

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&PathPublisher::publish_all, this));
  }

  void save_tree_csv(const std::string & filename = "tree_adaptive_rrt.csv") const
  {
    std::ofstream file(filename);
    file << "x1,y1,x2,y2\n";

    for (const auto & e : tree_edges_) {
      file << e[0] << "," << e[1] << "," << e[2] << "," << e[3] << "\n";
    }
  }

  void save_path_csv(
    const std::vector<std::pair<double, double>> & points,
    const std::string & filename = "path_adaptive_rrt.csv") const
  {
    std::ofstream file(filename);
    file << "x,y\n";

    for (const auto & p : points) {
      file << p.first << "," << p.second << "\n";
    }
  }

private:
  double wrap_angle(double a) const
  {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  double compute_path_length(const std::vector<std::pair<double, double>> & points) const
  {
    double path_length = 0.0;
    for (size_t i = 1; i < points.size(); ++i) {
      double dx = points[i].first - points[i - 1].first;
      double dy = points[i].second - points[i - 1].second;
      path_length += std::sqrt(dx * dx + dy * dy);
    }
    return path_length;
  }

  double compute_path_smoothness(const std::vector<std::pair<double, double>> & points) const
  {
    if (points.size() < 3) {
      return 0.0;
    }

    double smoothness = 0.0;

    for (size_t i = 1; i + 1 < points.size(); ++i) {
      double dx1 = points[i].first - points[i - 1].first;
      double dy1 = points[i].second - points[i - 1].second;
      double dx2 = points[i + 1].first - points[i].first;
      double dy2 = points[i + 1].second - points[i].second;

      double theta1 = std::atan2(dy1, dx1);
      double theta2 = std::atan2(dy2, dx2);

      smoothness += std::abs(wrap_angle(theta2 - theta1));
    }

    return smoothness;
  }
  double clamp(double x, double lo, double hi) const
  {
    return std::max(lo, std::min(x, hi));
  }

  double compute_goal_bias(double best_dist, int stagnant_steps) const
  {
    // Continuous distance-based bias:
    // far from goal -> low bias
    // near goal -> high bias
    const double p_min = 0.05;
    const double p_max = 0.35;
    const double k = 0.45;

    double distance_term = p_min + (p_max - p_min) * std::exp(-k * best_dist);

    // If progress stalls, add a small bonus toward the goal
    double stagnation_bonus = 0.0;
    if (stagnant_steps >= 3) {
      stagnation_bonus = 0.05;
    }
    if (stagnant_steps >= 6) {
      stagnation_bonus = 0.10;
    }

    return clamp(distance_term + stagnation_bonus, p_min, 0.45);
  }

  bool is_in_collision(double x, double y) const
  {
    for (const auto & obs : obstacles_) {
      double half_w = obs.width / 2.0;
      double half_h = obs.height / 2.0;

      bool inside_x = (x >= obs.cx - half_w) && (x <= obs.cx + half_w);
      bool inside_y = (y >= obs.cy - half_h) && (y <= obs.cy + half_h);

      if (inside_x && inside_y) {
        return true;
      }
    }
    return false;
  }

  double compute_min_distance_to_goal(const ompl::base::PlannerData & planner_data) const
  {
    namespace ob = ompl::base;

    double best = std::numeric_limits<double>::infinity();

    for (unsigned int i = 0; i < planner_data.numVertices(); ++i) {
      const auto & v = planner_data.getVertex(i);
      const auto * s = v.getState()->as<ob::RealVectorStateSpace::StateType>();

      double dx = s->values[0] - goal_x_;
      double dy = s->values[1] - goal_y_;
      double d = std::sqrt(dx * dx + dy * dy);

      if (d < best) {
        best = d;
      }
    }

    return best;
  }

  std::vector<std::pair<double, double>> compute_path()
  {
    namespace ob = ompl::base;
    namespace og = ompl::geometric;

    std::vector<std::pair<double, double>> points;

    auto space = std::make_shared<ob::RealVectorStateSpace>(2);

    ob::RealVectorBounds bounds(2);
    bounds.setLow(0, 0.0);
    bounds.setHigh(0, 10.0);
    bounds.setLow(1, 0.0);
    bounds.setHigh(1, 8.0);
    space->setBounds(bounds);

    og::SimpleSetup ss(space);
    ss.getSpaceInformation()->setStateValidityCheckingResolution(0.005);

    ss.setStateValidityChecker(
      [this](const ob::State * state) -> bool
      {
        const auto * s = state->as<ob::RealVectorStateSpace::StateType>();
        double x = s->values[0];
        double y = s->values[1];
        return !is_in_collision(x, y);
      });

    ob::ScopedState<> start(space);
    start[0] = start_x_;
    start[1] = start_y_;

    ob::ScopedState<> goal(space);
    goal[0] = goal_x_;
    goal[1] = goal_y_;

    ss.setStartAndGoalStates(start, goal);

    auto planner = std::make_shared<og::RRT>(ss.getSpaceInformation());
    planner->setRange(0.5);
    planner->setGoalBias(0.05);
    ss.setPlanner(planner);

    auto t0 = this->now();

    ob::PlannerStatus solved = ob::PlannerStatus::UNKNOWN;
    double total_time = 0.0;
    const double step_time = 0.2;
    const double max_time = 30.0;

    double prev_best_dist = std::numeric_limits<double>::infinity();
    int stagnant_steps = 0;

    while (total_time < max_time) {
      solved = ss.solve(step_time);
      total_time += step_time;

      ob::PlannerData planner_data(ss.getSpaceInformation());
      ss.getPlannerData(planner_data);

      double best_dist = compute_min_distance_to_goal(planner_data);

      // Detect stagnation
      if (best_dist < prev_best_dist - 1e-3) {
        stagnant_steps = 0;
      } else {
        stagnant_steps += 1;
      }
      prev_best_dist = best_dist;

      double new_goal_bias = compute_goal_bias(best_dist, stagnant_steps);
      planner->setGoalBias(new_goal_bias);

      RCLCPP_INFO(
        this->get_logger(),
        "ADAPTIVE_DEBUG,best_dist=%.3f,stagnant_steps=%d,goal_bias=%.3f",
        best_dist, stagnant_steps, new_goal_bias);

      if (solved) {
        RCLCPP_INFO(
          this->get_logger(),
          "Adaptive RRT solved after %.2f s with goal bias %.3f",
          total_time, new_goal_bias);
        break;
      }
    }

    auto t1 = this->now();
    double planning_time_ms = (t1 - t0).seconds() * 1000.0;

    ob::PlannerData planner_data(ss.getSpaceInformation());
    ss.getPlannerData(planner_data);
    build_tree_marker(planner_data);
    save_tree_csv("plot_adaptive_rrt/tree_adaptive_rrt.csv");

    if (solved) {
      og::PathGeometric path = ss.getSolutionPath();
      path.interpolate(100);

      for (std::size_t i = 0; i < path.getStateCount(); ++i) {
        const auto * s = path.getState(i)->as<ob::RealVectorStateSpace::StateType>();
        points.emplace_back(s->values[0], s->values[1]);
      }

      double path_length = compute_path_length(points);
      double smoothness = compute_path_smoothness(points);

      RCLCPP_INFO(
        this->get_logger(),
        "RESULT,planner=AdaptiveRRT,time_ms=%.2f,path_length=%.2f,smoothness=%.4f,success=%d",
        planning_time_ms,
        path_length,
        smoothness,
        1);

      RCLCPP_INFO(
        this->get_logger(),
        "Adaptive Goal-Biased RRT found a maze path with %zu states in %.2f ms",
        points.size(),
        planning_time_ms);
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Adaptive Goal-Biased RRT failed to find a maze path in %.2f ms",
        planning_time_ms);
    }

    save_path_csv(points, "plot_adaptive_rrt/path_adaptive_rrt.csv");
    return points;
  }

  void build_tree_marker(const ompl::base::PlannerData & planner_data)
  {
    namespace ob = ompl::base;

    tree_marker_.header.frame_id = "map";
    tree_marker_.header.stamp = this->get_clock()->now();
    tree_marker_.ns = "adaptive_rrt_tree";
    tree_marker_.id = 0;
    tree_marker_.type = visualization_msgs::msg::Marker::LINE_LIST;
    tree_marker_.action = visualization_msgs::msg::Marker::ADD;
    tree_marker_.pose.orientation.w = 1.0;
    tree_marker_.scale.x = 0.02;
    tree_marker_.color.r = 0.0;
    tree_marker_.color.g = 0.8;
    tree_marker_.color.b = 0.8;
    tree_marker_.color.a = 1.0;
    tree_marker_.points.clear();

    tree_edges_.clear();

    for (unsigned int i = 0; i < planner_data.numVertices(); ++i) {
      std::vector<unsigned int> edges;
      planner_data.getEdges(i, edges);

      const auto & v1 = planner_data.getVertex(i);
      const auto * s1 = v1.getState()->as<ob::RealVectorStateSpace::StateType>();

      for (unsigned int j : edges) {
        if (i >= j) {
          continue;
        }

        const auto & v2 = planner_data.getVertex(j);
        const auto * s2 = v2.getState()->as<ob::RealVectorStateSpace::StateType>();

        geometry_msgs::msg::Point p1;
        p1.x = s1->values[0];
        p1.y = s1->values[1];
        p1.z = 0.08;

        geometry_msgs::msg::Point p2;
        p2.x = s2->values[0];
        p2.y = s2->values[1];
        p2.z = 0.08;

        tree_marker_.points.push_back(p1);
        tree_marker_.points.push_back(p2);

        tree_edges_.push_back({s1->values[0], s1->values[1], s2->values[0], s2->values[1]});
      }
    }
  }

  void publish_path(const std::vector<std::pair<double, double>> & points)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = this->get_clock()->now();
    path.header.frame_id = "map";

    std::size_t limit = points.size();

    if (animate_path_) {
      limit = std::min(animation_index_, points.size());
      if (animation_index_ < points.size()) {
        animation_index_ += 2;
      }
    }

    for (std::size_t i = 0; i < limit; ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = points[i].first;
      pose.pose.position.y = points[i].second;
      pose.pose.position.z = 0.12;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }

    path_pub_->publish(path);
  }

  void publish_obstacles()
  {
    visualization_msgs::msg::MarkerArray marker_array;

    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
      const auto & obs = obstacles_[i];

      visualization_msgs::msg::Marker marker;
      marker.header.stamp = this->get_clock()->now();
      marker.header.frame_id = "map";
      marker.ns = "maze_obstacles";
      marker.id = static_cast<int>(i);
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.action = visualization_msgs::msg::Marker::ADD;

      marker.pose.position.x = obs.cx;
      marker.pose.position.y = obs.cy;
      marker.pose.position.z = 0.0;
      marker.pose.orientation.w = 1.0;

      marker.scale.x = obs.width;
      marker.scale.y = obs.height;
      marker.scale.z = 0.2;

      marker.color.r = 0.8;
      marker.color.g = 0.1;
      marker.color.b = 0.1;
      marker.color.a = 0.9;

      marker_array.markers.push_back(marker);
    }

    obstacle_pub_->publish(marker_array);
  }

  void publish_start_goal()
  {
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker start_marker;
    start_marker.header.stamp = this->get_clock()->now();
    start_marker.header.frame_id = "map";
    start_marker.ns = "start_goal";
    start_marker.id = 100;
    start_marker.type = visualization_msgs::msg::Marker::SPHERE;
    start_marker.action = visualization_msgs::msg::Marker::ADD;
    start_marker.pose.position.x = start_x_;
    start_marker.pose.position.y = start_y_;
    start_marker.pose.position.z = 0.1;
    start_marker.pose.orientation.w = 1.0;
    start_marker.scale.x = 0.35;
    start_marker.scale.y = 0.35;
    start_marker.scale.z = 0.35;
    start_marker.color.r = 0.0;
    start_marker.color.g = 1.0;
    start_marker.color.b = 0.0;
    start_marker.color.a = 1.0;

    visualization_msgs::msg::Marker goal_marker;
    goal_marker.header = start_marker.header;
    goal_marker.ns = "start_goal";
    goal_marker.id = 101;
    goal_marker.type = visualization_msgs::msg::Marker::SPHERE;
    goal_marker.action = visualization_msgs::msg::Marker::ADD;
    goal_marker.pose.position.x = goal_x_;
    goal_marker.pose.position.y = goal_y_;
    goal_marker.pose.position.z = 0.1;
    goal_marker.pose.orientation.w = 1.0;
    goal_marker.scale.x = 0.35;
    goal_marker.scale.y = 0.35;
    goal_marker.scale.z = 0.35;
    goal_marker.color.r = 1.0;
    goal_marker.color.g = 1.0;
    goal_marker.color.b = 0.0;
    goal_marker.color.a = 1.0;

    marker_array.markers.push_back(start_marker);
    marker_array.markers.push_back(goal_marker);

    start_goal_pub_->publish(marker_array);
  }

  void publish_tree()
  {
    tree_marker_.header.stamp = this->get_clock()->now();
    tree_pub_->publish(tree_marker_);
  }

  void publish_all()
  {
    publish_obstacles();
    publish_start_goal();
    publish_tree();
    publish_path(cached_path_);
  }

  std::vector<RectObstacle> obstacles_;
  std::vector<std::pair<double, double>> cached_path_;

  double start_x_;
  double start_y_;
  double goal_x_;
  double goal_y_;

  bool animate_path_ = false;
  std::size_t animation_index_;

  visualization_msgs::msg::Marker tree_marker_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr start_goal_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr tree_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<std::array<double, 4>> tree_edges_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PathPublisher>();
  (void)node;
  rclcpp::shutdown();
  return 0;
}
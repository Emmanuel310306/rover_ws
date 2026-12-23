/*
 * StraightLinePlanner - Nav2 global planner for the excavation rover.
 *
 *   nothing in the way  -> ONE straight line from the rover to the goal
 *   obstacle in the way -> A* finds a way round it (keeping clear of obstacles), then that route
 *                          is pulled tight into as FEW STRAIGHT SEGMENTS as possible. No curves.
 *
 * Cells the rover may not use: obstacles + their inflation up to the rover radius (costmap
 * "inscribed"); with allow_unknown: false also unknown cells (stored_map known_only mode already
 * marks unmapped floor as obstacles). Straight segments also stay out of cells costlier than
 * line_cost (= keep ~0.75 m from obstacles) unless the route itself has to pass closer there.
 * Right around the rover (start_escape) inflated cells are allowed, so it can always drive away
 * from a rock it is standing next to (the Theta* and A* planners refuse to start there).
 *
 * partial_paths (live camera map, known floor only): the goal is on floor the camera has NOT seen
 * yet -> an OPTIMISTIC route is planned (floor not seen yet counted as drivable, walls / rocks /
 * pits as they are, seen_map_topic tells which is which) and only its first part, the part on
 * SEEN floor, becomes the path (blue line). The rover drives it and looks along the route, the
 * camera sees more floor, the path grows every second until it reaches the goal. (Just going to
 * the seen point nearest the goal led the rover into dead ends between a wall and rocks.)
 * Without a seen map / optimistic route: the seen point nearest the goal.
 *
 * Parameters (planner_server, <name>.):
 *   allow_unknown  (true)  false = never plan over unknown cells
 *   line_cost      (128)   0..252: max costmap cost a straight segment may cross
 *   cost_weight    (3.0)   how strongly the detour search avoids cells near obstacles
 *   goal_tolerance (0.25)  m: goal on an obstacle -> use the nearest free cell this close
 *   start_escape   (0.6)   m: around the rover, inflated (not lethal) cells are allowed
 *   partial_paths  (false) true = goal not on known floor -> path along the seen part of the way
 *   seen_map_topic ("")    OccupancyGrid: 0 seen floor, 100 obstacle, -1 not seen (map_combiner)
 *   unknown_penalty (1.5)  optimistic route: one metre of unseen floor counts as this many metres
 */
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_planner
{

using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;   // 253
using nav2_costmap_2d::LETHAL_OBSTACLE;               // 254
using nav2_costmap_2d::NO_INFORMATION;                // 255

class StraightLinePlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    costmap_ = costmap_ros->getCostmap();
    frame_ = costmap_ros->getGlobalFrameID();
    auto param = [&](const std::string & n, const rclcpp::ParameterValue & v) {
        nav2_util::declare_parameter_if_not_declared(node, name + "." + n, v);
        return node->get_parameter(name + "." + n);
      };
    allow_unknown_ = param("allow_unknown", rclcpp::ParameterValue(true)).as_bool();
    line_cost_ = static_cast<int>(param("line_cost", rclcpp::ParameterValue(128)).as_int());
    cost_weight_ = param("cost_weight", rclcpp::ParameterValue(3.0)).as_double();
    goal_tolerance_ = param("goal_tolerance", rclcpp::ParameterValue(0.25)).as_double();
    start_escape_ = param("start_escape", rclcpp::ParameterValue(0.6)).as_double();
    partial_ = param("partial_paths", rclcpp::ParameterValue(false)).as_bool();
    unknown_penalty_ = param("unknown_penalty", rclcpp::ParameterValue(1.5)).as_double();
    const std::string seen_topic = param("seen_map_topic", rclcpp::ParameterValue(std::string("")))
      .as_string();
    costmap_ros_ = costmap_ros;
    if (partial_ && !seen_topic.empty()) {
      seen_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        seen_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {
          std::lock_guard<std::mutex> l(seen_mutex_);
          seen_ = m;
        });
    }
    RCLCPP_INFO(
      logger_, "StraightLinePlanner: straight lines; around obstacles straight segments "
      "(line_cost %d, allow_unknown %s, partial_paths %s)", line_cost_,
      allow_unknown_ ? "true" : "false", partial_ ? "true" : "false");
  }

  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    W_ = static_cast<int>(costmap_->getSizeInCellsX());
    H_ = static_cast<int>(costmap_->getSizeInCellsY());
    const double res = costmap_->getResolution();
    unsigned int ux, uy;
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, ux, uy)) {
      throw nav2_core::StartOutsideMapBounds("rover is outside the planning map");
    }
    sx_ = static_cast<int>(ux);
    sy_ = static_cast<int>(uy);
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, ux, uy)) {
      throw nav2_core::GoalOutsideMapBounds("goal is outside the planning map");
    }
    gx_ = static_cast<int>(ux);
    gy_ = static_cast<int>(uy);
    body2_ = sq(0.35 / res);
    escape2_ = sq(start_escape_ / res);

    // goal on an obstacle / unknown floor -> nearest usable cell within goal_tolerance
    double goal_x = goal.pose.position.x, goal_y = goal.pose.position.y;
    if (blocked(gx_, gy_)) {
      const int r = static_cast<int>(std::ceil(goal_tolerance_ / res));
      int best_d2 = std::numeric_limits<int>::max(), bx = -1, by = -1;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int x = gx_ + dx, y = gy_ + dy, d2 = dx * dx + dy * dy;
          if (d2 <= r * r && d2 < best_d2 && inside(x, y) && !blocked(x, y)) {
            best_d2 = d2;
            bx = x;
            by = y;
          }
        }
      }
      if (bx >= 0) {
        gx_ = bx;
        gy_ = by;
        costmap_->mapToWorld(gx_, gy_, goal_x, goal_y);
      } else if (!partial_) {
        throw nav2_core::GoalOccupied(
                "goal is on an obstacle / too close to one / on floor the map does not know");
      }                                   // partial_paths: A* below finds the closest point
    }

    std::vector<std::pair<int, int>> corners;
    bool partial = false;
    if (sx_ == gx_ && sy_ == gy_) {
      corners = {{sx_, sy_}, {gx_, gy_}};
    } else if (lineOk(sx_, sy_, gx_, gy_, line_cost_)) {
      corners = {{sx_, sy_}, {gx_, gy_}};             // the straight line is free
    } else {
      int closest = -1;
      const std::vector<int> route = astar(cancel_checker, partial_ ? &closest : nullptr);
      if (!route.empty()) {
        corners = pull(route);
      } else if (partial_ && closest >= 0) {
        // goal not reachable on the known floor: drive the SEEN part of an optimistic route
        // (fallback: to the known point closest to the goal)
        partial = true;
        const double gwx = goal.pose.position.x, gwy = goal.pose.position.y;
        std::vector<int> part;
        double look_x = gwx, look_y = gwy;
        if (!seenPart(cancel_checker, part, look_x, look_y)) {
          look_x = gwx;
          look_y = gwy;
          part.clear();
          if (closest != idx(sx_, sy_)) {
            part = astarTo(closest, cancel_checker);
          }
        }
        if (part.size() < 2) {
          corners = {{sx_, sy_}, {sx_, sy_}};          // nothing to drive: just look that way
          goal_x = start.pose.position.x;
          goal_y = start.pose.position.y;
        } else {
          gx_ = part.back() % W_;
          gy_ = part.back() / W_;
          costmap_->mapToWorld(gx_, gy_, goal_x, goal_y);
          corners = pull(part);
        }
        end_yaw_ = std::atan2(look_y - goal_y, look_x - goal_x);
        const double now = clock_->now().seconds();
        if (now - last_note_ > 5.0) {
          last_note_ = now;
          RCLCPP_INFO(
            logger_, "goal not on the seen floor yet: path ends at the edge of the seen floor, "
            "%.1f m from the goal (grows as the camera sees more)",
            std::hypot(gwx - goal_x, gwy - goal_y));
        }
      } else {
        throw nav2_core::NoValidPathCouldBeFound(
                "no way to the goal (blocked by obstacles / unmapped floor)");
      }
    }

    // corners -> densely sampled straight segments (world coordinates)
    std::vector<std::pair<double, double>> pts;
    for (const auto & c : corners) {
      double wx, wy;
      costmap_->mapToWorld(c.first, c.second, wx, wy);
      pts.emplace_back(wx, wy);
    }
    pts.front() = {start.pose.position.x, start.pose.position.y};
    pts.back() = {goal_x, goal_y};

    nav_msgs::msg::Path path;
    path.header.frame_id = frame_;
    path.header.stamp = clock_->now();
    auto add = [&](double x, double y, double yaw) {
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        p.pose.position.x = x;
        p.pose.position.y = y;
        p.pose.orientation.z = std::sin(yaw / 2.0);
        p.pose.orientation.w = std::cos(yaw / 2.0);
        path.poses.push_back(p);
      };
    for (size_t k = 0; k + 1 < pts.size(); ++k) {
      const double ax = pts[k].first, ay = pts[k].second;
      const double bx = pts[k + 1].first, by = pts[k + 1].second;
      const double len = std::hypot(bx - ax, by - ay);
      if (len < 1e-6) {
        continue;
      }
      const double yaw = std::atan2(by - ay, bx - ax);
      const int steps = std::max(1, static_cast<int>(std::ceil(len / res)));
      for (int s = 0; s < steps; ++s) {
        const double f = static_cast<double>(s) / steps;
        add(ax + f * (bx - ax), ay + f * (by - ay), yaw);
      }
    }
    geometry_msgs::msg::PoseStamped last = goal;
    last.header = path.header;
    last.pose.position.x = goal_x;
    last.pose.position.y = goal_y;
    if (partial) {                        // end of the seen floor: look towards the goal
      last.pose.orientation = geometry_msgs::msg::Quaternion();
      last.pose.orientation.z = std::sin(end_yaw_ / 2.0);
      last.pose.orientation.w = std::cos(end_yaw_ / 2.0);
    }
    path.poses.push_back(last);
    RCLCPP_DEBUG(logger_, "plan: %zu straight segment(s)", corners.size() - 1);
    return path;
  }

private:
  static double sq(double v) {return v * v;}
  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < W_ && y < H_;}
  int idx(int x, int y) const {return y * W_ + x;}
  double d2start(int x, int y) const {return sq(x - sx_) + sq(y - sy_);}
  bool relaxed(int x, int y) const
  {
    return d2start(x, y) <= escape2_ || sq(x - gx_) + sq(y - gy_) <= escape2_;
  }

  bool blocked(int x, int y) const
  {
    const unsigned char c = costmap_->getCost(x, y);
    const double d2 = d2start(x, y);
    if (d2 <= body2_) {
      return false;                       // under / right next to the rover: it is there
    }
    if (c == NO_INFORMATION) {
      return !allow_unknown_;
    }
    if (c == LETHAL_OBSTACLE) {
      return true;
    }
    if (c == INSCRIBED_INFLATED_OBSTACLE) {
      return d2 > escape2_;               // allowed only to drive away from where it stands
    }
    return false;
  }

  int cellCost(int x, int y) const
  {
    const unsigned char c = costmap_->getCost(x, y);
    if (c == NO_INFORMATION) {
      return 0;
    }
    return std::min<int>(c, 252);
  }

  // costliest cell a straight segment may cross here (cells near start / goal: no limit)
  int routeCost(int x, int y) const {return relaxed(x, y) ? 0 : cellCost(x, y);}

  // straight line (Bresenham): no blocked cell, no cell costlier than limit (except near ends)
  bool lineOk(int x0, int y0, int x1, int y1, int limit) const
  {
    int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
    const int stx = x0 < x1 ? 1 : -1, sty = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
      if (blocked(x0, y0)) {
        return false;
      }
      if (!relaxed(x0, y0) && cellCost(x0, y0) > limit) {
        return false;
      }
      if (x0 == x1 && y0 == y1) {
        return true;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x0 += stx;
      }
      if (e2 <= dx) {
        err += dx;
        y0 += sty;
      }
    }
  }

  // Optimistic route to the goal: floor NOT SEEN yet counts as drivable (unknown_penalty), real
  // obstacles (walls, rocks, pits: lethal cells that are not "not seen") are kept clear of by the
  // rover radius. part = its first part that is on SEEN floor, ending where the whole rover is still
  // on seen floor; (look_x, look_y) = a point ~1 m further along the route (where to look).
  bool seenPart(
    const std::function<bool()> & cancel_checker, std::vector<int> & part,
    double & look_x, double & look_y)
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr seen;
    {
      std::lock_guard<std::mutex> l(seen_mutex_);
      seen = seen_;
    }
    if (!seen || seen->info.width == 0) {
      return false;
    }
    const int n = W_ * H_;
    const double res = costmap_->getResolution();
    const double ox = costmap_->getOriginX(), oy = costmap_->getOriginY();
    const auto & si = seen->info;
    std::vector<uint8_t> unk(n, 1);
    for (int y = 0; y < H_; ++y) {
      const int j = static_cast<int>(std::floor((oy + (y + 0.5) * res - si.origin.position.y) /
        si.resolution));
      if (j < 0 || j >= static_cast<int>(si.height)) {
        continue;
      }
      for (int x = 0; x < W_; ++x) {
        const int i = static_cast<int>(std::floor((ox + (x + 0.5) * res - si.origin.position.x) /
          si.resolution));
        if (i >= 0 && i < static_cast<int>(si.width)) {
          unk[idx(x, y)] = seen->data[j * si.width + i] < 0 ? 1 : 0;
        }
      }
    }
    // distance (cells) to the nearest REAL obstacle (two-pass chamfer)
    const float INF = 1e9f, D1 = 1.0f, D2 = 1.41421356f;
    std::vector<float> dist(n, INF);
    for (int y = 0; y < H_; ++y) {
      for (int x = 0; x < W_; ++x) {
        if (!unk[idx(x, y)] && costmap_->getCost(x, y) == LETHAL_OBSTACLE) {
          dist[idx(x, y)] = 0.0f;
        }
      }
    }
    for (int y = 0; y < H_; ++y) {
      for (int x = 0; x < W_; ++x) {
        float & d = dist[idx(x, y)];
        if (x > 0) {d = std::min(d, dist[idx(x - 1, y)] + D1);}
        if (y > 0) {
          d = std::min(d, dist[idx(x, y - 1)] + D1);
          if (x > 0) {d = std::min(d, dist[idx(x - 1, y - 1)] + D2);}
          if (x + 1 < W_) {d = std::min(d, dist[idx(x + 1, y - 1)] + D2);}
        }
      }
    }
    for (int y = H_ - 1; y >= 0; --y) {
      for (int x = W_ - 1; x >= 0; --x) {
        float & d = dist[idx(x, y)];
        if (x + 1 < W_) {d = std::min(d, dist[idx(x + 1, y)] + D1);}
        if (y + 1 < H_) {
          d = std::min(d, dist[idx(x, y + 1)] + D1);
          if (x + 1 < W_) {d = std::min(d, dist[idx(x + 1, y + 1)] + D2);}
          if (x > 0) {d = std::min(d, dist[idx(x - 1, y + 1)] + D2);}
        }
      }
    }
    const double rin = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
    const float clear = static_cast<float>(rin / res) + 1.0f;     // cells, + 1 cell margin
    auto pass = [&](int x, int y) {
        const float d = dist[idx(x, y)];
        const double d2 = d2start(x, y);
        if (d2 <= body2_) {
          return true;                          // where the rover stands
        }
        if (d >= clear) {
          return true;
        }
        return d2 <= escape2_ && d > 0.0f;      // drive away from a rock next to the rover
      };
    // A* start -> goal on the optimistic grid
    const int s = idx(sx_, sy_), t = idx(gx_, gy_);
    if (!pass(gx_, gy_)) {
      return false;                             // goal on / next to a real obstacle
    }
    std::vector<float> g(n, std::numeric_limits<float>::infinity());
    std::vector<int> parent(n, -1);
    std::vector<uint8_t> closed(n, 0);
    using QE = std::pair<float, int>;
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
    auto h = [&](int x, int y) {return static_cast<float>(std::hypot(x - gx_, y - gy_));};
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const float DL[8] = {1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};
    const float scale = 2.5f * static_cast<float>(res);  // inflation-like fall-off per cell
    g[s] = 0.0f;
    open.push({h(sx_, sy_), s});
    size_t iter = 0;
    while (!open.empty()) {
      const int u = open.top().second;
      open.pop();
      if (closed[u]) {
        continue;
      }
      closed[u] = 1;
      if (u == t) {
        break;
      }
      if ((++iter & 0xFFF) == 0 && cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("planning cancelled");
      }
      const int ux = u % W_, uy = u / W_;
      for (int k = 0; k < 8; ++k) {
        const int x = ux + DX[k], y = uy + DY[k];
        if (!inside(x, y)) {
          continue;
        }
        const int v = idx(x, y);
        if (closed[v] || !pass(x, y)) {
          continue;
        }
        if (k >= 4 && (!pass(ux + DX[k], uy) || !pass(ux, uy + DY[k]))) {
          continue;
        }
        const float near = std::exp(-scale * std::max(0.0f, dist[v] - clear + 1.0f));
        const float ng = g[u] + DL[k] * (1.0f + static_cast<float>(cost_weight_) * near) *
          (unk[v] ? static_cast<float>(unknown_penalty_) : 1.0f);
        if (ng < g[v]) {
          g[v] = ng;
          parent[v] = u;
          open.push({ng + h(x, y), v});
        }
      }
    }
    if (!closed[t]) {
      return false;                             // walled in by real obstacles
    }
    std::vector<int> route;
    for (int v = t; v != -1; v = parent[v]) {
      route.push_back(v);
    }
    std::reverse(route.begin(), route.end());
    // the part on seen floor: up to the first cell the known-floor rules do not allow ...
    size_t k = 0;
    while (k < route.size() && !blocked(route[k] % W_, route[k] / W_)) {
      ++k;
    }
    // ... ending where the WHOLE rover is on seen floor (not in the inflation of unseen floor)
    size_t e = k > 0 ? k - 1 : 0;
    while (e > 0 && costmap_->getCost(route[e] % W_, route[e] / W_) >= INSCRIBED_INFLATED_OBSTACLE) {
      --e;
    }
    part.assign(route.begin(), route.begin() + e + 1);
    const size_t a = std::min(route.size() - 1, e + static_cast<size_t>(std::ceil(1.0 / res)));
    if (a > e) {
      costmap_->mapToWorld(route[a] % W_, route[a] / W_, look_x, look_y);
    }
    return true;
  }

  // A* again, to a cell known to be reachable (partial path)
  std::vector<int> astarTo(int cell, const std::function<bool()> & cancel_checker)
  {
    gx_ = cell % W_;
    gy_ = cell / W_;
    return astar(cancel_checker, nullptr);
  }

  // grid A* (8 neighbours), cells near obstacles cost more -> a route with clearance.
  // closest != nullptr and the goal not reachable: *closest = the reachable cell nearest the goal
  // where the WHOLE rover is on usable floor (not inside the inflation of an obstacle / unknown)
  std::vector<int> astar(const std::function<bool()> & cancel_checker, int * closest) const
  {
    const int n = W_ * H_, s = idx(sx_, sy_), t = idx(gx_, gy_);
    int best = s;
    float best_h = std::hypot(static_cast<float>(sx_ - gx_), static_cast<float>(sy_ - gy_));
    std::vector<float> g(n, std::numeric_limits<float>::infinity());
    std::vector<int> parent(n, -1);
    std::vector<uint8_t> closed(n, 0);
    using QE = std::pair<float, int>;
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
    auto h = [&](int x, int y) {return static_cast<float>(std::hypot(x - gx_, y - gy_));};
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const float DL[8] = {1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};
    g[s] = 0.0f;
    open.push({h(sx_, sy_), s});
    size_t iter = 0;
    while (!open.empty()) {
      const int u = open.top().second;
      open.pop();
      if (closed[u]) {
        continue;
      }
      closed[u] = 1;
      if (u == t) {
        break;
      }
      if (closest) {
        const int cx = u % W_, cy = u / W_;
        const float hu = std::hypot(static_cast<float>(cx - gx_), static_cast<float>(cy - gy_));
        if (hu < best_h - 1e-3f && costmap_->getCost(cx, cy) < INSCRIBED_INFLATED_OBSTACLE) {
          best_h = hu;
          best = u;
        }
      }
      if ((++iter & 0xFFF) == 0 && cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("planning cancelled");
      }
      const int ux = u % W_, uy = u / W_;
      for (int k = 0; k < 8; ++k) {
        const int x = ux + DX[k], y = uy + DY[k];
        if (!inside(x, y)) {
          continue;
        }
        const int v = idx(x, y);
        if (closed[v] || blocked(x, y)) {
          continue;
        }
        if (k >= 4 && (blocked(ux + DX[k], uy) || blocked(ux, uy + DY[k]))) {
          continue;                       // no squeezing diagonally between two blocked cells
        }
        const float ng = g[u] + DL[k] *
          (1.0f + static_cast<float>(cost_weight_) * cellCost(x, y) / 252.0f);
        if (ng < g[v]) {
          g[v] = ng;
          parent[v] = u;
          open.push({ng + h(x, y), v});
        }
      }
    }
    if (!closed[t]) {
      if (closest) {
        *closest = best;
      }
      return {};
    }
    std::vector<int> route;
    for (int v = t; v != -1; v = parent[v]) {
      route.push_back(v);
    }
    std::reverse(route.begin(), route.end());
    return route;
  }

  // pull the A* route tight: from each corner jump to the FARTHEST route cell that a straight
  // line reaches without passing closer to obstacles than the route itself does there
  std::vector<std::pair<int, int>> pull(const std::vector<int> & route) const
  {
    std::vector<std::pair<int, int>> out;
    const size_t n = route.size();
    auto xy = [&](int v) {return std::make_pair(v % W_, v / W_);};
    size_t i = 0;
    out.push_back(xy(route[0]));
    while (i + 1 < n) {
      const auto a = xy(route[i]);
      size_t best = i + 1;
      int rmax = 0, misses = 0;
      for (size_t j = i + 1; j < n; ++j) {
        const auto b = xy(route[j]);
        rmax = std::max(rmax, routeCost(b.first, b.second));
        if (lineOk(a.first, a.second, b.first, b.second, std::max(line_cost_, rmax))) {
          best = j;
          misses = 0;
        } else if (++misses > 40) {
          break;
        }
      }
      out.push_back(xy(route[best]));
      i = best;
    }
    return out;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("StraightLinePlanner")};
  rclcpp::Clock::SharedPtr clock_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string frame_;
  bool allow_unknown_{true};
  int line_cost_{128};
  double cost_weight_{3.0}, goal_tolerance_{0.25}, start_escape_{0.6};
  bool partial_{false};
  double end_yaw_{0.0}, last_note_{0.0}, unknown_penalty_{1.5};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr seen_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr seen_;
  std::mutex seen_mutex_;
  int W_{0}, H_{0}, sx_{0}, sy_{0}, gx_{0}, gy_{0};
  double body2_{0.0}, escape2_{0.0};
};

}  // namespace rover_planner

PLUGINLIB_EXPORT_CLASS(rover_planner::StraightLinePlanner, nav2_core::GlobalPlanner)

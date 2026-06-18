#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>
#include <queue>
#include <map>
#include <functional>
#include <memory>

using namespace std::chrono_literals;

struct State3D {
    double x, y, theta;
    State3D(double x = 0, double y = 0, double theta = 0) : x(x), y(y), theta(theta) {}
};

struct ViaPoint {
    double x, y, theta, cost;
    ViaPoint(double x = 0, double y = 0, double theta = 0, double c = 0)
        : x(x), y(y), theta(theta), cost(c) {}
};

enum DubinsPathType { LSL, LSR, RSL, RSR, LRL, RLR };

struct DubinsPath {
    DubinsPathType type;
    double t, p, q;
    double length;
    std::vector<State3D> points;
    bool valid;
    DubinsPath() : type(LSL), t(0), p(0), q(0), length(0), valid(false) {}
};

class RobotPlanner : public rclcpp::Node {
public:
    RobotPlanner() : Node("robot_planner_node") {
        // Параметры планировщика
        declare_parameter("planner_frequency", 5.0);
        declare_parameter("robot_radius", 0.25);
        declare_parameter("safety_margin", 0.4);
        declare_parameter("turning_radius", 1.2);  // Увеличен для стабильности
        declare_parameter("path_resolution", 0.1);
        declare_parameter("goal_tolerance", 0.3);

        // Параметры перепланирования
        declare_parameter("replan_check_interval", 1.5);
        declare_parameter("obstacle_check_ahead", 1.5);

        // Параметры управления
        declare_parameter("max_linear_speed", 0.2);
        declare_parameter("max_angular_speed", 0.8);
        declare_parameter("control_rate", 20.0);

        // Параметры управления
        declare_parameter("angle_gain", 0.5);
        declare_parameter("linear_gain", 0.5);
        declare_parameter("obstacle_avoid_distance", 0.5);

        // Параметры A*
        declare_parameter("use_astar_fallback", true);
        declare_parameter("astar_resolution_factor", 1.0);

        // Временный параметр для отладки
        declare_parameter("ignore_collisions", false);

        planner_frequency_ = get_parameter("planner_frequency").as_double();
        robot_radius_ = get_parameter("robot_radius").as_double();
        safety_margin_ = get_parameter("safety_margin").as_double();
        turning_radius_ = get_parameter("turning_radius").as_double();
        path_resolution_ = get_parameter("path_resolution").as_double();
        goal_tolerance_ = get_parameter("goal_tolerance").as_double();

        replan_check_interval_ = get_parameter("replan_check_interval").as_double();
        obstacle_check_ahead_ = get_parameter("obstacle_check_ahead").as_double();

        max_linear_speed_ = get_parameter("max_linear_speed").as_double();
        max_angular_speed_ = get_parameter("max_angular_speed").as_double();
        double control_rate = get_parameter("control_rate").as_double();

        angle_gain_ = get_parameter("angle_gain").as_double();
        linear_gain_ = get_parameter("linear_gain").as_double();
        obstacle_avoid_distance_ = get_parameter("obstacle_avoid_distance").as_double();

        use_astar_fallback_ = get_parameter("use_astar_fallback").as_bool();
        astar_res_factor_ = get_parameter("astar_resolution_factor").as_double();
        ignore_collisions_ = get_parameter("ignore_collisions").as_bool();

        // Подписчики и издатели
        costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/local_costmap", 10,
            std::bind(&RobotPlanner::costmapCallback, this, std::placeholders::_1));

        robot_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/base_link_pose_world", 10,
            std::bind(&RobotPlanner::robotPoseCallback, this, std::placeholders::_1));

        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            std::bind(&RobotPlanner::goalCallback, this, std::placeholders::_1));

        path_pub_ = create_publisher<nav_msgs::msg::Path>("/path", 10);
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        goal_reached_pub_ = create_publisher<std_msgs::msg::Bool>("/goal_reached", 10);

        planner_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / planner_frequency_),
            std::bind(&RobotPlanner::planIfNeeded, this));

        control_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_rate),
            std::bind(&RobotPlanner::controlLoop, this));

        RCLCPP_INFO(this->get_logger(),
                    "RobotPlanner started. turning_radius=%.2f, max_linear=%.2f, max_angular=%.2f",
                    turning_radius_, max_linear_speed_, max_angular_speed_);
        RCLCPP_INFO(this->get_logger(), "IGNORE COLLISIONS: %s", ignore_collisions_ ? "ON" : "OFF");
    }

private:
    // ============ CALLBACKS ============

    void robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        current_pose_ = msg->pose;
        current_x_ = current_pose_.position.x;
        current_y_ = current_pose_.position.y;

        tf2::Quaternion q(
            current_pose_.orientation.x, current_pose_.orientation.y,
            current_pose_.orientation.z, current_pose_.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, current_yaw_);
        has_pose_ = true;
    }

    void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        costmap_ = *msg;
        has_costmap_ = true;
        RCLCPP_DEBUG(this->get_logger(), "Costmap received, size: %dx%d",
                     costmap_.info.width, costmap_.info.height);
    }

    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        if (msg->header.frame_id != "world") {
            RCLCPP_WARN(this->get_logger(), "Goal frame_id is '%s', expected 'world'",
                        msg->header.frame_id.c_str());
        }
        goal_pose_ = msg->pose;
        goal_x_ = goal_pose_.position.x;
        goal_y_ = goal_pose_.position.y;

        tf2::Quaternion q(
            goal_pose_.orientation.x, goal_pose_.orientation.y,
            goal_pose_.orientation.z, goal_pose_.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, goal_yaw_);

        has_goal_ = true;
        need_replan_ = true;
        last_replan_time_ = now();
        goal_reached_ = false;

        RCLCPP_INFO(this->get_logger(), "New goal: (%.2f, %.2f, yaw=%.2f)", goal_x_, goal_y_, goal_yaw_);
    }

    // ============ ПРОВЕРКА СТОЛКНОВЕНИЙ ============

    bool isCollisionFree(double x, double y) {
        // Временное отключение проверки для диагностики
        if (ignore_collisions_) return true;

        if (!has_costmap_) return true;

        int mx, my;
        if (!worldToMap(x, y, mx, my)) return false;

        int idx = my * costmap_.info.width + mx;
        if (idx < 0 || idx >= (int)costmap_.data.size()) return false;
        if (costmap_.data[idx] >= 70) return false;

        int check_cells = std::ceil((robot_radius_ + safety_margin_) / costmap_.info.resolution);
        for (int dx = -check_cells; dx <= check_cells; dx++) {
            for (int dy = -check_cells; dy <= check_cells; dy++) {
                if (dx*dx + dy*dy > check_cells*check_cells) continue;
                int nx = mx + dx, ny = my + dy;
                if (nx < 0 || nx >= (int)costmap_.info.width ||
                    ny < 0 || ny >= (int)costmap_.info.height) continue;
                int nidx = ny * costmap_.info.width + nx;
                if (nidx >= 0 && nidx < (int)costmap_.data.size() &&
                    costmap_.data[nidx] >= 70) {
                    return false;
                }
            }
        }
        return true;
    }

    // ============ ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ ============

    double normalizeAngle(double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }

    double mod2pi(double angle) {
        while (angle < 0) angle += 2 * M_PI;
        while (angle >= 2 * M_PI) angle -= 2 * M_PI;
        return angle;
    }

    bool worldToMap(double wx, double wy, int& mx, int& my) {
        if (!has_costmap_) return false;
        mx = static_cast<int>((wx - costmap_.info.origin.position.x) / costmap_.info.resolution);
        my = static_cast<int>((wy - costmap_.info.origin.position.y) / costmap_.info.resolution);
        return mx >= 0 && mx < (int)costmap_.info.width &&
               my >= 0 && my < (int)costmap_.info.height;
    }

    // ============ ФОРМУЛЫ КРИВЫХ ДУБИНСА ============

    DubinsPath dubinsLSL(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = LSL;
        double tmp0 = d + std::sin(alpha) - std::sin(beta);
        double p_sq = 2 + d*d - 2*std::cos(alpha - beta) + 2*d*(std::sin(alpha) - std::sin(beta));
        if (p_sq < 0) return path;
        path.p = std::sqrt(p_sq);
        double tmp1 = std::atan2(std::cos(beta) - std::cos(alpha), tmp0);
        path.t = mod2pi(-alpha + tmp1);
        path.q = mod2pi(beta - tmp1);
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    DubinsPath dubinsLSR(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = LSR;
        double p_sq = -2 + d*d + 2*std::cos(alpha - beta) + 2*d*(std::sin(alpha) + std::sin(beta));
        if (p_sq < 0) return path;
        path.p = std::sqrt(p_sq);
        double tmp0 = std::atan2(-std::cos(alpha) - std::cos(beta), d + std::sin(alpha) + std::sin(beta))
                      - std::atan2(-2.0, path.p);
        path.t = mod2pi(-alpha + tmp0);
        path.q = mod2pi(-mod2pi(beta) + tmp0);
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    DubinsPath dubinsRSL(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = RSL;
        double p_sq = -2 + d*d + 2*std::cos(alpha - beta) - 2*d*(std::sin(alpha) + std::sin(beta));
        if (p_sq < 0) return path;
        path.p = std::sqrt(p_sq);
        double tmp0 = std::atan2(std::cos(alpha) + std::cos(beta), d - std::sin(alpha) - std::sin(beta))
                      - std::atan2(2.0, path.p);
        path.t = mod2pi(alpha - tmp0);
        path.q = mod2pi(beta - tmp0);
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    DubinsPath dubinsRSR(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = RSR;
        double tmp0 = d - std::sin(alpha) + std::sin(beta);
        double p_sq = 2 + d*d - 2*std::cos(alpha - beta) + 2*d*(std::sin(beta) - std::sin(alpha));
        if (p_sq < 0) return path;
        path.p = std::sqrt(p_sq);
        double tmp1 = std::atan2(std::cos(alpha) - std::cos(beta), tmp0);
        path.t = mod2pi(alpha - tmp1);
        path.q = mod2pi(-beta + tmp1);
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    DubinsPath dubinsLRL(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = LRL;
        double tmp0 = (6.0 - d*d + 2*std::cos(alpha - beta) + 2*d*(std::sin(alpha) - std::sin(beta))) / 8.0;
        if (std::abs(tmp0) > 1.0) return path;
        path.p = mod2pi(2*M_PI - std::acos(tmp0));
        double tmp1 = std::atan2(std::cos(alpha) - std::cos(beta), d - std::sin(alpha) + std::sin(beta));
        path.t = mod2pi(alpha - tmp1 + path.p/2.0);
        path.q = mod2pi(alpha - beta - path.t + mod2pi(path.p));
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    DubinsPath dubinsRLR(double alpha, double beta, double d) {
        DubinsPath path;
        path.type = RLR;
        double tmp0 = (6.0 - d*d + 2*std::cos(alpha - beta) - 2*d*(std::sin(alpha) - std::sin(beta))) / 8.0;
        if (std::abs(tmp0) > 1.0) return path;
        path.p = mod2pi(2*M_PI - std::acos(tmp0));
        double tmp1 = std::atan2(std::cos(alpha) - std::cos(beta), d + std::sin(alpha) - std::sin(beta));
        path.t = mod2pi(-alpha - tmp1 + path.p/2.0);
        path.q = mod2pi(beta - alpha - path.t + mod2pi(path.p));
        path.length = path.t + path.p + path.q;
        path.valid = true;
        return path;
    }

    std::vector<State3D> generateDubinsPoints(const State3D& start, const DubinsPath& path) {
        std::vector<State3D> points;
        State3D current = start;

        int signs[6][3] = {
            {1, 0, 1}, {1, 0, -1}, {-1, 0, 1}, {-1, 0, -1}, {1, -1, 1}, {-1, 1, -1}
        };

        int* sign = signs[path.type];
        double lengths[3] = {path.t, path.p, path.q};

        for (int seg = 0; seg < 3; seg++) {
            double L = lengths[seg];
            if (L < 1e-6) continue;

            if (sign[seg] == 0) {
                int steps = std::max(1, (int)(L / path_resolution_));
                for (int i = 0; i <= steps; i++) {
                    double t = (double)i / steps;
                    State3D s;
                    s.x = current.x + t * L * std::cos(current.theta);
                    s.y = current.y + t * L * std::sin(current.theta);
                    s.theta = current.theta;
                    points.push_back(s);
                }
                current.x += L * std::cos(current.theta);
                current.y += L * std::sin(current.theta);
            } else {
                double direction = sign[seg];
                double radius = turning_radius_;
                double phi = L / radius;

                double cx = current.x - direction * radius * std::sin(current.theta);
                double cy = current.y + direction * radius * std::cos(current.theta);

                int steps = std::max(5, (int)(std::abs(phi) * radius / path_resolution_));
                for (int i = 0; i <= steps; i++) {
                    double t = (double)i / steps;
                    double angle = current.theta + direction * t * phi;
                    State3D s;
                    s.x = cx + direction * radius * std::sin(angle);
                    s.y = cy - direction * radius * std::cos(angle);
                    s.theta = normalizeAngle(angle);
                    points.push_back(s);
                }
                current.x = cx + direction * radius * std::sin(current.theta + direction * phi);
                current.y = cy - direction * radius * std::cos(current.theta + direction * phi);
                current.theta = normalizeAngle(current.theta + direction * phi);
            }
        }

        std::vector<State3D> unique_points;
        for (size_t i = 0; i < points.size(); i++) {
            if (i == 0 || std::hypot(points[i].x - points[i-1].x, points[i].y - points[i-1].y) > 0.01) {
                unique_points.push_back(points[i]);
            }
        }
        return unique_points;
    }

    DubinsPath dubinsShortestPath(const State3D& start, const State3D& goal) {
        double dx = goal.x - start.x;
        double dy = goal.y - start.y;
        double D = std::hypot(dx, dy);

        // Если расстояние очень маленькое, возвращаем прямой путь
        if (D < 0.01) {
            DubinsPath direct;
            direct.valid = true;
            direct.length = 0;
            direct.points = {start, goal};
            return direct;
        }

        double d = D / turning_radius_;
        double th = std::atan2(dy, dx);
        double alpha = mod2pi(start.theta - th);
        double beta = mod2pi(goal.theta - th);

        std::vector<std::function<DubinsPath(double, double, double)>> functions = {
            [this](double a, double b, double d) { return dubinsLSL(a, b, d); },
            [this](double a, double b, double d) { return dubinsLSR(a, b, d); },
            [this](double a, double b, double d) { return dubinsRSL(a, b, d); },
            [this](double a, double b, double d) { return dubinsRSR(a, b, d); },
            [this](double a, double b, double d) { return dubinsLRL(a, b, d); },
            [this](double a, double b, double d) { return dubinsRLR(a, b, d); }
        };

        DubinsPath best;
        best.length = std::numeric_limits<double>::max();

        for (auto& func : functions) {
            DubinsPath path = func(alpha, beta, d);
            if (path.valid && path.length < best.length) {
                best = path;
            }
        }

        if (best.valid) {
            best.t *= turning_radius_;
            best.p *= turning_radius_;
            best.q *= turning_radius_;
            best.length *= turning_radius_;
            best.points = generateDubinsPoints(start, best);
        }
        return best;
    }

    // ============ ГЕНЕРАЦИЯ ОПОРНЫХ ТОЧЕК ============

    std::vector<ViaPoint> generateViaPoints(const State3D& start, const State3D& goal) {
        std::vector<ViaPoint> via_points;
        double dx = goal.x - start.x;
        double dy = goal.y - start.y;
        double dist = std::hypot(dx, dy);
        double base_angle = std::atan2(dy, dx);

        std::vector<double> offsets = {1.0, 1.5, 2.0, 2.5};
        std::vector<double> side_angles = {M_PI/3, -M_PI/3, M_PI/4, -M_PI/4};

        for (double offset : offsets) {
            for (double angle_off : side_angles) {
                double angle = base_angle + angle_off;
                double mid_x = (start.x + goal.x) / 2.0 + offset * std::cos(angle);
                double mid_y = (start.y + goal.y) / 2.0 + offset * std::sin(angle);
                if (isCollisionFree(mid_x, mid_y)) {
                    via_points.emplace_back(mid_x, mid_y, base_angle, offset + std::abs(angle_off));
                }
            }
        }

        std::sort(via_points.begin(), via_points.end(),
                  [](const ViaPoint& a, const ViaPoint& b) { return a.cost < b.cost; });

        if (via_points.size() > 20) via_points.resize(20);

        return via_points;
    }

    bool isPathFree(const std::vector<State3D>& path) {
        if (ignore_collisions_) return true;

        for (size_t i = 0; i < path.size(); i += 2) {
            if (!isCollisionFree(path[i].x, path[i].y)) return false;
        }
        return true;
    }

    // ============ ПЛАНИРОВАНИЕ ПУТИ ============

    void planIfNeeded() {
        if (!has_pose_ || !has_goal_) return;

        if (need_replan_) {
            planPath();
            need_replan_ = false;
        }
    }

    void planPath() {
        State3D start(current_x_, current_y_, current_yaw_);
        State3D goal(goal_x_, goal_y_, goal_yaw_);
        double dist = std::hypot(goal.x - start.x, goal.y - start.y);

        RCLCPP_INFO(this->get_logger(), "=== PLANNING ===");
        RCLCPP_INFO(this->get_logger(), "Start: (%.2f, %.2f, %.2f), Goal: (%.2f, %.2f, %.2f)",
                    start.x, start.y, start.theta, goal.x, goal.y, goal.theta);

        if (dist < goal_tolerance_) {
            RCLCPP_INFO(this->get_logger(), "Already at goal");
            return;
        }

        // Прямой путь Дубинса
        DubinsPath direct_path = dubinsShortestPath(start, goal);
        RCLCPP_INFO(this->get_logger(), "Direct Dubins: valid=%d, points=%zu",
                    direct_path.valid, direct_path.points.size());

        if (direct_path.valid && !direct_path.points.empty() && isPathFree(direct_path.points)) {
            RCLCPP_INFO(this->get_logger(), "Using direct Dubins path");
            publishPath(direct_path.points);
            return;
        }

        // Путь через опорные точки
        RCLCPP_INFO(this->get_logger(), "Trying via points...");
        std::vector<ViaPoint> via_points = generateViaPoints(start, goal);
        RCLCPP_INFO(this->get_logger(), "Generated %zu via points", via_points.size());

        for (const auto& via : via_points) {
            State3D via_state(via.x, via.y, via.theta);
            DubinsPath path1 = dubinsShortestPath(start, via_state);
            DubinsPath path2 = dubinsShortestPath(via_state, goal);

            if (path1.valid && path2.valid && !path1.points.empty() && !path2.points.empty()) {
                std::vector<State3D> combined = path1.points;
                combined.insert(combined.end(), path2.points.begin() + 1, path2.points.end());
                if (isPathFree(combined)) {
                    RCLCPP_INFO(this->get_logger(), "Using via point at (%.2f, %.2f)", via.x, via.y);
                    publishPath(combined);
                    return;
                }
            }
        }

        // Fallback: прямая линия
        RCLCPP_WARN(this->get_logger(), "Using direct line fallback");
        std::vector<State3D> direct_line;
        int steps = std::max(20, (int)(dist / path_resolution_));
        for (int i = 0; i <= steps; i++) {
            double t = (double)i / steps;
            State3D s;
            s.x = start.x + t * (goal.x - start.x);
            s.y = start.y + t * (goal.y - start.y);
            s.theta = normalizeAngle(start.theta + t * normalizeAngle(goal.theta - start.theta));
            direct_line.push_back(s);
        }
        publishPath(direct_line);
    }

    // ============ ПУБЛИКАЦИЯ ПУТИ ============

    void publishPath(const std::vector<State3D>& path) {
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = "world";
        path_msg.header.stamp = now();

        for (const auto& s : path) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path_msg.header;
            pose.pose.position.x = s.x;
            pose.pose.position.y = s.y;
            tf2::Quaternion q;
            q.setRPY(0, 0, s.theta);
            pose.pose.orientation = tf2::toMsg(q);
            path_msg.poses.push_back(pose);
        }

        path_pub_->publish(path_msg);
        current_path_ = path_msg;
        RCLCPP_INFO(this->get_logger(), "Published path with %zu points", path.size());
    }

    // ============ УПРОЩЕННОЕ УПРАВЛЕНИЕ ============

    void controlLoop() {
        if (!has_pose_ || !has_goal_) return;

        double dx = goal_x_ - current_x_;
        double dy = goal_y_ - current_y_;
        double distance = std::hypot(dx, dy);

        static int counter = 0;
        if (counter++ % 50 == 0) {
            RCLCPP_INFO(this->get_logger(), "dist=%.2f, pos=(%.2f,%.2f), yaw=%.2f",
                        distance, current_x_, current_y_, current_yaw_);
        }

        // Проверка достижения цели
        if (distance < goal_tolerance_) {
            if (!goal_reached_) {
                RCLCPP_INFO(this->get_logger(), "🎯 GOAL REACHED!");
                goal_reached_ = true;
                cmd_vel_pub_->publish(geometry_msgs::msg::Twist());

                auto msg = std_msgs::msg::Bool();
                msg.data = true;
                goal_reached_pub_->publish(msg);
            }
            return;
        }

        if (goal_reached_) goal_reached_ = false;

        // ========== ПРОСТОЕ УПРАВЛЕНИЕ ==========
        double angle_to_target = std::atan2(dy, dx);
        double angle_diff = normalizeAngle(angle_to_target - current_yaw_);

        double linear = 0.0;
        double angular = 0.0;

        // Если угол большой - поворачиваем на месте
        if (std::abs(angle_diff) > 0.3) {
            linear = 0.0;
            angular = std::clamp(angle_diff * 0.6, -0.5, 0.5);
        }
        // Иначе едем вперед с небольшой коррекцией
        else {
            linear = std::clamp(distance * 0.3, 0.08, max_linear_speed_);
            angular = angle_diff * 0.4;
        }

        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = linear;
        cmd.angular.z = angular;
        cmd_vel_pub_->publish(cmd);
    }

    // ============ ЧЛЕНЫ КЛАССА ============

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_reached_pub_;
    rclcpp::TimerBase::SharedPtr planner_timer_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    nav_msgs::msg::OccupancyGrid costmap_;
    nav_msgs::msg::Path current_path_;
    geometry_msgs::msg::Pose current_pose_, goal_pose_;
    double current_x_ = 0, current_y_ = 0, current_yaw_ = 0;
    double goal_x_ = 0, goal_y_ = 0, goal_yaw_ = 0;
    bool has_costmap_ = false, has_pose_ = false, has_goal_ = false;
    bool need_replan_ = true;
    bool goal_reached_ = false;

    double planner_frequency_, robot_radius_, safety_margin_;
    double turning_radius_, path_resolution_, goal_tolerance_;
    double replan_check_interval_, obstacle_check_ahead_;
    double max_linear_speed_, max_angular_speed_;
    double angle_gain_, linear_gain_, obstacle_avoid_distance_;
    rclcpp::Time last_replan_time_;
    bool use_astar_fallback_;
    double astar_res_factor_;
    bool ignore_collisions_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotPlanner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

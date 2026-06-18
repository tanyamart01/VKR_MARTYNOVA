#include <cmath>
#include <memory>
#include <vector>
#include <algorithm>
#include <limits>
#include <string>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

class FrontierExplorer : public rclcpp::Node {
public:
    FrontierExplorer()
        : Node("room_explorer_node")
    {
        declare_parameter("approach_distance", 0.5);
        declare_parameter("marker_reached_tolerance", 0.6);
        declare_parameter("goal_tolerance", 0.2);
        declare_parameter("target_markers", 5);
        declare_parameter("search_angular_speed", 0.3);
        declare_parameter("rotation_search_duration", 15.0);
        declare_parameter("initial_rotation_duration", 12.0);

        approach_distance_ = get_parameter("approach_distance").as_double();
        marker_reached_tolerance_ = get_parameter("marker_reached_tolerance").as_double();
        goal_tolerance_ = get_parameter("goal_tolerance").as_double();
        target_markers_count_ = get_parameter("target_markers").as_int();
        search_angular_speed_ = get_parameter("search_angular_speed").as_double();
        rotation_search_duration_ = get_parameter("rotation_search_duration").as_double();
        initial_rotation_duration_ = get_parameter("initial_rotation_duration").as_double();

        robot_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/base_link_pose_world", 10,
            std::bind(&FrontierExplorer::robotPoseCallback, this, std::placeholders::_1));

        costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/local_costmap", 10,
            std::bind(&FrontierExplorer::costmap_callback, this, std::placeholders::_1));

        rclcpp::QoS qos(rclcpp::KeepLast(10));
        qos.reliable();
        qos.transient_local();
        tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf_static", qos,
            std::bind(&FrontierExplorer::tf_static_callback, this, std::placeholders::_1));

        goal_received_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/goal_reached", 10,
            std::bind(&FrontierExplorer::goalReachedCallback, this, std::placeholders::_1));

        goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        marker_reached_pub_ = create_publisher<std_msgs::msg::String>("/marker_reached", 10);

        // ОСНОВНОЙ ТАЙМЕР - реже для стабильности
        timer_ = create_wall_timer(200ms, std::bind(&FrontierExplorer::control_loop, this));

        // ТАЙМЕР ВРАЩЕНИЯ - реже, чтобы не было дрожания
        rotation_timer_ = create_wall_timer(100ms, std::bind(&FrontierExplorer::rotationLoop, this));

        initial_rotation_timer_ = create_wall_timer(1s, std::bind(&FrontierExplorer::startInitialRotation, this));

        RCLCPP_INFO(this->get_logger(), "RoomExplorer started. Target markers: %d", target_markers_count_);
        RCLCPP_INFO(this->get_logger(), "Search angular speed: %.2f rad/s, rotation duration: %.1f s",
                    search_angular_speed_, rotation_search_duration_);
    }

private:
    void robotPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        robot_pose_world_ = msg->pose;
        robot_pose_world_.position.z = 0.0;
        has_robot_pose_ = true;

        tf2::Quaternion q(
            robot_pose_world_.orientation.x,
            robot_pose_world_.orientation.y,
            robot_pose_world_.orientation.z,
            robot_pose_world_.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, current_yaw_);
    }

    void costmap_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        costmap_ = msg;
        has_costmap_ = true;
    }

    void tf_static_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto& transform : msg->transforms) {
            if (transform.child_frame_id.find("marker_") != 0) continue;

            geometry_msgs::msg::Point p;
            p.x = transform.transform.translation.x;
            p.y = transform.transform.translation.y;
            p.z = 0.0;
            std::string id = transform.child_frame_id;

            if (known_markers_.find(id) == known_markers_.end()) {
                known_markers_[id] = {p, false};
                RCLCPP_INFO(this->get_logger(),
                            ">>> DISCOVERED MARKER: %s at (%.2f, %.2f) <<<",
                            id.c_str(), p.x, p.y);

                // Если нашли новый маркер во время поиска - останавливаем поиск
                if (is_rotating_) {
                    RCLCPP_INFO(this->get_logger(), "New marker found! Stopping rotation.");
                    stopRotation();
                }
            }
        }
    }

    void goalReachedCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg->data) return;
        if (!waiting_for_goal_confirmation_) return;

        RCLCPP_INFO(this->get_logger(), "🎯 Planner confirmed goal reached for marker %s!", current_marker_id_.c_str());

        waiting_for_goal_confirmation_ = false;

        markCurrentMarkerAsVisited();

        has_goal_ = false;
        goal_sent_ = false;
        current_marker_id_.clear();

        int visited = countVisitedMarkers();
        int total = known_markers_.size();

        if (visited < total) {
            RCLCPP_INFO(this->get_logger(), "Moving to next unvisited marker...");
            selectBestMarker();
        } else if (visited == total && total < target_markers_count_) {
            RCLCPP_INFO(this->get_logger(), "All known markers visited. Starting rotation search.");
            startRotationSearch();
        }
    }

    geometry_msgs::msg::Point computeApproachPoint(const geometry_msgs::msg::Point& marker_pos) {
        geometry_msgs::msg::Point approach = marker_pos;
        if (!has_robot_pose_) return approach;

        double dx = robot_pose_world_.position.x - marker_pos.x;
        double dy = robot_pose_world_.position.y - marker_pos.y;
        double dist_to_robot = std::hypot(dx, dy);
        if (dist_to_robot < 1e-6) return approach;

        double unit_x = dx / dist_to_robot;
        double unit_y = dy / dist_to_robot;

        double test_x = marker_pos.x + unit_x * approach_distance_;
        double test_y = marker_pos.y + unit_y * approach_distance_;

        if (isCollisionFree(test_x, test_y)) {
            approach.x = test_x;
            approach.y = test_y;
            return approach;
        }

        for (double d = approach_distance_ - 0.1; d > 0.1; d -= 0.1) {
            test_x = marker_pos.x + unit_x * d;
            test_y = marker_pos.y + unit_y * d;
            if (isCollisionFree(test_x, test_y)) {
                approach.x = test_x;
                approach.y = test_y;
                RCLCPP_WARN(this->get_logger(), "Obstacle near approach point, moved to %.2f m", d);
                return approach;
            }
        }

        std::vector<double> angles = {M_PI/4, -M_PI/4, M_PI/3, -M_PI/3, M_PI/2, -M_PI/2};
        for (double angle_off : angles) {
            double dir_x = std::cos(angle_off);
            double dir_y = std::sin(angle_off);
            test_x = marker_pos.x + (dir_x * approach_distance_);
            test_y = marker_pos.y + (dir_y * approach_distance_);
            if (isCollisionFree(test_x, test_y)) {
                approach.x = test_x;
                approach.y = test_y;
                RCLCPP_WARN(this->get_logger(), "Direct approach blocked, using side approach");
                return approach;
            }
        }

        RCLCPP_WARN(this->get_logger(), "Cannot find free approach point near marker, using marker itself");
        return marker_pos;
    }

    bool isCollisionFree(double x, double y) {
        if (!has_costmap_ || !costmap_) return true;
        const auto &info = costmap_->info;
        int mx = (int)((x - info.origin.position.x) / info.resolution);
        int my = (int)((y - info.origin.position.y) / info.resolution);
        if (mx < 0 || mx >= (int)info.width || my < 0 || my >= (int)info.height) return false;
        int idx = my * info.width + mx;
        if (idx < 0 || idx >= (int)costmap_->data.size()) return false;
        return costmap_->data[idx] < 80;
    }

    void selectBestMarker() {
        if (!has_robot_pose_) return;

        std::string best_id;
        double best_dist = 1e9;

        for (const auto& [id, info] : known_markers_) {
            if (info.visited) continue;
            double dx = info.position.x - robot_pose_world_.position.x;
            double dy = info.position.y - robot_pose_world_.position.y;
            double dist = std::hypot(dx, dy);
            if (dist < best_dist) {
                best_dist = dist;
                best_id = id;
            }
        }

        if (!best_id.empty()) {
            geometry_msgs::msg::Point approach = computeApproachPoint(known_markers_.at(best_id).position);
            geometry_msgs::msg::PoseStamped goal;
            goal.header.frame_id = "world";
            goal.header.stamp = now();
            goal.pose.position = approach;
            goal.pose.orientation.w = 1.0;

            current_goal_ = goal;
            current_marker_id_ = best_id;
            has_goal_ = true;
            goal_sent_ = false;
            waiting_for_goal_confirmation_ = false;

            RCLCPP_INFO(this->get_logger(),
                        "🎯 GOAL: marker %s at (%.2f, %.2f), approach (%.2f, %.2f) 🎯",
                        best_id.c_str(),
                        known_markers_.at(best_id).position.x, known_markers_.at(best_id).position.y,
                        approach.x, approach.y);
        }
    }

    void send_goal(const geometry_msgs::msg::PoseStamped &goal) {
        goal_pub_->publish(goal);
        goal_sent_ = true;
        goal_start_time_ = now();
        waiting_for_goal_confirmation_ = true;
        RCLCPP_INFO(this->get_logger(), "Goal sent to planner, waiting for confirmation...");
    }

    void markCurrentMarkerAsVisited() {
        if (current_marker_id_.empty()) return;
        auto it = known_markers_.find(current_marker_id_);
        if (it != known_markers_.end() && !it->second.visited) {
            it->second.visited = true;
            size_t visited = countVisitedMarkers();
            RCLCPP_INFO(this->get_logger(), "✅ MARKER %s VISITED! (%zu/%zu) ✅",
                        current_marker_id_.c_str(), visited, known_markers_.size());

            std_msgs::msg::String msg;
            msg.data = current_marker_id_;
            marker_reached_pub_->publish(msg);
        }
    }

    // ============== ФУНКЦИИ ВРАЩЕНИЯ ==============

    void startRotation(double duration, const std::string& reason) {
        if (is_rotating_) return;

        is_rotating_ = true;
        rotation_start_time_ = now().seconds();
        rotation_start_yaw_ = current_yaw_;
        rotation_duration_ = duration;
        rotation_reason_ = reason;

        RCLCPP_INFO(this->get_logger(), "🔄 Starting rotation: %s (%.1f sec)", reason.c_str(), duration);
    }

    void stopRotation() {
        if (!is_rotating_) return;

        is_rotating_ = false;

        geometry_msgs::msg::Twist stop_cmd;
        stop_cmd.linear.x = 0.0;
        stop_cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(stop_cmd);

        RCLCPP_INFO(this->get_logger(), "Rotation stopped: %s", rotation_reason_.c_str());

        // После остановки вращения выбираем следующий маркер
        if (rotation_reason_ == "initial") {
            has_initial_rotation_completed_ = true;
            if (!known_markers_.empty()) {
                selectBestMarker();
            }
        } else if (rotation_reason_ == "search" || rotation_reason_ == "global") {
            if (!known_markers_.empty()) {
                selectBestMarker();
            }
        }
    }

    void rotationLoop() {
        if (!has_robot_pose_) return;
        if (!is_rotating_) return;

        double elapsed = now().seconds() - rotation_start_time_;

        // Проверяем, сделали ли полный оборот
        double rotated = std::fabs(current_yaw_ - rotation_start_yaw_);
        if (rotated > M_PI) {
            rotated = 2 * M_PI - rotated;
        }
        bool full_rotation_completed = (rotated >= 2 * M_PI - 0.1);

        // Останавливаемся по таймауту или по полному обороту
        if (elapsed >= rotation_duration_ || full_rotation_completed) {
            if (full_rotation_completed) {
                RCLCPP_INFO(this->get_logger(), "Full rotation completed (%.1f rad, elapsed=%.1fs)", rotated, elapsed);
            } else {
                RCLCPP_INFO(this->get_logger(), "Rotation timeout (elapsed=%.1fs)", elapsed);
            }
            stopRotation();
            return;
        }

        // Плавное вращение с постоянной скоростью
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = 0.0;
        cmd.angular.z = search_angular_speed_;
        cmd_vel_pub_->publish(cmd);
    }

    void startInitialRotation() {
        if (has_initial_rotation_completed_) return;
        if (is_rotating_) return;

        startRotation(initial_rotation_duration_, "initial");
    }

    void startRotationSearch() {
        if (is_rotating_) return;
        if (search_active_) return;

        startRotation(rotation_search_duration_, "search");
    }

    void startGlobalSearch() {
        if (is_rotating_) return;

        startRotation(rotation_search_duration_, "global");
    }

    void control_loop() {
        if (!has_robot_pose_) return;

        // Если вращаемся - ничего не делаем
        if (is_rotating_) return;

        if (!has_goal_ && !known_markers_.empty()) {
            bool has_unvisited = false;
            for (const auto& [id, info] : known_markers_)
                if (!info.visited) { has_unvisited = true; break; }

            if (has_unvisited) {
                selectBestMarker();
            } else if (known_markers_.size() < target_markers_count_) {
                startRotationSearch();
            }
            return;
        }

        if (has_goal_ && !goal_sent_) {
            send_goal(current_goal_);
            return;
        }

        if (has_goal_ && goal_sent_ && waiting_for_goal_confirmation_) {
            double elapsed = (now() - goal_start_time_).seconds();
            if (elapsed > goal_timeout_) {
                RCLCPP_WARN(this->get_logger(), "⏰ GOAL TIMEOUT for marker %s, retrying...", current_marker_id_.c_str());
                waiting_for_goal_confirmation_ = false;
                has_goal_ = false;
                goal_sent_ = false;
                selectBestMarker();
            }
        }

        // Проверка необходимости глобального поиска
        int visited_count = countVisitedMarkers();
        int total_known = known_markers_.size();

        if (!has_goal_ && !is_rotating_ && visited_count == total_known && total_known < target_markers_count_) {
            startGlobalSearch();
        }
    }

    size_t countVisitedMarkers() const {
        size_t cnt = 0;
        for (const auto& [id, info] : known_markers_) if (info.visited) cnt++;
        return cnt;
    }

    // Члены класса
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_received_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr marker_reached_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr rotation_timer_;
    rclcpp::TimerBase::SharedPtr initial_rotation_timer_;

    geometry_msgs::msg::Pose robot_pose_world_;
    double current_yaw_ = 0.0;
    bool has_robot_pose_ = false;
    bool has_costmap_ = false;
    nav_msgs::msg::OccupancyGrid::SharedPtr costmap_;

    struct MarkerInfo {
        geometry_msgs::msg::Point position;
        bool visited;
    };
    std::map<std::string, MarkerInfo> known_markers_;

    geometry_msgs::msg::PoseStamped current_goal_;
    std::string current_marker_id_;
    bool has_goal_ = false;
    bool goal_sent_ = false;
    bool waiting_for_goal_confirmation_ = false;
    rclcpp::Time goal_start_time_;

    // Единая система вращения
    bool is_rotating_ = false;
    double rotation_start_time_ = 0.0;
    double rotation_start_yaw_ = 0.0;
    double rotation_duration_ = 0.0;
    std::string rotation_reason_ = "";

    bool search_active_ = false;  // Для совместимости

    bool has_initial_rotation_completed_ = false;

    int target_markers_count_ = 5;
    double goal_tolerance_ = 0.2;
    double marker_reached_tolerance_ = 0.6;
    double approach_distance_ = 0.5;
    double goal_timeout_ = 60.0;
    double search_angular_speed_ = 0.3;
    double rotation_search_duration_ = 15.0;
    double initial_rotation_duration_ = 12.0;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FrontierExplorer>());
    rclcpp::shutdown();
    return 0;
}

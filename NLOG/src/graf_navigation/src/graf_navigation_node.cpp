#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <vector>
#include <queue>
#include <map>
#include <string>
#include <cmath>
#include <memory>
#include <limits>

using namespace std::chrono_literals;
using json = nlohmann::json;

class MarkerNavigator : public rclcpp::Node {
public:
    MarkerNavigator() : Node("marker_navigator"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_)
    {
        declare_parameter<std::string>("graph_file", "marker_graph.json");
        std::string graph_file = get_parameter("graph_file").as_string();
        loadGraph(graph_file);

        declare_parameter<double>("search_rotation_speed", 0.5);   // угловая скорость при поиске (рад/с)
        declare_parameter<double>("search_duration", 30.0);        // максимальная длительность поиска (сек)
        declare_parameter<double>("marker_reach_tolerance", 0.6);  // расстояние до маркера, считающееся достижением
        declare_parameter<double>("goal_timeout", 60.0);           // таймаут ожидания подтверждения от планировщика
        declare_parameter<double>("approach_distance", 0.5);       // дистанция подхода к маркеру

        search_rotation_speed_ = get_parameter("search_rotation_speed").as_double();
        search_duration_ = get_parameter("search_duration").as_double();
        marker_reach_tolerance_ = get_parameter("marker_reach_tolerance").as_double();
        goal_timeout_ = get_parameter("goal_timeout").as_double();
        approach_distance_ = get_parameter("approach_distance").as_double();

        // Подписчики
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/base_link_pose_world", 10,
            std::bind(&MarkerNavigator::poseCallback, this, std::placeholders::_1));

        navigate_sub_ = create_subscription<std_msgs::msg::Int32>(
            "/navigate_to_marker", 10,
            std::bind(&MarkerNavigator::navigateCallback, this, std::placeholders::_1));

        goal_reached_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/goal_reached", 10,
            std::bind(&MarkerNavigator::goalReachedCallback, this, std::placeholders::_1));

        // Издатели
        goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // Таймеры
        timer_ = create_wall_timer(100ms, std::bind(&MarkerNavigator::timerCallback, this));
        search_timer_ = create_wall_timer(50ms, std::bind(&MarkerNavigator::searchLoop, this));

        RCLCPP_INFO(this->get_logger(), "MarkerNavigator started. Graph has %zu nodes.", graph_.size());
        RCLCPP_INFO(this->get_logger(), "Approach distance = %.2f m, search speed = %.2f rad/s", approach_distance_, search_rotation_speed_);
    }

private:
    void loadGraph(const std::string& filename) {
        std::ifstream file(filename);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Cannot open graph file: %s", filename.c_str());
            rclcpp::shutdown();
            return;
        }
        json j;
        file >> j;
        if (j.contains("edges")) {
            for (auto& edge : j["edges"]) {
                if (edge.is_array() && edge.size() >= 2) {
                    std::string a = edge[0].get<std::string>();
                    std::string b = edge[1].get<std::string>();
                    graph_[a].push_back(b);
                    graph_[b].push_back(a);
                    if (edge.size() >= 3 && edge[2].is_number()) {
                        double angle = edge[2].get<double>();
                        edge_angles_[{a, b}] = angle;
                        double rev_angle = angle + M_PI;
                        if (rev_angle > M_PI) rev_angle -= 2 * M_PI;
                        edge_angles_[{b, a}] = rev_angle;
                    }
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "Loaded %zu edges with angles", edge_angles_.size());
    }

    // Нечёткая стоимость поворота (используется только при построении пути в графе)
    double fuzzyTurnCost(double angle_rad) {
        angle_rad = std::fabs(angle_rad);
        double small = std::max(0.0, std::min(1.0, (0.5236 - angle_rad) / 0.5236));
        double medium = 0.0;
        if (angle_rad <= 0.35) medium = 0.0;
        else if (angle_rad >= 1.57) medium = 0.0;
        else if (angle_rad <= 1.0) medium = (angle_rad - 0.35) / (1.0 - 0.35);
        else medium = (1.57 - angle_rad) / (1.57 - 1.0);
        double large = std::max(0.0, std::min(1.0, (angle_rad - 1.4) / (3.14 - 1.4)));
        double cost = (small * 0.1 + medium * 0.5 + large * 1.0) / (small + medium + large + 1e-6);
        return cost;
    }

    double normalizeAngle(double angle) {
        while (angle > M_PI) angle -= 2 * M_PI;
        while (angle < -M_PI) angle += 2 * M_PI;
        return angle;
    }

    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        current_pose_ = msg->pose;
        has_pose_ = true;
        tf2::Quaternion q(
            current_pose_.orientation.x, current_pose_.orientation.y,
            current_pose_.orientation.z, current_pose_.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, current_yaw_);
    }

    bool getMarkerPosition(const std::string& marker_id, geometry_msgs::msg::Point& out) {
        try {
            auto transform = tf_buffer_.lookupTransform("world", marker_id, tf2::TimePointZero, 100ms);
            out.x = transform.transform.translation.x;
            out.y = transform.transform.translation.y;
            out.z = transform.transform.translation.z;
            return true;
        } catch (const tf2::TransformException& e) {
            return false;
        }
    }

    bool isMarkerVisible(const std::string& marker_id) {
        geometry_msgs::msg::Point dummy;
        return getMarkerPosition(marker_id, dummy);
    }

    double distanceToMarker(const std::string& marker_id) {
        geometry_msgs::msg::Point p;
        if (!getMarkerPosition(marker_id, p)) return std::numeric_limits<double>::max();
        double dx = p.x - current_pose_.position.x;
        double dy = p.y - current_pose_.position.y;
        return std::hypot(dx, dy);
    }

    std::string findClosestVisibleMarker() {
        if (!has_pose_) return "";
        double best_dist = std::numeric_limits<double>::max();
        std::string best_id;
        for (const auto& [id, _] : graph_) {
            geometry_msgs::msg::Point marker_pos;
            if (getMarkerPosition(id, marker_pos)) {
                double dx = marker_pos.x - current_pose_.position.x;
                double dy = marker_pos.y - current_pose_.position.y;
                double dist = std::hypot(dx, dy);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_id = id;
                }
            }
        }
        if (!best_id.empty())
            RCLCPP_INFO(this->get_logger(), "Closest visible marker: %s (dist %.2f)", best_id.c_str(), best_dist);
        return best_id;
    }

    // Вычисление точки подхода к маркеру
    geometry_msgs::msg::Point computeApproachPoint(const std::string& marker_id, const std::string& from_marker) {
        geometry_msgs::msg::Point approach;
        geometry_msgs::msg::Point marker_pos;
        if (!getMarkerPosition(marker_id, marker_pos)) {
            approach.x = 0; approach.y = 0;
            return approach;
        }

        double dir_x = 0, dir_y = 0;
        // 1) Из угла ребра
        if (!from_marker.empty()) {
            auto it = edge_angles_.find({from_marker, marker_id});
            if (it != edge_angles_.end()) {
                double angle = it->second;
                dir_x = cos(angle);
                dir_y = sin(angle);
            }
        }
        // 2) Если нет – от предыдущего маркера
        if (fabs(dir_x) < 0.001 && fabs(dir_y) < 0.001 && !from_marker.empty()) {
            geometry_msgs::msg::Point prev_pos;
            if (getMarkerPosition(from_marker, prev_pos)) {
                dir_x = marker_pos.x - prev_pos.x;
                dir_y = marker_pos.y - prev_pos.y;
                double len = hypot(dir_x, dir_y);
                if (len > 0.01) { dir_x /= len; dir_y /= len; }
            }
        }
        // 3) Иначе – от текущего робота
        if (fabs(dir_x) < 0.001 && fabs(dir_y) < 0.001) {
            dir_x = marker_pos.x - current_pose_.position.x;
            dir_y = marker_pos.y - current_pose_.position.y;
            double len = hypot(dir_x, dir_y);
            if (len > 0.01) { dir_x /= len; dir_y /= len; }
        }

        approach.x = marker_pos.x - dir_x * approach_distance_;
        approach.y = marker_pos.y - dir_y * approach_distance_;
        return approach;
    }

    // Отправка цели на точку подхода
    void sendApproachGoal(const std::string& marker_id) {
        std::string from_marker = (current_path_index_ > 0 && current_path_index_ <= full_path_.size()) ? full_path_[current_path_index_ - 1] : "";
        geometry_msgs::msg::Point target = computeApproachPoint(marker_id, from_marker);
        if (target.x == 0 && target.y == 0) {
            RCLCPP_WARN(this->get_logger(), "Cannot compute approach point for %s, starting search", marker_id.c_str());
            startSearchForMarker(marker_id);
            return;
        }

        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = "world";
        goal.header.stamp = now();
        goal.pose.position = target;
        // Ориентацию оставляем текущей – планировщик сам довернёт при необходимости
        goal.pose.orientation = current_pose_.orientation;
        goal_pub_->publish(goal);
        goal_sent_time_ = now();
        waiting_for_goal_reached_ = true;
        current_goal_marker_ = marker_id;
        RCLCPP_INFO(this->get_logger(), "Sent approach goal to (%.2f, %.2f) for marker %s", target.x, target.y, marker_id.c_str());
    }

    // Построение пути по графу с нечёткой оптимизацией
    void computeAndStartNavigation(const std::string& from, const std::string& to) {
        struct State {
            std::string marker;
            std::string prev;
            double cost;
            std::vector<std::string> path;
        };
        auto cmp = [](const State& a, const State& b) { return a.cost > b.cost; };
        std::priority_queue<State, std::vector<State>, decltype(cmp)> pq(cmp);
        std::map<std::pair<std::string, std::string>, double> best;

        pq.push({from, "", 0.0, {}});
        best[std::make_pair(from, "")] = 0.0;

        State result;
        bool found = false;

        while (!pq.empty()) {
            State cur = pq.top(); pq.pop();
            if (cur.marker == to) {
                result = cur;
                found = true;
                break;
            }
            for (const auto& nb : graph_[cur.marker]) {
                double incoming_angle;
                if (cur.prev.empty()) {
                    incoming_angle = current_yaw_;
                } else {
                    auto it = edge_angles_.find({cur.prev, cur.marker});
                    if (it == edge_angles_.end()) continue;
                    incoming_angle = it->second;
                }
                auto it_out = edge_angles_.find({cur.marker, nb});
                if (it_out == edge_angles_.end()) continue;
                double out_angle = it_out->second;

                double turn = normalizeAngle(out_angle - incoming_angle);
                double step_cost = fuzzyTurnCost(turn) + 0.05;
                double new_cost = cur.cost + step_cost;

                auto key = std::make_pair(nb, cur.marker);
                if (!best.count(key) || new_cost < best[key]) {
                    best[key] = new_cost;
                    std::vector<std::string> new_path = cur.path;
                    new_path.push_back(cur.marker);
                    pq.push({nb, cur.marker, new_cost, new_path});
                }
            }
        }

        if (!found) {
            RCLCPP_ERROR(this->get_logger(), "No path from %s to %s", from.c_str(), to.c_str());
            navigation_active_ = false;
            return;
        }

        full_path_.clear();
        full_path_.push_back(from);
        for (const auto& m : result.path) {
            if (m != from) full_path_.push_back(m);
        }
        full_path_.push_back(to);

        current_path_index_ = 0;
        navigation_active_ = true;

        // Отправляем цель на первый маркер
        sendApproachGoal(full_path_[0]);

        RCLCPP_INFO(this->get_logger(), "Fuzzy-optimized path: %s -> ... -> %s, steps: %zu, cost: %.3f",
                    from.c_str(), to.c_str(), full_path_.size() - 1, result.cost);
    }

    // ========== ПОИСК МАРКЕРА ВРАЩЕНИЕМ (через cmd_vel) ==========
    void startSearchForMarker(const std::string& marker_id) {
        if (search_active_) return;
        search_active_ = true;
        search_marker_ = marker_id;
        search_start_time_ = now().seconds();
        RCLCPP_INFO(this->get_logger(), "Starting rotation search for marker %s (speed %.2f rad/s)", marker_id.c_str(), search_rotation_speed_);
        // Включаем вращение: таймер searchLoop будет публиковать команды скорости
    }

    void stopSearch() {
        if (!search_active_) return;
        search_active_ = false;
        geometry_msgs::msg::Twist stop;
        cmd_vel_pub_->publish(stop);
        RCLCPP_INFO(this->get_logger(), "Search stopped");
    }

    // Таймерная функция для непосредственного вращения
    void searchLoop() {
        if (!search_active_) return;
        if (!has_pose_) return;

        double elapsed = now().seconds() - search_start_time_;
        if (elapsed >= search_duration_) {
            RCLCPP_ERROR(this->get_logger(), "Search timeout for marker %s after %.1f sec, skipping", search_marker_.c_str(), elapsed);
            stopSearch();
            if (navigation_active_) {
                proceedToNextMarker();   // пропускаем недостижимый маркер
            } else {
                navigation_active_ = false;
                target_marker_.clear();
            }
            return;
        }

        // Проверяем, не появился ли маркер
        if (isMarkerVisible(search_marker_)) {
            RCLCPP_INFO(this->get_logger(), "Marker %s found during search (elapsed %.1f sec)", search_marker_.c_str(), elapsed);
            stopSearch();
            // Отправляем цель на подход
            sendApproachGoal(search_marker_);
            return;
        }

        // Продолжаем вращение
        geometry_msgs::msg::Twist twist;
        twist.angular.z = search_rotation_speed_;
        cmd_vel_pub_->publish(twist);
    }

    // Глобальный поиск (вращение до обнаружения любого маркера)
    void startGlobalSearch() {
        if (global_search_active_) return;
        global_search_active_ = true;
        search_start_time_ = now().seconds();
        RCLCPP_INFO(this->get_logger(), "Starting global search (rotating) for any marker");
    }

    void stopGlobalSearch() {
        if (!global_search_active_) return;
        global_search_active_ = false;
        geometry_msgs::msg::Twist stop;
        cmd_vel_pub_->publish(stop);
        RCLCPP_INFO(this->get_logger(), "Global search stopped");
    }

    void updateGlobalSearch() {
        if (!global_search_active_) return;
        double elapsed = now().seconds() - search_start_time_;
        if (elapsed >= search_duration_) {
            RCLCPP_ERROR(this->get_logger(), "Global search timeout, no markers found");
            stopGlobalSearch();
            navigation_active_ = false;
            target_marker_.clear();
            return;
        }
        std::string found = findClosestVisibleMarker();
        if (!found.empty()) {
            RCLCPP_INFO(this->get_logger(), "Found marker %s during global search", found.c_str());
            stopGlobalSearch();
            computeAndStartNavigation(found, target_marker_);
            return;
        }
        geometry_msgs::msg::Twist twist;
        twist.angular.z = search_rotation_speed_;
        cmd_vel_pub_->publish(twist);
    }

    void proceedToNextMarker() {
        if (!navigation_active_) return;
        if (current_path_index_ + 1 >= full_path_.size()) {
            RCLCPP_INFO(this->get_logger(), "Navigation finished. Reached final marker %s", target_marker_.c_str());
            navigation_active_ = false;
            target_marker_.clear();
            return;
        }

        current_path_index_++;
        std::string next_marker = full_path_[current_path_index_];
        if (!isMarkerVisible(next_marker)) {
            RCLCPP_WARN(this->get_logger(), "Marker %s not visible, starting search", next_marker.c_str());
            startSearchForMarker(next_marker);
            return;
        }
        sendApproachGoal(next_marker);
    }

    // Обработка подтверждения достижения цели от планировщика
    void goalReachedCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg->data) return;
        if (!waiting_for_goal_reached_) return;

        RCLCPP_INFO(this->get_logger(), "Goal reached for marker %s", current_goal_marker_.c_str());
        waiting_for_goal_reached_ = false;
        if (navigation_active_) {
            proceedToNextMarker();
        }
    }

    void navigateCallback(const std_msgs::msg::Int32::SharedPtr msg) {
        if (!has_pose_) {
            RCLCPP_WARN(this->get_logger(), "Robot pose unknown");
            return;
        }
        std::string new_target = "marker_" + std::to_string(msg->data);
        if (graph_.find(new_target) == graph_.end()) {
            RCLCPP_ERROR(this->get_logger(), "Marker %s not in graph", new_target.c_str());
            return;
        }
        if (navigation_active_ && target_marker_ == new_target) return;
        if (navigation_active_) stopNavigation();

        target_marker_ = new_target;
        std::string start_marker = findClosestVisibleMarker();
        if (start_marker.empty()) {
            RCLCPP_WARN(this->get_logger(), "No visible markers, starting global search");
            startGlobalSearch();
            return;
        }
        computeAndStartNavigation(start_marker, target_marker_);
    }

    void stopNavigation() {
        navigation_active_ = false;
        waiting_for_goal_reached_ = false;
        if (search_active_) stopSearch();
        if (global_search_active_) stopGlobalSearch();
        full_path_.clear();
        current_goal_marker_.clear();
        RCLCPP_INFO(this->get_logger(), "Navigation stopped");
    }

    void timerCallback() {
        if (!has_pose_) return;

        // Обработка таймаута ожидания подтверждения от планировщика
        if (waiting_for_goal_reached_ && (now() - goal_sent_time_).seconds() > goal_timeout_) {
            RCLCPP_WARN(this->get_logger(), "Goal timeout for marker %s, retrying", current_goal_marker_.c_str());
            waiting_for_goal_reached_ = false;
            if (navigation_active_ && !current_goal_marker_.empty()) {
                sendApproachGoal(current_goal_marker_);
            }
        }

        // Глобальный поиск (если активен)
        if (global_search_active_) {
            updateGlobalSearch();
        }
    }

    // Члены класса
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr navigate_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_reached_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr search_timer_;

    std::map<std::string, std::vector<std::string>> graph_;
    std::map<std::pair<std::string, std::string>, double> edge_angles_;

    geometry_msgs::msg::Pose current_pose_;
    double current_yaw_ = 0.0;
    bool has_pose_ = false;

    std::string target_marker_;
    std::vector<std::string> full_path_;
    size_t current_path_index_ = 0;
    std::string current_goal_marker_;
    bool navigation_active_ = false;
    bool waiting_for_goal_reached_ = false;
    rclcpp::Time goal_sent_time_;

    // Поиск маркера через прямое вращение
    bool search_active_ = false;
    std::string search_marker_;
    double search_start_time_ = 0.0;
    double search_rotation_speed_;
    double search_duration_;

    bool global_search_active_ = false;

    double marker_reach_tolerance_;
    double goal_timeout_;
    double approach_distance_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MarkerNavigator>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

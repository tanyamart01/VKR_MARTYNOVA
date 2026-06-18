#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <map>
#include <vector>
#include <cmath>
#include <fstream>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include <nlohmann/json.hpp>
using json = nlohmann::json;

using namespace std::chrono_literals;

class MarkerGraphBuilder : public rclcpp::Node {
public:
    MarkerGraphBuilder()
        : Node("marker_graph_builder"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_)
    {
        declare_parameter<std::string>("graph_file", "marker_graph.json");
        graph_file_ = get_parameter("graph_file").as_string();

        declare_parameter<bool>("publish_graph", true);
        publish_graph_ = get_parameter("publish_graph").as_bool();

        tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf_static", 10,
            std::bind(&MarkerGraphBuilder::tf_static_callback, this, std::placeholders::_1));

        marker_reached_sub_ = create_subscription<std_msgs::msg::String>(
            "/marker_reached", 10,
            std::bind(&MarkerGraphBuilder::markerReachedCallback, this, std::placeholders::_1));

        graph_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("marker_graph", 10);
        publish_timer_ = create_wall_timer(100ms, std::bind(&MarkerGraphBuilder::publish_graph_markers, this));

        loadGraph();
        RCLCPP_INFO(this->get_logger(), "MarkerGraphBuilder started. Graph file: %s", graph_file_.c_str());
    }

    ~MarkerGraphBuilder() {
        saveGraph();
        RCLCPP_INFO(this->get_logger(), "Graph saved on shutdown.");
    }

private:
    void loadGraph() {
        std::ifstream file(graph_file_);
        if (!file.is_open()) {
            RCLCPP_INFO(this->get_logger(), "No existing graph file found, starting fresh.");
            return;
        }
        json j;
        try {
            file >> j;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse JSON: %s", e.what());
            return;
        }

        if (j.contains("markers")) {
            for (auto& [id, coords] : j["markers"].items()) {
                if (coords.is_array() && coords.size() >= 2) {
                    geometry_msgs::msg::Point p;
                    p.x = coords[0].get<double>();
                    p.y = coords[1].get<double>();
                    p.z = coords.size() > 2 ? coords[2].get<double>() : 0.0;
                    markers_[id] = p;
                }
            }
        }
        if (j.contains("edges")) {
            for (auto& edge : j["edges"]) {
                if (edge.is_array() && edge.size() >= 2) {
                    std::string a = edge[0].get<std::string>();
                    std::string b = edge[1].get<std::string>();
                    add_edge(a, b, false);
                    if (edge.size() >= 3 && edge[2].is_number()) {
                        double angle = edge[2].get<double>();
                        edge_angles_[{a, b}] = angle;
                        // Обратное направление: угол + π
                        double rev_angle = angle + M_PI;
                        if (rev_angle > M_PI) rev_angle -= 2 * M_PI;
                        edge_angles_[{b, a}] = rev_angle;
                    }
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "Loaded %zu markers and %zu edges from file",
                    markers_.size(), count_edges());
    }

    void tf_static_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto& transform : msg->transforms) {
            tf_buffer_.setTransform(transform, "default_authority", false);

            if (transform.child_frame_id.find("marker_") != 0)
                continue;

            geometry_msgs::msg::Point p;
            p.x = transform.transform.translation.x;
            p.y = transform.transform.translation.y;
            p.z = transform.transform.translation.z;

            if (markers_.find(transform.child_frame_id) == markers_.end()) {
                markers_[transform.child_frame_id] = p;
                RCLCPP_INFO(this->get_logger(),
                            "New marker: %s (%.2f, %.2f, %.2f)",
                            transform.child_frame_id.c_str(), p.x, p.y, p.z);
                saveGraph();
            } else {
                markers_[transform.child_frame_id] = p;
            }
        }
    }

    void markerReachedCallback(const std_msgs::msg::String::SharedPtr msg) {
        std::string marker_id = msg->data;
        RCLCPP_INFO(this->get_logger(), "Marker reached event: %s", marker_id.c_str());

        if (!last_marker_id_.empty() && last_marker_id_ != marker_id) {
            add_edge(last_marker_id_, marker_id);
            RCLCPP_INFO(this->get_logger(), "Edge added: %s <-> %s (with angle)",
                        last_marker_id_.c_str(), marker_id.c_str());
        }
        last_marker_id_ = marker_id;
    }

    void add_edge(const std::string& a, const std::string& b, bool save = true) {
        auto& neighbors_a = graph_[a];
        if (std::find(neighbors_a.begin(), neighbors_a.end(), b) == neighbors_a.end()) {
            neighbors_a.push_back(b);
        }
        auto& neighbors_b = graph_[b];
        if (std::find(neighbors_b.begin(), neighbors_b.end(), a) == neighbors_b.end()) {
            neighbors_b.push_back(a);
        }

        // Вычисляем угол направления от a к b, если известны координаты
        if (markers_.count(a) && markers_.count(b)) {
            double angle_ab = std::atan2(markers_[b].y - markers_[a].y,
                                         markers_[b].x - markers_[a].x);
            edge_angles_[{a, b}] = angle_ab;
            double angle_ba = angle_ab + M_PI;
            if (angle_ba > M_PI) angle_ba -= 2 * M_PI;
            edge_angles_[{b, a}] = angle_ba;
        }

        if (save) saveGraph();
    }

    void publish_graph_markers() {
        if (!publish_graph_) return;

        visualization_msgs::msg::MarkerArray array;
        int id = 0;

        for (const auto& [node, neighbors] : graph_) {
            for (const auto& neighbor : neighbors) {
                if (node < neighbor) {
                    auto it1 = markers_.find(node);
                    auto it2 = markers_.find(neighbor);
                    if (it1 != markers_.end() && it2 != markers_.end()) {
                        visualization_msgs::msg::Marker line;
                        line.header.frame_id = "world";
                        line.header.stamp = this->now();
                        line.ns = "marker_graph_edges";
                        line.id = id++;
                        line.type = visualization_msgs::msg::Marker::LINE_LIST;
                        line.scale.x = 0.05;
                        line.color.a = 1.0;
                        line.color.r = 0.0;
                        line.color.g = 0.7;
                        line.color.b = 1.0;

                        line.points.push_back(it1->second);
                        line.points.push_back(it2->second);
                        array.markers.push_back(line);
                    }
                }
            }
        }
        graph_pub_->publish(array);
    }

    void saveGraph() {
        json j;
        for (const auto& [id, pt] : markers_) {
            j["markers"][id] = {pt.x, pt.y, pt.z};
        }
        j["edges"] = json::array();
        for (const auto& [node, neighbors] : graph_) {
            for (const auto& nb : neighbors) {
                if (node < nb) {
                    double angle = 0.0;
                    auto it = edge_angles_.find({node, nb});
                    if (it != edge_angles_.end()) angle = it->second;
                    j["edges"].push_back({node, nb, angle});
                }
            }
        }

        std::ofstream file(graph_file_);
        if (file.is_open()) {
            file << j.dump(4);
            RCLCPP_DEBUG(this->get_logger(), "Graph saved to %s", graph_file_.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to save graph to %s", graph_file_.c_str());
        }
    }

    size_t count_edges() const {
        size_t cnt = 0;
        for (const auto& [node, neighbors] : graph_) {
            for (const auto& nb : neighbors) {
                if (node < nb) cnt++;
            }
        }
        return cnt;
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr marker_reached_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    std::map<std::string, geometry_msgs::msg::Point> markers_;
    std::map<std::string, std::vector<std::string>> graph_;
    std::map<std::pair<std::string, std::string>, double> edge_angles_; // направленный угол ребра
    std::string last_marker_id_;
    bool publish_graph_;
    std::string graph_file_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MarkerGraphBuilder>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

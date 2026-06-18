#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <vector>
#include <algorithm>
#include <limits>
#include <functional>
#include <queue>
#include <map>
#include <memory>

using namespace std::chrono_literals;

struct State3D {
    double x, y, theta;
    State3D(double x = 0, double y = 0, double theta = 0) : x(x), y(y), theta(theta) {}
};

struct DubinsPath {
    double t, p, q;
    double length;
    std::vector<State3D> points;
    bool valid;
    int type;
    DubinsPath() : t(0), p(0), q(0), length(0), valid(false), type(0) {}
};

struct AStarNode {
    int x, y;
    double g, h, cost;
    int parent_x, parent_y;
    double f() const { return g + h + cost; }
    bool operator>(const AStarNode& other) const { return f() > other.f(); }
};

class DubinsPlanner : public rclcpp::Node {
public:
    DubinsPlanner() : Node("dubins_planner_node") {
        // Параметры
        declare_parameter("turning_radius", 0.6);
        declare_parameter("path_resolution", 0.05);
        declare_parameter("goal_tolerance", 0.2);
        declare_parameter("lookahead_distance", 0.4);
        declare_parameter("robot_radius", 0.25);
        declare_parameter("safety_margin", 0.2);
        declare_parameter("replan_interval", 1.0);
        declare_parameter("obstacle_check_ahead", 1.5);
        declare_parameter("deviation_threshold", 0.3);
        declare_parameter("stuck_time_threshold", 3.0);
        declare_parameter("use_astar_fallback", true);
        declare_parameter("astar_obstacle_cost", 10.0);
        declare_parameter("astar_unknown_cost", 5.0);
        declare_parameter("max_linear_speed", 0.25);
        declare_parameter("max_angular_speed", 0.8);
        declare_parameter("control_rate", 20.0);
        declare_parameter("ignore_collisions", false);
        declare_parameter("use_direct_fallback", true);   // прямой режим, если нет пути

        turning_radius_ = get_parameter("turning_radius").as_double();
        path_resolution_ = get_parameter("path_resolution").as_double();
        goal_tolerance_ = get_parameter("goal_tolerance").as_double();
        lookahead_distance_ = get_parameter("lookahead_distance").as_double();
        robot_radius_ = get_parameter("robot_radius").as_double();
        safety_margin_ = get_parameter("safety_margin").as_double();
        replan_interval_ = get_parameter("replan_interval").as_double();
        obstacle_check_ahead_ = get_parameter("obstacle_check_ahead").as_double();
        deviation_threshold_ = get_parameter("deviation_threshold").as_double();
        stuck_time_threshold_ = get_parameter("stuck_time_threshold").as_double();
        use_astar_fallback_ = get_parameter("use_astar_fallback").as_bool();
        astar_obstacle_cost_ = get_parameter("astar_obstacle_cost").as_double();
        astar_unknown_cost_ = get_parameter("astar_unknown_cost").as_double();
        max_linear_speed_ = get_parameter("max_linear_speed").as_double();
        max_angular_speed_ = get_parameter("max_angular_speed").as_double();
        ignore_collisions_ = get_parameter("ignore_collisions").as_bool();
        use_direct_fallback_ = get_parameter("use_direct_fallback").as_bool();

        double control_rate = get_parameter("control_rate").as_double();

        // Подписчики
        pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/base_link_pose_world", 10,
            std::bind(&DubinsPlanner::poseCallback, this, std::placeholders::_1));
        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            std::bind(&DubinsPlanner::goalCallback, this, std::placeholders::_1));
        costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/local_costmap", 10,
            std::bind(&DubinsPlanner::costmapCallback, this, std::placeholders::_1));

        // Издатели
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/path", 10);
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        goal_reached_pub_ = create_publisher<std_msgs::msg::Bool>("/goal_reached", 10);
        planner_info_pub_ = create_publisher<std_msgs::msg::String>("/planner_info", 10);

        control_timer_ = create_wall_timer(std::chrono::duration<double>(1.0/control_rate),
                                           std::bind(&DubinsPlanner::controlLoop, this));
        replan_timer_ = create_wall_timer(std::chrono::duration<double>(replan_interval_),
                                          std::bind(&DubinsPlanner::periodicCheck, this));

        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "     DUBINS PLANNER with REPLANNING");
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "Turning radius: %.2f m", turning_radius_);
        RCLCPP_INFO(this->get_logger(), "Ignore collisions: %s", ignore_collisions_ ? "ON" : "OFF");
        RCLCPP_INFO(this->get_logger(), "Direct fallback: %s", use_direct_fallback_ ? "ON" : "OFF");
        RCLCPP_INFO(this->get_logger(), "========================================");
    }

private:
    // ------------------------------------------------------------------
    // Коллбэки
    // ------------------------------------------------------------------
    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        last_x_ = current_x_; last_y_ = current_y_;
        current_x_ = msg->pose.position.x;
        current_y_ = msg->pose.position.y;
        tf2::Quaternion q(msg->pose.orientation.x, msg->pose.orientation.y,
                          msg->pose.orientation.z, msg->pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, current_theta_);
        has_pose_ = true;
        double moved = hypot(current_x_-last_x_, current_y_-last_y_);
        if (moved > 0.01) last_movement_time_ = now();
    }

    void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        costmap_ = *msg;
        has_costmap_ = true;
        if (current_path_.valid && has_goal_ && !goal_reached_)
            checkCurrentPathForObstacles();
    }

    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        goal_x_ = msg->pose.position.x;
        goal_y_ = msg->pose.position.y;
        tf2::Quaternion q(msg->pose.orientation.x, msg->pose.orientation.y,
                          msg->pose.orientation.z, msg->pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, goal_theta_);
        has_goal_ = true;
        goal_reached_ = false;
        using_astar_ = false;
        using_direct_ = false;            // сброс direct-режима
        need_replan_ = true;
        RCLCPP_INFO(this->get_logger(), "NEW GOAL: (%.2f, %.2f, %.1f deg)",
                    goal_x_, goal_y_, goal_theta_*180/M_PI);
    }

    // ------------------------------------------------------------------
    // Проверка коллизий
    // ------------------------------------------------------------------
    bool isCollisionFree(double x, double y) {
        if (ignore_collisions_) return true;
        if (!has_costmap_) return true;
        int mx = (int)((x - costmap_.info.origin.position.x) / costmap_.info.resolution);
        int my = (int)((y - costmap_.info.origin.position.y) / costmap_.info.resolution);
        if (mx<0 || mx>=(int)costmap_.info.width || my<0 || my>=(int)costmap_.info.height)
            return false;
        int r = (int)ceil((robot_radius_+safety_margin_)/costmap_.info.resolution);
        for (int dx=-r; dx<=r; ++dx)
            for (int dy=-r; dy<=r; ++dy) {
                int nx=mx+dx, ny=my+dy;
                if (nx<0 || nx>=(int)costmap_.info.width || ny<0 || ny>=(int)costmap_.info.height)
                    continue;
                int idx = ny*costmap_.info.width + nx;
                if (idx>=0 && idx<(int)costmap_.data.size() && costmap_.data[idx]>50)
                    return false;
            }
        return true;
    }

    double getCellCost(int mx, int my) {
        if (!has_costmap_) return 0.0;
        if (mx<0 || mx>=(int)costmap_.info.width || my<0 || my>=(int)costmap_.info.height)
            return astar_unknown_cost_;
        int idx = my*costmap_.info.width + mx;
        if (idx<0 || idx>=(int)costmap_.data.size()) return astar_unknown_cost_;
        int occ = costmap_.data[idx];
        if (occ<0) return astar_unknown_cost_;
        if (occ>70) return astar_obstacle_cost_;
        if (occ>30) return 5.0;
        if (occ>10) return 2.0;
        return 0.0;
    }

    bool isPathFree(const std::vector<State3D>& path) {
        if (ignore_collisions_) return true;
        if (path.empty()) return false;
        for (size_t i=0; i<path.size(); ++i)
            if (!isCollisionFree(path[i].x, path[i].y)) return false;
        for (size_t i=0; i+1<path.size(); ++i) {
            double dx = path[i+1].x - path[i].x;
            double dy = path[i+1].y - path[i].y;
            double dist = hypot(dx,dy);
            int steps = std::max(2, (int)(dist/0.05));
            for (int j=1; j<steps; ++j) {
                double t = (double)j/steps;
                double ix = path[i].x + t*dx;
                double iy = path[i].y + t*dy;
                if (!isCollisionFree(ix,iy)) return false;
            }
        }
        return true;
    }

    // ------------------------------------------------------------------
    // Проверки для перепланирования
    // ------------------------------------------------------------------
    void checkCurrentPathForObstacles() {
        if (!current_path_.valid || current_path_.points.empty() || !has_pose_) return;
        size_t nearest_idx=0;
        double min_dist=1e9;
        for (size_t i=0; i<current_path_.points.size(); ++i) {
            double d = hypot(current_path_.points[i].x-current_x_, current_path_.points[i].y-current_y_);
            if (d<min_dist) { min_dist=d; nearest_idx=i; }
        }
        double accum=0.0;
        for (size_t i=nearest_idx; i+1<current_path_.points.size(); ++i) {
            double dx = current_path_.points[i+1].x - current_path_.points[i].x;
            double dy = current_path_.points[i+1].y - current_path_.points[i].y;
            double seg = hypot(dx,dy);
            if (accum+seg >= obstacle_check_ahead_) break;
            int steps = std::max(2, (int)(seg/0.1));
            for (int j=1; j<=steps; ++j) {
                double t = (double)j/steps;
                double ix = current_path_.points[i].x + t*dx;
                double iy = current_path_.points[i].y + t*dy;
                if (!isCollisionFree(ix,iy)) {
                    RCLCPP_WARN(this->get_logger(), "Obstacle on path, replanning");
                    need_replan_ = true;
                    return;
                }
            }
            accum += seg;
        }
    }

    void checkDeviationFromPath() {
        if (!current_path_.valid || current_path_.points.empty()) return;
        double min_dist=1e9;
        for (auto& p : current_path_.points)
            min_dist = std::min(min_dist, hypot(p.x-current_x_, p.y-current_y_));
        if (min_dist > deviation_threshold_) {
            RCLCPP_WARN(this->get_logger(), "Deviation %.2f, replanning", min_dist);
            need_replan_ = true;
        }
    }

    void checkIfStuck() {
        if (!has_pose_) return;
        double moved = hypot(current_x_-last_x_, current_y_-last_y_);
        if (moved < 0.005 && (now()-last_movement_time_).seconds() > stuck_time_threshold_) {
            RCLCPP_WARN(this->get_logger(), "Robot stuck, replanning");
            need_replan_ = true;
            geometry_msgs::msg::Twist cmd;
            cmd.linear.x = -0.1;
            cmd.angular.z = 0.3;
            cmd_pub_->publish(cmd);
        } else if (moved>0.01) last_movement_time_ = now();
    }

    void periodicCheck() {
        if (!has_goal_ || goal_reached_ || !current_path_.valid) return;
        checkCurrentPathForObstacles();
        checkDeviationFromPath();
        checkIfStuck();
        if (need_replan_) planDubinsPath();
    }

    // ------------------------------------------------------------------
    // Кривые Дубенса
    // ------------------------------------------------------------------
    double mod2pi(double a) {
        while (a<0) a+=2*M_PI;
        while (a>=2*M_PI) a-=2*M_PI;
        return a;
    }
    double normalizeAngle(double a) {
        while (a>M_PI) a-=2*M_PI;
        while (a<-M_PI) a+=2*M_PI;
        return a;
    }

    DubinsPath dubinsLSL(double alpha, double beta, double d) {
        DubinsPath p; p.type=0;
        double tmp = d + sin(alpha) - sin(beta);
        double p_sq = 2 + d*d - 2*cos(alpha-beta) + 2*d*(sin(alpha)-sin(beta));
        if (p_sq<0) return p;
        p.p = sqrt(p_sq);
        double theta = atan2(cos(beta)-cos(alpha), tmp);
        p.t = mod2pi(-alpha + theta);
        p.q = mod2pi(beta - theta);
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }
    DubinsPath dubinsRSR(double alpha, double beta, double d) {
        DubinsPath p; p.type=3;
        double tmp = d - sin(alpha) + sin(beta);
        double p_sq = 2 + d*d - 2*cos(alpha-beta) + 2*d*(sin(beta)-sin(alpha));
        if (p_sq<0) return p;
        p.p = sqrt(p_sq);
        double theta = atan2(cos(alpha)-cos(beta), tmp);
        p.t = mod2pi(alpha - theta);
        p.q = mod2pi(-beta + theta);
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }
    DubinsPath dubinsLSR(double alpha, double beta, double d) {
        DubinsPath p; p.type=1;
        double p_sq = -2 + d*d + 2*cos(alpha-beta) + 2*d*(sin(alpha)+sin(beta));
        if (p_sq<0) return p;
        p.p = sqrt(p_sq);
        double tmp = atan2(-cos(alpha)-cos(beta), d+sin(alpha)+sin(beta)) - atan2(-2.0, p.p);
        p.t = mod2pi(-alpha + tmp);
        p.q = mod2pi(-mod2pi(beta) + tmp);
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }
    DubinsPath dubinsRSL(double alpha, double beta, double d) {
        DubinsPath p; p.type=2;
        double p_sq = -2 + d*d + 2*cos(alpha-beta) - 2*d*(sin(alpha)+sin(beta));
        if (p_sq<0) return p;
        p.p = sqrt(p_sq);
        double tmp = atan2(cos(alpha)+cos(beta), d-sin(alpha)-sin(beta)) - atan2(2.0, p.p);
        p.t = mod2pi(alpha - tmp);
        p.q = mod2pi(beta - tmp);
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }
    DubinsPath dubinsLRL(double alpha, double beta, double d) {
        DubinsPath p; p.type=4;
        double tmp = (6.0 - d*d + 2*cos(alpha-beta) + 2*d*(sin(alpha)-sin(beta)))/8.0;
        if (fabs(tmp)>1.0) return p;
        p.p = mod2pi(2*M_PI - acos(tmp));
        double theta = atan2(cos(alpha)-cos(beta), d - sin(alpha) + sin(beta));
        p.t = mod2pi(alpha - theta + p.p/2.0);
        p.q = mod2pi(alpha - beta - p.t + mod2pi(p.p));
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }
    DubinsPath dubinsRLR(double alpha, double beta, double d) {
        DubinsPath p; p.type=5;
        double tmp = (6.0 - d*d + 2*cos(alpha-beta) - 2*d*(sin(alpha)-sin(beta)))/8.0;
        if (fabs(tmp)>1.0) return p;
        p.p = mod2pi(2*M_PI - acos(tmp));
        double theta = atan2(cos(alpha)-cos(beta), d + sin(alpha) - sin(beta));
        p.t = mod2pi(-alpha - theta + p.p/2.0);
        p.q = mod2pi(beta - alpha - p.t + mod2pi(p.p));
        p.length = p.t + p.p + p.q;
        p.valid = true;
        return p;
    }

    DubinsPath shortestDubins(const State3D& start, const State3D& goal) {
        double dx = goal.x-start.x, dy = goal.y-start.y;
        double D = hypot(dx,dy);
        if (D<0.01) {
            DubinsPath direct; direct.valid=true; direct.length=0;
            direct.points={start,goal}; return direct;
        }
        double d = D / turning_radius_;
        double theta = atan2(dy,dx);
        double alpha = mod2pi(start.theta - theta);
        double beta  = mod2pi(goal.theta - theta);
        std::vector<DubinsPath> paths;
        auto try_add = [&](DubinsPath p) { if(p.valid) paths.push_back(p); };
        try_add(dubinsLSL(alpha,beta,d));
        try_add(dubinsRSR(alpha,beta,d));
        try_add(dubinsLSR(alpha,beta,d));
        try_add(dubinsRSL(alpha,beta,d));
        try_add(dubinsLRL(alpha,beta,d));
        try_add(dubinsRLR(alpha,beta,d));
        if (paths.empty()) return DubinsPath();
        auto best = *std::min_element(paths.begin(), paths.end(),
            [](auto& a,auto& b){ return a.length<b.length; });
        best.t *= turning_radius_;
        best.p *= turning_radius_;
        best.q *= turning_radius_;
        best.length *= turning_radius_;
        generateDubinsPoints(start, best);
        return best;
    }

    void generateDubinsPoints(const State3D& start, DubinsPath& path) {
        path.points.clear();
        path.points.push_back(start);
        State3D cur = start;
        int seg_types[6][3] = {{1,0,1},{1,0,-1},{-1,0,1},{-1,0,-1},{1,-1,1},{-1,1,-1}};
        int* seg = seg_types[path.type];
        double lens[3] = {path.t, path.p, path.q};
        for (int i=0; i<3; ++i) {
            double L = lens[i];
            if (L<1e-6) continue;
            if (seg[i]==0) { // straight
                int steps = std::max(2, (int)(L/path_resolution_));
                for (int j=1; j<=steps; ++j) {
                    double t = (double)j/steps;
                    State3D s;
                    s.x = cur.x + t*L*cos(cur.theta);
                    s.y = cur.y + t*L*sin(cur.theta);
                    s.theta = cur.theta;
                    path.points.push_back(s);
                }
                cur.x += L*cos(cur.theta);
                cur.y += L*sin(cur.theta);
            } else {
                double dir = seg[i];
                double rad = turning_radius_;
                double phi = L / rad;
                double cx = cur.x - dir*rad*sin(cur.theta);
                double cy = cur.y + dir*rad*cos(cur.theta);
                int steps = std::max(10, (int)(fabs(phi)*rad/path_resolution_));
                for (int j=1; j<=steps; ++j) {
                    double t = (double)j/steps;
                    double angle = cur.theta + dir*t*phi;
                    State3D s;
                    s.x = cx + dir*rad*sin(angle);
                    s.y = cy - dir*rad*cos(angle);
                    s.theta = normalizeAngle(angle);
                    path.points.push_back(s);
                }
                cur.x = cx + dir*rad*sin(cur.theta + dir*phi);
                cur.y = cy - dir*rad*cos(cur.theta + dir*phi);
                cur.theta = normalizeAngle(cur.theta + dir*phi);
            }
        }
        if (hypot(path.points.back().x - cur.x, path.points.back().y - cur.y) > 0.001)
            path.points.push_back(cur);
    }

    // ------------------------------------------------------------------
    // A* fallback
    // ------------------------------------------------------------------
    std::vector<State3D> planAStarPath() {
        if (!has_costmap_) { RCLCPP_WARN(this->get_logger(), "No costmap for A*"); return {}; }
        int start_mx = (int)((current_x_-costmap_.info.origin.position.x)/costmap_.info.resolution);
        int start_my = (int)((current_y_-costmap_.info.origin.position.y)/costmap_.info.resolution);
        int goal_mx  = (int)((goal_x_-costmap_.info.origin.position.x)/costmap_.info.resolution);
        int goal_my  = (int)((goal_y_-costmap_.info.origin.position.y)/costmap_.info.resolution);
        if (start_mx<0 || start_mx>=(int)costmap_.info.width || start_my<0 || start_my>=(int)costmap_.info.height ||
            goal_mx<0  || goal_mx>=(int)costmap_.info.width  || goal_my<0  || goal_my>=(int)costmap_.info.height) {
            RCLCPP_ERROR(this->get_logger(), "Start or goal out of costmap bounds");
            return {};
        }
        std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open;
        std::map<std::pair<int,int>, AStarNode> all;
        AStarNode start; start.x=start_mx; start.y=start_my; start.g=0;
        start.h = hypot((start_mx-goal_mx)*costmap_.info.resolution, (start_my-goal_my)*costmap_.info.resolution);
        start.cost = getCellCost(start_mx,start_my);
        start.parent_x = start.parent_y = -1;
        open.push(start); all[{start_mx,start_my}] = start;
        int dirs[8][2] = {{1,0},{0,1},{-1,0},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
        int iter=0;
        while (!open.empty() && iter<10000) {
            iter++;
            AStarNode cur = open.top(); open.pop();
            if (cur.x==goal_mx && cur.y==goal_my) {
                std::vector<std::pair<int,int>> rev;
                int cx=cur.x, cy=cur.y;
                while (cx!=-1 && cy!=-1) {
                    rev.push_back({cx,cy});
                    auto it = all.find({cx,cy});
                    if (it==all.end()) break;
                    cx = it->second.parent_x; cy = it->second.parent_y;
                }
                std::reverse(rev.begin(), rev.end());
                std::vector<State3D> path;
                for (auto& cell : rev) {
                    State3D wp;
                    wp.x = costmap_.info.origin.position.x + (cell.first+0.5)*costmap_.info.resolution;
                    wp.y = costmap_.info.origin.position.y + (cell.second+0.5)*costmap_.info.resolution;
                    wp.theta = current_theta_;
                    path.push_back(wp);
                }
                path.push_back(State3D(goal_x_, goal_y_, goal_theta_));
                return path;
            }
            for (int i=0; i<8; ++i) {
                int nx = cur.x + dirs[i][0], ny = cur.y + dirs[i][1];
                if (nx<0 || nx>=(int)costmap_.info.width || ny<0 || ny>=(int)costmap_.info.height) continue;
                double step = costmap_.info.resolution;
                if (dirs[i][0]!=0 && dirs[i][1]!=0) step *= 1.414;
                double cell_cost = getCellCost(nx,ny);
                if (cell_cost >= astar_obstacle_cost_) continue;
                double new_g = cur.g + step + cell_cost*step;
                double new_h = hypot((nx-goal_mx)*costmap_.info.resolution, (ny-goal_my)*costmap_.info.resolution);
                auto key = std::make_pair(nx,ny);
                auto it = all.find(key);
                if (it==all.end() || new_g < it->second.g) {
                    AStarNode nb; nb.x=nx; nb.y=ny; nb.g=new_g; nb.h=new_h; nb.cost=cell_cost;
                    nb.parent_x = cur.x; nb.parent_y = cur.y;
                    all[key] = nb; open.push(nb);
                }
            }
        }
        RCLCPP_WARN(this->get_logger(), "A* no path");
        return {};
    }

    double heuristic(int mx, int my, int gx, int gy) {
        double dx = (mx-gx)*costmap_.info.resolution;
        double dy = (my-gy)*costmap_.info.resolution;
        return hypot(dx,dy);
    }

    // ------------------------------------------------------------------
    // Планирование пути (Dubins + A* + Direct)
    // ------------------------------------------------------------------
    void planDubinsPath() {
        if (!has_pose_ || !has_goal_) return;
        State3D start(current_x_, current_y_, current_theta_);
        State3D goal(goal_x_, goal_y_, goal_theta_);
        RCLCPP_INFO(this->get_logger(), "PLANNING: start(%.2f,%.2f,%.1f) goal(%.2f,%.2f,%.1f)",
                    start.x, start.y, start.theta*180/M_PI, goal.x, goal.y, goal.theta*180/M_PI);
        DubinsPath direct = shortestDubins(start, goal);
        if (direct.valid && !direct.points.empty() && isPathFree(direct.points)) {
            RCLCPP_INFO(this->get_logger(), "Dubins path OK");
            current_path_ = direct; using_astar_=false; using_direct_=false; need_replan_=false;
            publishPlannerInfo("DUBINS"); publishPath(); return;
        }
        // альтернативные углы
        std::vector<double> alt = {0, M_PI/2, -M_PI/2, M_PI, M_PI/4, -M_PI/4};
        for (double a : alt) {
            State3D alt_goal(goal.x, goal.y, a);
            DubinsPath p = shortestDubins(start, alt_goal);
            if (p.valid && !p.points.empty() && isPathFree(p.points)) {
                RCLCPP_INFO(this->get_logger(), "Dubins alt angle %.1f deg", a*180/M_PI);
                current_path_ = p; using_astar_=false; using_direct_=false; need_replan_=false;
                publishPlannerInfo("DUBINS (adjusted)"); publishPath(); return;
            }
        }
        if (use_astar_fallback_) {
            RCLCPP_WARN(this->get_logger(), "Switching to A*");
            auto astar = planAStarPath();
            if (!astar.empty()) {
                DubinsPath conv; conv.points=astar; conv.length=astar.size()*path_resolution_; conv.valid=true;
                current_path_ = conv; using_astar_=true; using_direct_=false; need_replan_=false;
                publishPlannerInfo("A*"); publishPath(); return;
            }
        }
        // Последний резерв – прямой режим без планирования
        if (use_direct_fallback_) {
            RCLCPP_WARN(this->get_logger(), "No path found, switching to DIRECT mode (pure pursuit)");
            using_direct_ = true;
            current_path_.valid = false;    // путь не используем
            need_replan_ = false;
            publishPlannerInfo("DIRECT (no path)");
            return;
        }
        RCLCPP_ERROR(this->get_logger(), "NO PATH FOUND");
        current_path_.valid = false;
        publishPlannerInfo("NO PATH");
    }

    void publishPlannerInfo(const std::string& info) {
        auto msg = std_msgs::msg::String(); msg.data = info;
        planner_info_pub_->publish(msg);
    }

    void publishPath() {
        nav_msgs::msg::Path msg; msg.header.frame_id="world"; msg.header.stamp=now();
        for (auto& s : current_path_.points) {
            geometry_msgs::msg::PoseStamped p; p.header=msg.header;
            p.pose.position.x=s.x; p.pose.position.y=s.y; p.pose.position.z=0;
            tf2::Quaternion q; q.setRPY(0,0,s.theta);
            p.pose.orientation = tf2::toMsg(q);
            msg.poses.push_back(p);
        }
        path_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Path published (%zu pts)", current_path_.points.size());
    }

    // ------------------------------------------------------------------
    // Управление
    // ------------------------------------------------------------------
    State3D getLookaheadPoint() {
        if (current_path_.points.empty()) return State3D(goal_x_, goal_y_, goal_theta_);
        size_t nearest=0; double min_d=1e9;
        for (size_t i=0; i<current_path_.points.size(); ++i) {
            double d = hypot(current_path_.points[i].x-current_x_, current_path_.points[i].y-current_y_);
            if (d<min_d) { min_d=d; nearest=i; }
        }
        double accum=0.0;
        for (size_t i=nearest; i+1<current_path_.points.size(); ++i) {
            double dx = current_path_.points[i+1].x - current_path_.points[i].x;
            double dy = current_path_.points[i+1].y - current_path_.points[i].y;
            double seg = hypot(dx,dy);
            if (accum+seg >= lookahead_distance_) {
                double t = (lookahead_distance_-accum)/seg;
                State3D target;
                target.x = current_path_.points[i].x + t*dx;
                target.y = current_path_.points[i].y + t*dy;
                target.theta = current_path_.points[i+1].theta;
                return target;
            }
            accum += seg;
        }
        return current_path_.points.back();
    }

    void controlLoop() {
        if (!has_pose_ || !has_goal_) return;

        // --------------------------------------------------------------
        // Режим прямого управления (без пути)
        // --------------------------------------------------------------
        if (using_direct_) {
            double dx = goal_x_ - current_x_;
            double dy = goal_y_ - current_y_;
            double dist = hypot(dx, dy);
            double angle_to = atan2(dy, dx);
            double diff = normalizeAngle(angle_to - current_theta_);
            geometry_msgs::msg::Twist cmd;
            if (fabs(diff) > 0.3) {
                cmd.linear.x = 0.0;
                cmd.angular.z = std::clamp(diff * 0.8, -max_angular_speed_, max_angular_speed_);
            } else {
                cmd.linear.x = std::clamp(dist * 0.5, 0.08, max_linear_speed_);
                cmd.angular.z = std::clamp(diff * 0.6, -max_angular_speed_, max_angular_speed_);
            }
            cmd_pub_->publish(cmd);
            if (dist < goal_tolerance_) {
                if (!goal_reached_) {
                    RCLCPP_INFO(this->get_logger(), "GOAL REACHED (direct mode)");
                    goal_reached_ = true;
                    cmd_pub_->publish(geometry_msgs::msg::Twist());
                    auto msg = std_msgs::msg::Bool(); msg.data = true;
                    goal_reached_pub_->publish(msg);
                }
            } else {
                goal_reached_ = false;
            }
            return;
        }

        // --------------------------------------------------------------
        // Обычный режим с использованием пути
        // --------------------------------------------------------------
        double dist = hypot(goal_x_-current_x_, goal_y_-current_y_);
        if (dist < goal_tolerance_) {
            if (!goal_reached_) {
                RCLCPP_INFO(this->get_logger(), "GOAL REACHED");
                goal_reached_ = true;
                cmd_pub_->publish(geometry_msgs::msg::Twist());
                auto msg = std_msgs::msg::Bool(); msg.data = true;
                goal_reached_pub_->publish(msg);
            }
            return;
        }
        goal_reached_ = false;
        if (need_replan_) { planDubinsPath(); if (current_path_.points.empty() && !using_direct_) return; }
        if ((!current_path_.valid || current_path_.points.empty()) && !using_direct_) { planDubinsPath(); if (current_path_.points.empty() && !using_direct_) return; }
        State3D target = getLookaheadPoint();
        double dx = target.x - current_x_, dy = target.y - current_y_;
        double angle_to = atan2(dy,dx);
        double diff = normalizeAngle(angle_to - current_theta_);
        double dist_target = hypot(dx,dy);
        geometry_msgs::msg::Twist cmd;
        if (fabs(diff) > 0.3) {
            cmd.linear.x = 0.0;
            cmd.angular.z = std::clamp(diff*0.8, -max_angular_speed_, max_angular_speed_);
        } else {
            cmd.linear.x = std::clamp(dist_target*0.6, 0.08, max_linear_speed_);
            if (dist < 0.5) cmd.linear.x = std::min(cmd.linear.x, 0.12);
            if (dist < 0.3) cmd.linear.x = std::min(cmd.linear.x, 0.06);
            cmd.angular.z = std::clamp(diff*0.6, -max_angular_speed_, max_angular_speed_);
        }
        cmd_pub_->publish(cmd);
    }

    // ------------------------------------------------------------------
    // Члены класса
    // ------------------------------------------------------------------
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_info_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_reached_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_, replan_timer_;
    nav_msgs::msg::OccupancyGrid costmap_;
    DubinsPath current_path_;
    double current_x_=0, current_y_=0, current_theta_=0, last_x_=0, last_y_=0;
    double goal_x_=0, goal_y_=0, goal_theta_=0;
    bool has_pose_=false, has_goal_=false, has_costmap_=false, goal_reached_=false, using_astar_=false, need_replan_=true;
    bool using_direct_ = false;                     // флаг прямого управления
    rclcpp::Time last_movement_time_;
    double turning_radius_, path_resolution_, goal_tolerance_, lookahead_distance_, robot_radius_, safety_margin_;
    double max_linear_speed_, max_angular_speed_, replan_interval_, obstacle_check_ahead_, deviation_threshold_, stuck_time_threshold_;
    bool use_astar_fallback_;
    double astar_obstacle_cost_, astar_unknown_cost_;
    bool ignore_collisions_;
    bool use_direct_fallback_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DubinsPlanner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

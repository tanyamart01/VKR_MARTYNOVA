#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <Eigen/Dense>
#include <cmath>

class RobotOdometry : public rclcpp::Node
{
public:
    RobotOdometry()
        : Node("robot_odometry_node"),
        wheel_radius(declare_parameter("wheel_radius", 0.035)),
        wheel_base(declare_parameter("wheel_base", 0.225)),
        ticks_per_revolution_left(declare_parameter("ticks_per_revolution_left", 1160.0)),
        ticks_per_revolution_right(declare_parameter("ticks_per_revolution_right", 1160.0)),
        left_scale_(declare_parameter("left_wheel_scale", 1.312)),      // добавлено
        right_scale_(declare_parameter("right_wheel_scale", 1.299)),    // добавлено
        encoder_right_prev(0.0),
        encoder_left_prev(0.0),
        x(0.0),
        y(0.0),
        theta(0.0),
        last_time(now()),
        first_message_received(false),
        debug_counter_(0),
        tf_published_(false)
    {
        odom_pub = create_publisher<nav_msgs::msg::Odometry>("odom", 10);

        joint_sub = create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 10,
            std::bind(&RobotOdometry::jointCallback, this, std::placeholders::_1));

        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

        // Таймер для гарантированной публикации TF
        tf_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&RobotOdometry::publishTF, this));

        // Инициализация матриц ковариации
        R = Eigen::Matrix2d::Zero();
        double avg_ticks = (ticks_per_revolution_left + ticks_per_revolution_right) / 2.0;
        double encoder_angular_resolution = (2.0 * M_PI) / avg_ticks;
        double encoder_linear_resolution = wheel_radius * encoder_angular_resolution;
        double encoder_linear_variance = std::pow(encoder_linear_resolution / 2.0, 2);
        R(0, 0) = encoder_linear_variance;
        R(1, 1) = encoder_linear_variance;

        Q = Eigen::Matrix3d::Zero();
        Q(0, 0) = 5.78e-7;
        Q(1, 1) = 5.78e-7;
        Q(2, 2) = 2.2e-5;

        P = Eigen::Matrix3d::Zero();

        RCLCPP_INFO(get_logger(), "Odometry node started. Params: r=%.3f, base=%.3f, ticks_L=%d, ticks_R=%d, left_scale=%.3f, right_scale=%.3f",
                    wheel_radius, wheel_base, (int)ticks_per_revolution_left, (int)ticks_per_revolution_right,
                    left_scale_, right_scale_);

        // Сразу публикуем начальную позицию
        publishTF();
        publishInitialOdom();
    }

private:
    void publishInitialOdom()
    {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";

        odom_msg.pose.pose.position.x = 0.0;
        odom_msg.pose.pose.position.y = 0.0;
        odom_msg.pose.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, 0);
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        // Установка ковариации для начальной позиции
        for (int i = 0; i < 6; ++i) {
            odom_msg.pose.covariance[i * 6 + i] = 0.001;
        }

        odom_msg.twist.twist.linear.x = 0.0;
        odom_msg.twist.twist.angular.z = 0.0;

        for (int i = 0; i < 6; ++i) {
            odom_msg.twist.covariance[i * 6 + i] = 0.001;
        }

        odom_pub->publish(odom_msg);
        RCLCPP_INFO(get_logger(), "Initial odometry published");
    }

    void jointCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        double encoder_left_current = 0.0;
        double encoder_right_current = 0.0;

        bool found_left = false, found_right = false;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] == "left_wheel_joint") {
                encoder_left_current = msg->position[i];
                found_left = true;
            } else if (msg->name[i] == "right_wheel_joint") {
                encoder_right_current = msg->position[i];
                found_right = true;
            }
        }

        if (!found_left || !found_right) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Joint states missing expected joints");
            return;
        }

        if (!first_message_received) {
            encoder_left_prev = encoder_left_current;
            encoder_right_prev = encoder_right_current;
            last_time = msg->header.stamp;
            first_message_received = true;
            tf_published_ = true;
            RCLCPP_INFO(get_logger(), "First encoder data: L=%.0f, R=%.0f",
                        encoder_left_current, encoder_right_current);
            return;
        }

        rclcpp::Time current_time = msg->header.stamp;
        double dt = (current_time - last_time).seconds();

        if (dt <= 0.0 || dt > 1.0) {
            encoder_left_prev = encoder_left_current;
            encoder_right_prev = encoder_right_current;
            last_time = current_time;
            return;
        }

        double delta_ticks_left = encoder_left_current - encoder_left_prev;
        double delta_ticks_right = encoder_right_current - encoder_right_prev;

        encoder_left_prev = encoder_left_current;
        encoder_right_prev = encoder_right_current;

        debug_counter_++;
        if (debug_counter_ % 50 == 0) {
            RCLCPP_INFO(get_logger(),
                        "ΔTicks: L=%+.0f, R=%+.0f | Total: L=%.0f, R=%.0f | dt=%.3fs",
                        delta_ticks_left, delta_ticks_right,
                        encoder_left_current, encoder_right_current, dt);
        }

        double meters_per_tick_left_nominal  = (2.0 * M_PI * wheel_radius) / ticks_per_revolution_left;
        double meters_per_tick_right_nominal = (2.0 * M_PI * wheel_radius) / ticks_per_revolution_right;

        double delta_s_l = delta_ticks_left  * meters_per_tick_left_nominal  * left_scale_;
        double delta_s_r = delta_ticks_right * meters_per_tick_right_nominal * right_scale_;

        double delta_s = (delta_s_r + delta_s_l) / 2.0;
        double delta_theta = (delta_s_r - delta_s_l) / wheel_base;

        double theta_mid = theta + delta_theta / 2.0;
        x += delta_s * cos(theta_mid);
        y += delta_s * sin(theta_mid);
        theta += delta_theta;
        theta = atan2(sin(theta), cos(theta));

        if (debug_counter_ % 50 == 0) {
            RCLCPP_INFO(get_logger(),
                        "Pose: x=%.3f, y=%.3f, θ=%.2f° | Δs=%.4f, Δθ=%.4f rad",
                        x, y, theta * 180.0 / M_PI, delta_s, delta_theta);
        }

        Eigen::MatrixXd J_h(3, 2);
        J_h << wheel_radius/2.0 * cos(theta_mid), wheel_radius/2.0 * cos(theta_mid),
            wheel_radius/2.0 * sin(theta_mid), wheel_radius/2.0 * sin(theta_mid),
            -wheel_radius / wheel_base, wheel_radius / wheel_base;
        P = P + Q + J_h * R * J_h.transpose();

        publishOdom(dt, delta_s, delta_theta);
        // Не вызываем publishTF здесь - это делает таймер

        last_time = current_time;
    }

    void publishOdom(double dt, double delta_s, double delta_theta)
    {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";

        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = y;
        odom_msg.pose.pose.position.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta);
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                odom_msg.pose.covariance[i * 6 + j] = P(i, j);
            }
        }
        odom_msg.pose.covariance[14] = 1e-9;
        odom_msg.pose.covariance[21] = 1e-9;
        odom_msg.pose.covariance[28] = 1e-9;

        if (dt > 0) {
            odom_msg.twist.twist.linear.x = delta_s / dt;
            odom_msg.twist.twist.angular.z = delta_theta / dt;
        }

        odom_msg.twist.covariance[0] = dt > 0 ? P(0, 0) / (dt * dt) : 0.1;
        odom_msg.twist.covariance[7] = dt > 0 ? P(1, 1) / (dt * dt) : 0.1;
        odom_msg.twist.covariance[35] = dt > 0 ? P(2, 2) / (dt * dt) : 0.1;
        odom_msg.twist.covariance[14] = 1e-9;
        odom_msg.twist.covariance[21] = 1e-9;
        odom_msg.twist.covariance[28] = 1e-9;

        odom_pub->publish(odom_msg);
    }

    void publishTF()
    {
        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped.header.stamp = now();
        transform_stamped.header.frame_id = "odom";
        transform_stamped.child_frame_id = "base_link";

        transform_stamped.transform.translation.x = x;
        transform_stamped.transform.translation.y = y;
        transform_stamped.transform.translation.z = 0.0;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta);
        transform_stamped.transform.rotation.x = q.x();
        transform_stamped.transform.rotation.y = q.y();
        transform_stamped.transform.rotation.z = q.z();
        transform_stamped.transform.rotation.w = q.w();

        tf_broadcaster->sendTransform(transform_stamped);

        if (!tf_published_) {
            RCLCPP_INFO(get_logger(), "First TF published: odom -> base_link at (%.2f, %.2f)", x, y);
            tf_published_ = true;
        }
    }

    double wheel_radius;
    double wheel_base;
    double ticks_per_revolution_left;
    double ticks_per_revolution_right;
    double left_scale_;      // добавлено
    double right_scale_;     // добавлено
    double encoder_right_prev, encoder_left_prev;
    double x, y, theta;
    rclcpp::Time last_time;
    bool first_message_received;
    bool tf_published_;
    int debug_counter_;
    Eigen::Matrix3d P;
    Eigen::Matrix2d R;
    Eigen::Matrix3d Q;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotOdometry>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

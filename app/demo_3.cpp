#include <ROS2/msg.hpp>
#include <ROS2/rclcpp.hpp>
#include <chrono>
#include <memory>
#include <string>
#include <algorithm>
#include <sim/simulator.hpp>
#include <ROS2/core_functions.hpp>

using namespace std::chrono_literals;
using namespace core_functions;



class LiftDemo : public rclcpp::Node {
public:
    explicit LiftDemo(const std::string& target_room) : Node("lift_demo"), target_room_(target_room) {
        lift_pub_ = create_publisher<std_msgs::msg::Int32>("/lift_request", 10);
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        tag_sub_ = create_subscription<std_msgs::msg::String>(
            "/tag", 10, [this](std_msgs::msg::String::SharedPtr msg) { tag_ = msg->data; });
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, [this](sensor_msgs::msg::LaserScan::SharedPtr msg) { laser_scan_ = *msg; });
        odom_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/odom", 10, [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                current_pose_ = *msg;
                has_odom_ = true;
            });

        timer_ = create_wall_timer(100ms, [this]() { step(); });

    }


private:

    // Battery tuning (percent per second)
    static constexpr double STEP_SECONDS = 0.1;      // matches the 100ms timer
    static constexpr double DRAIN_PER_SEC = 0.3;     // 100% lasts about 5.5 minutes
    static constexpr double CHARGE_PER_SEC = 5.0;    // full recharge in about 20 s
    static constexpr int LOG_EVERY_STEPS = 20;       // log every 2 seconds

    bool in_toilet() const {
        // Toilet tags are WC0A, WC0G, WC1F, WC3A, ...
        return tag_.rfind("WC", 0) == 0;
    }

    void update_battery() {
        if (in_toilet()) {
            battery_ += CHARGE_PER_SEC * STEP_SECONDS;
        }
        else {
            battery_ -= DRAIN_PER_SEC * STEP_SECONDS;
        }
        battery_ = std::max(0.0, std::min(100.0, battery_));

        if (log_counter_ % LOG_EVERY_STEPS == 0) {
            RCLCPP_INFO(get_logger(), "Battery: %.1f%%%s", battery_, in_toilet() ? " (charging)" : "");
        }
    }

    void step() {
        if (!has_odom_) return;

        ++log_counter_;
        update_battery();

        // Flat battery: the robot cannot move unless it is sitting in a toilet recharging
        if (battery_ <= 0.0 && !in_toilet()) {
            if (log_counter_ % LOG_EVERY_STEPS == 0) {
                RCLCPP_WARN(get_logger(), "Battery empty - robot stopped");
            }
            move_robot(cmd_pub_, 0.0, 0.0);
            return;
        }

        if (check_room_arrival(tag_, "LIFT-W-0", get_logger())) {
            request_lift(lift_pub_, 2, lift_requested_, get_logger());
            move_robot(cmd_pub_, 0.0, 0.0);
            return;
        }

        double target_x = 168.0;
        double target_y = 324.0;


        double steering_cmd = 0.0;

        double error = calculate_heading_error(target_x, target_y, current_pose_, steering_cmd, get_logger());
        double angular_vel = calculate_angular_velocity(error);

        int closest_direction = -1;


        double front_clearance = get_front_distance(laser_scan_, closest_direction);

        if (front_clearance < 0.2) {
            if (closest_direction == 1 || closest_direction == 2) {
                angular_vel = -1.0;
                RCLCPP_INFO(get_logger(), "Avoiding RIGHT");
            }
            else if (closest_direction == 14 || closest_direction == 15) {
                angular_vel = 1.0;
                RCLCPP_INFO(get_logger(), "Avoiding LEFT");
            }
            else if (closest_direction == 0) {
                angular_vel = 1.0;
                RCLCPP_INFO(get_logger(), "Avoiding CENTER");
            }
        }

        move_robot(cmd_pub_, .5, angular_vel);
    }

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr lift_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tag_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string target_room_;
    std::string tag_;
    sensor_msgs::msg::LaserScan laser_scan_;
    geometry_msgs::msg::PoseStamped current_pose_;

    bool has_odom_ = false;
    bool lift_requested_ = false;
    double battery_ = 100.0;
    int log_counter_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    std::string goal_room = "SP2010";
    if (argc > 1) {
        goal_room = argv[1];
    }
    auto node = std::make_shared<LiftDemo>(goal_room);
    sim::run(goal_room, "spectra");
    rclcpp::shutdown();
    return 0;
}
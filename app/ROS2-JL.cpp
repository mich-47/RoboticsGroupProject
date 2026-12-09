#include <chrono>
#include <memory>
#include <ROS2/rclcpp.hpp>
#include <sim/simulator.hpp>

using namespace std::chrono_literals;

class SensorMonitor : public rclcpp::Node {
public:
    SensorMonitor() : Node("sensor_monitor") {
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
                scan_ = *msg;
                have_scan_ = true;
            });
        fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            "/fix", 10, [this](sensor_msgs::msg::NavSatFix::SharedPtr msg) { fix_ = *msg; });
        heading_sub_ = create_subscription<std_msgs::msg::Float64>(
            "/heading", 10, [this](std_msgs::msg::Float64::SharedPtr msg) { heading_ = msg->data; });
        tag_sub_ = create_subscription<std_msgs::msg::String>(
            "/tag", 10, [this](std_msgs::msg::String::SharedPtr msg) { tag_ = msg->data; });
        timer_ = create_wall_timer(1s, [this]() { report(); });
    }

private:
    void report() {
        if (!have_scan_) return;
        RCLCPP_INFO(get_logger(), "scan  front %.1f m  left %.1f m  back %.1f m  right %.1f m",
            scan_.ranges[0], scan_.ranges[4], scan_.ranges[8], scan_.ranges[12]);
        RCLCPP_INFO(get_logger(), "gps %.6f, %.6f   heading %.0f deg   tag '%s'",
            fix_.latitude, fix_.longitude, heading_, tag_.c_str());
    }
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tag_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    sensor_msgs::msg::LaserScan scan_;
    sensor_msgs::msg::NavSatFix fix_;
    double heading_ = 0;
    std::string tag_;
    bool have_scan_ = false;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto monitor = std::make_shared<SensorMonitor>();   
    sim::run();  
    rclcpp::shutdown();
    return 0;
}
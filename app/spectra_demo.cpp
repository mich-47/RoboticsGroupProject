#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <ROS2/rclcpp.hpp>
#include <sim/simulator.hpp>
#include <ROS2/msg.hpp>


using namespace std::chrono_literals;

class LiftDemo : public rclcpp::Node {
public:
    LiftDemo() : Node("lift_demo") {
        lift_pub_ = create_publisher<std_msgs::msg::Int32>("/lift_request", 10);
        tag_sub_ = create_subscription<std_msgs::msg::String>(
            "/tag", 10, [this](std_msgs::msg::String::SharedPtr msg) { tag_ = msg->data; });
        fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            "/fix", 10, [this](sensor_msgs::msg::NavSatFix::SharedPtr msg) {
                bool fix = std::isfinite(msg->latitude);
                if (fix != have_fix_) {
                    RCLCPP_INFO(get_logger(), fix ? "GPS fix acquired" : "GPS fix lost (indoors)");
                    have_fix_ = fix;
                }
            });

        timer_ = create_wall_timer(500ms, [this]() { step(); });
    }

    bool take_lift_request(int& floor) {
        if (!haveLiftRequest_) return false;
        floor = liftRequest_;
        haveLiftRequest_ = false;
        return true;
    }

    void trigger_simulator_request(int target_floor) {
        liftRequest_ = target_floor;
        haveLiftRequest_ = true;
    }

private:
    void step() {
        int floor = 0;
        if (take_lift_request(floor)) {
            std_msgs::msg::Int32 request;
            request.data = floor;
            lift_pub_->publish(request);
            RCLCPP_INFO(get_logger(), "Simulator requested lift to floor %d", floor);
        }
    }

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr lift_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tag_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string tag_;
    bool have_fix_ = true;

    bool haveLiftRequest_ = false;
    int liftRequest_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LiftDemo>();
    sim::run("SP2010", "spectra");
    rclcpp::shutdown();
    return 0;
}
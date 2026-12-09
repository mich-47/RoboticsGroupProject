#ifndef CORE_FUNCTIONS_HPP
#define CORE_FUNCTIONS_HPP
#pragma once
#include <algorithm>
#include <any>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>
#include <ROS2/msg.hpp>


#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace core_functions {

    inline double calculate_heading_error(double target_x, double target_y, const geometry_msgs::msg::PoseStamped& current_pose, double& steering_out, rclcpp::Logger logger) {
        double current_x = current_pose.pose.position.x;
        double current_y = current_pose.pose.position.y;
        double dx = target_x - current_x;
        double dy = target_y - current_y;
        double target_rad = std::atan2(dy, dx);
        while (target_rad > M_PI) target_rad -= 2.0 * M_PI;
        while (target_rad < -M_PI) target_rad += 2.0 * M_PI;
        double qz = current_pose.pose.orientation.z;
        double qw = current_pose.pose.orientation.w;
        double current_theta = 2.0 * std::atan2(qz, qw);
        double heading_error = target_rad - current_theta;
        while (heading_error > M_PI) heading_error -= 2.0 * M_PI;
        while (heading_error < -M_PI) heading_error += 2.0 * M_PI;
        steering_out = heading_error;
        RCLCPP_INFO(logger, "Pos: (%.2f, %.2f) | TargetRad: %.2f | CurrentTheta: %.2f | ErrorRad: %.2f",
            current_x, current_y, target_rad, current_theta, heading_error);
        return heading_error;
    }

    inline double calculate_angular_velocity(double heading_error) {
        double gain = 3.0;
        return std::clamp(-(heading_error / M_PI) * gain, -1.0, 1.0);  
    }
    
    inline double get_front_distance(const sensor_msgs::msg::LaserScan& laser_scan, int& closest_idx_out) {
        closest_idx_out = -1;

        if (laser_scan.ranges.size() < 16) {
            return 999.0;
        }

        double min_dist = 999.0;
        int indices_to_check[] = { 14, 15, 0, 1, 2 };

        for (int idx : indices_to_check) {
            float range = laser_scan.ranges[idx];

            if (range >= laser_scan.range_min && range <= laser_scan.range_max) {
                if (range < min_dist) {
                    min_dist = range;
                    closest_idx_out = idx;
                }
            }
        }

        return min_dist;
    }

    inline bool check_room_arrival(const std::string& current_tag, const std::string& expected_room, rclcpp::Logger logger) {
        if (!current_tag.empty() && current_tag == expected_room) {
            RCLCPP_INFO(logger, "Arrived in correct room: '%s'! Stopping.", expected_room.c_str());
            return true;
        }
        return false;
    }

    inline void move_robot(rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub, double linear, double angular) {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = linear;
        cmd.angular.z = angular;
        cmd_pub->publish(cmd);
    }

    inline void request_lift(rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr lift_pub, int floor_number, bool& lift_requested_flag, rclcpp::Logger logger) {
        if (!lift_requested_flag) {
            std_msgs::msg::Int32 lift_msg;
            lift_msg.data = floor_number;
            lift_pub->publish(lift_msg);
            RCLCPP_INFO(logger, "Lift called! Requesting floor: %d", floor_number);
            lift_requested_flag = true;
        }
    }

} // namespace core_functions

#endif // CORE_FUNCTIONS_HPP
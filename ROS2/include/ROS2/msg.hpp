#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#define ROS_MSG_PTRS(Name) \
    using SharedPtr = std::shared_ptr<Name>; \
    using ConstSharedPtr = std::shared_ptr<const Name>;

namespace builtin_interfaces::msg {
struct Time {
    int32_t sec = 0;
    uint32_t nanosec = 0;
    ROS_MSG_PTRS(Time)
};
}

namespace std_msgs::msg {
struct Header {
    builtin_interfaces::msg::Time stamp;
    std::string frame_id;
    ROS_MSG_PTRS(Header)
};
struct String {
    std::string data;
    ROS_MSG_PTRS(String)
};
struct Float64 {
    double data = 0.0;
    ROS_MSG_PTRS(Float64)
};
struct Int32 {
    int32_t data = 0;
    ROS_MSG_PTRS(Int32)
};
struct Bool {
    bool data = false;
    ROS_MSG_PTRS(Bool)
};
}

namespace geometry_msgs::msg {
struct Vector3 {
    double x = 0, y = 0, z = 0;
    ROS_MSG_PTRS(Vector3)
};
struct Point {
    double x = 0, y = 0, z = 0;
    ROS_MSG_PTRS(Point)
};
struct Quaternion {
    double x = 0, y = 0, z = 0, w = 1;
    ROS_MSG_PTRS(Quaternion)
};
struct Pose {
    Point position;
    Quaternion orientation;
    ROS_MSG_PTRS(Pose)
};
struct PoseStamped {
    std_msgs::msg::Header header;
    Pose pose;
    ROS_MSG_PTRS(PoseStamped)
};
struct Twist {
    Vector3 linear;    
    Vector3 angular;   
    ROS_MSG_PTRS(Twist)
};
}

namespace sensor_msgs::msg {
    struct LaserScan {
        std_msgs::msg::Header header;
        float angle_min = 0, angle_max = 0, angle_increment = 0;
        float time_increment = 0, scan_time = 0;
        float range_min = 0, range_max = 0;
        std::vector<float> ranges;
        std::vector<float> intensities;
        ROS_MSG_PTRS(LaserScan)
    };

    struct NavSatStatus {
        static constexpr int8_t STATUS_NO_FIX = -1;
        static constexpr int8_t STATUS_FIX = 0;
        static constexpr int8_t STATUS_SBAS_FIX = 1;
        static constexpr int8_t STATUS_GBAS_FIX = 2;
        static constexpr uint16_t SERVICE_GPS = 1;
        int8_t status = STATUS_NO_FIX;
        uint16_t service = 0;
        ROS_MSG_PTRS(NavSatStatus)
    };

    struct NavSatFix {
        static constexpr uint8_t COVARIANCE_TYPE_UNKNOWN = 0;
        static constexpr uint8_t COVARIANCE_TYPE_APPROXIMATED = 1;
        static constexpr uint8_t COVARIANCE_TYPE_DIAGONAL_KNOWN = 2;
        static constexpr uint8_t COVARIANCE_TYPE_KNOWN = 3;
        std_msgs::msg::Header header;
        NavSatStatus status;
        double latitude = 0, longitude = 0, altitude = 0;
        std::array<double, 9> position_covariance{};
        uint8_t position_covariance_type = COVARIANCE_TYPE_UNKNOWN;
        ROS_MSG_PTRS(NavSatFix)
    };
}
namespace custom_robot_msgs::msg {
    struct LiftControl {
        static constexpr uint8_t COMMAND_IDLE = 0;
        static constexpr uint8_t COMMAND_CALL = 1;
        static constexpr uint8_t COMMAND_OPEN_DOORS = 2;
        static constexpr uint8_t COMMAND_CLOSE_DOORS = 3;

        std_msgs::msg::Header header;
        std::string lift_name;
        int32_t target_floor = 0;
        uint8_t command = COMMAND_IDLE;
        ROS_MSG_PTRS(LiftControl)
    };

    struct LiftStatus {
        static constexpr uint8_t STATE_MOVING = 0;
        static constexpr uint8_t STATE_ARRIVED = 1;
        static constexpr uint8_t STATE_DOORS_OPEN = 2;
        static constexpr uint8_t STATE_DOORS_CLOSED = 3; //overly comples, leave doors open

        std_msgs::msg::Header header;
        std::string lift_name;
        int32_t current_floor = 0;
        uint8_t state = STATE_MOVING;
        bool doors_is_open = false;
        ROS_MSG_PTRS(LiftStatus)
    };
}



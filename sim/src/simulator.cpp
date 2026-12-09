#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <algorithm>
using std::min;
using std::max;
#include <objidl.h>
#include <gdiplus.h>
#pragma comment(lib, "gdiplus.lib")
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <ROS2/msg.hpp>
#include <ROS2/rclcpp.hpp>
#include <sim/simulator.hpp>
#include "level_mask.hpp"

#ifndef SIM_ASSETS_DIR
#define SIM_ASSETS_DIR "assets"
#endif

namespace sim {
    namespace {

        const double PI = 3.14159265358979323846;

        const double MAX_LINEAR_MPS = 20.0;
        const double MAX_ANGULAR_RPS = 2.0;
        const double KEYBOARD_ANGULAR = 1.5;
        const double CMD_TIMEOUT_S = 0.5;
        const double LIFT_TRAVEL_S = 3.0;

        constexpr int NUM_BEAMS = 16;
        const double SCAN_NOISE_M = 0.05;
        const double GPS_NOISE_M = 1.5;
        const double COMPASS_NOISE_DEG = 2.0;
        const double TAG_MISS_PROB = 0.10;

        const double SCAN_PERIOD_S = 0.1, GPS_PERIOD_S = 1.0, COMPASS_PERIOD_S = 0.1, TAG_PERIOD_S = 0.2;

        const int GREEN_MARGIN = 8;

        struct Zone {
            std::string kind;
            std::string name;
            std::string tag;
            std::string id;
            double x = 0, y = 0, r = 0;
            bool visited = false;
        };

        struct Rect { double x0, y0, x1, y1; };
        struct Circle { double x, y, r; };

        struct Level {
            std::string name;
            bool indoor = false;
            int floor = 0;
            std::vector<Zone> zones;
            std::vector<Rect> stairs;
            std::vector<Circle> hazards;
            std::vector<Circle> safes;
            double startX = 150, startY = 320, startHeading = 0;
            double lat0 = 51.7580, lon0 = -0.2480;
            double mpp = 0.5;
            double originX = 0, originY = 0;
            double northDeg = 0;
            double radiusM = 1.0;
            double scanRangeM = 30.0;
            double keyboardSpeed = 10.0;
            int w = 1000, h = 700;
            HBITMAP bg = nullptr;
            HBITMAP tint = nullptr;
            std::vector<unsigned char> mask;
        };

        std::vector<Level> g_levels;
        int g_cur = 0;

        Level& cur() { return g_levels[(size_t)g_cur]; }
        double radius_px() { return std::max(1.0, cur().radiusM / cur().mpp); }

        std::string pretty(std::string s) {
            std::replace(s.begin(), s.end(), '_', ' ');
            return s;
        }

        bool file_exists(const std::string& f) {
            std::ifstream in(f);
            return (bool)in;
        }

        bool load_level_text(const std::string& file, Level& lv) {
            std::ifstream in(file);
            if (!in) return false;
            std::string line;
            int count = 0;
            auto add_zone = [&](const std::string& kind, const std::string& name, std::string tag,
                const std::string& id, double x, double y, double r) {
                    ++count;
                    if (tag.empty()) {
                        if (lv.indoor) {
                            tag = name;
                        }
                        else {
                            char buf[16];
                            std::snprintf(buf, sizeof(buf), "T%02d", count);
                            tag = buf;
                        }
                    }
                    Zone z;
                    z.kind = kind; z.name = name; z.tag = tag; z.id = id;
                    z.x = x; z.y = y; z.r = r;
                    lv.zones.push_back(z);
                };
            while (std::getline(in, line)) {
                size_t hash = line.find('#');
                if (hash != std::string::npos) line.erase(hash);
                std::istringstream ss(line);
                std::string cmd;
                if (!(ss >> cmd)) continue;
                if (cmd == "mode") {
                    std::string m; ss >> m;
                    lv.indoor = (m == "indoor");
                }
                else if (cmd == "floor") {
                    ss >> lv.floor;
                }
                else if (cmd == "metres_per_pixel") {
                    ss >> lv.mpp;
                }
                else if (cmd == "origin_px") {
                    ss >> lv.originX >> lv.originY;
                }
                else if (cmd == "north_deg") {
                    ss >> lv.northDeg;
                }
                else if (cmd == "robot_radius_m") {
                    ss >> lv.radiusM;
                }
                else if (cmd == "scan_range_m") {
                    ss >> lv.scanRangeM;
                }
                else if (cmd == "keyboard_speed") {
                    ss >> lv.keyboardSpeed;
                }
                else if (cmd == "start") {
                    ss >> lv.startX >> lv.startY >> lv.startHeading;
                }
                else if (cmd == "gps_origin") {
                    ss >> lv.lat0 >> lv.lon0;
                }
                else if (cmd == "stairs") {
                    Rect r{ 0, 0, 0, 0 };
                    ss >> r.x0 >> r.y0 >> r.x1 >> r.y1;
                    lv.stairs.push_back(r);
                }
                else if (cmd == "hazard") {
                    Circle c{ 0, 0, 0 };
                    ss >> c.x >> c.y >> c.r;
                    lv.hazards.push_back(c);
                }
                else if (cmd == "safe") {
                    Circle c{ 0, 0, 0 };
                    ss >> c.x >> c.y >> c.r;
                    lv.safes.push_back(c);
                }
                else if (cmd == "room") {
                    std::string n, tag; double x = 0, y = 0, r = 0;
                    ss >> n >> x >> y >> r >> tag;
                    add_zone("room", n, tag, "", x, y, r);
                }
                else if (cmd == "place") {
                    std::string kind, n, tag; double x = 0, y = 0, r = 0;
                    ss >> kind >> n >> x >> y >> r >> tag;
                    add_zone(kind, n, tag, "", x, y, r);
                }
                else if (cmd == "lift") {
                    std::string id, tag; double x = 0, y = 0, r = 0;
                    ss >> id >> x >> y >> r >> tag;
                    add_zone("lift", "Lift_" + id, tag, id, x, y, r);
                }
            }
            if (lv.mpp <= 0) lv.mpp = 0.5;
            return true;
        }

        void apply_patches(Level& lv) {
            auto at = [&](int x, int y) -> unsigned char& { return lv.mask[(size_t)y * lv.w + x]; };
            for (const Rect& r : lv.stairs)
                for (int y = std::max(0, (int)r.y0); y <= std::min(lv.h - 1, (int)r.y1); ++y)
                    for (int x = std::max(0, (int)r.x0); x <= std::min(lv.w - 1, (int)r.x1); ++x)
                        at(x, y) = CELL_DANGER;
            for (const Circle& c : lv.hazards)
                for (int y = std::max(0, (int)(c.y - c.r)); y <= std::min(lv.h - 1, (int)(c.y + c.r)); ++y)
                    for (int x = std::max(0, (int)(c.x - c.r)); x <= std::min(lv.w - 1, (int)(c.x + c.r)); ++x)
                        if (std::hypot(x - c.x, y - c.y) <= c.r) at(x, y) = CELL_DANGER;
            for (const Circle& c : lv.safes)
                for (int y = std::max(0, (int)(c.y - c.r)); y <= std::min(lv.h - 1, (int)(c.y + c.r)); ++y)
                    for (int x = std::max(0, (int)(c.x - c.r)); x <= std::min(lv.w - 1, (int)(c.x + c.r)); ++x)
                        if (std::hypot(x - c.x, y - c.y) <= c.r) at(x, y) = CELL_FREE;
        }

        bool load_level_image(const std::string& file, Level& lv) {
            std::wstring wide(file.begin(), file.end());
            Gdiplus::GdiplusStartupInput startup;
            ULONG_PTR token = 0;
            Gdiplus::GdiplusStartup(&token, &startup, nullptr);
            bool ok = false;
            {
                Gdiplus::Bitmap image(wide.c_str());
                if (image.GetLastStatus() == Gdiplus::Ok) {
                    int w = (int)image.GetWidth(), h = (int)image.GetHeight();
                    lv.w = w;
                    lv.h = h;
                    Gdiplus::Rect rect(0, 0, w, h);
                    Gdiplus::BitmapData src;
                    image.LockBits(&rect, Gdiplus::ImageLockModeRead, PixelFormat32bppARGB, &src);
                    const unsigned char* px = (const unsigned char*)src.Scan0;
                    int stride = src.Stride;

                    if (lv.indoor) classify_indoor(px, w, h, stride, lv.mask);
                    else           classify_outdoor(px, w, h, stride, GREEN_MARGIN, lv.mask);
                    apply_patches(lv);

                    Gdiplus::Bitmap tint(w, h, PixelFormat32bppARGB);
                    Gdiplus::BitmapData dst;
                    tint.LockBits(&rect, Gdiplus::ImageLockModeWrite, PixelFormat32bppARGB, &dst);
                    for (int y = 0; y < h; ++y) {
                        const BYTE* s = (const BYTE*)px + (size_t)y * stride;
                        BYTE* d = (BYTE*)dst.Scan0 + (size_t)y * dst.Stride;
                        for (int x = 0; x < w; ++x) {
                            unsigned char m = lv.mask[(size_t)y * w + x];
                            BYTE b = s[4 * x], g = s[4 * x + 1], r = s[4 * x + 2];
                            if (m == CELL_DANGER) { b = 60;  g = 60;  r = 255; }
                            else if (m == CELL_SOLID) { if (lv.indoor) { b = g = r = 90; } else { b = 140; g = 140; r = 255; } }
                            d[4 * x] = b; d[4 * x + 1] = g; d[4 * x + 2] = r; d[4 * x + 3] = 255;
                        }
                    }
                    image.UnlockBits(&src);
                    tint.UnlockBits(&dst);

                    image.GetHBITMAP(Gdiplus::Color(255, 255, 255), &lv.bg);
                    tint.GetHBITMAP(Gdiplus::Color(255, 255, 255), &lv.tint);
                    ok = (lv.bg != nullptr);
                }
            }
            Gdiplus::GdiplusShutdown(token);
            return ok;
        }

        void pixel_to_latlon(const Level& lv, double px, double py, double& lat, double& lon) {
            const double METRES_PER_DEGREE = 111320.0;
            double east_m = px * lv.mpp;
            double south_m = py * lv.mpp;
            lat = lv.lat0 - south_m / METRES_PER_DEGREE;
            lon = lv.lon0 + east_m / (METRES_PER_DEGREE * std::cos(lv.lat0 * PI / 180.0));
        }

        void write_directory(const std::string& file) {
            std::ofstream out(file);
            if (!out) return;
            out << std::fixed << std::setprecision(6);
            if (!g_levels.empty() && g_levels[0].indoor) {
                out << "tag,name,kind,floor,x_m,y_m\n";
                out << std::setprecision(2);
                for (const Level& lv : g_levels)
                    for (const Zone& z : lv.zones) {
                        double xm = (z.x - lv.originX) * lv.mpp;
                        double ym = (lv.originY - z.y) * lv.mpp;
                        out << z.tag << "," << pretty(z.name) << "," << z.kind << "," << lv.floor
                            << "," << xm << "," << ym << "\n";
                    }
            }
            else {
                out << "tag,name,latitude,longitude\n";
                for (const Level& lv : g_levels)
                    for (const Zone& z : lv.zones) {
                        double lat, lon;
                        pixel_to_latlon(lv, z.x, z.y, lat, lon);
                        out << z.tag << "," << pretty(z.name) << "," << lat << "," << lon << "\n";
                    }
            }
        }

        HWND g_hwnd = nullptr;
        int g_imgW = 1000, g_imgH = 700;
        int g_winW = 1000, g_winH = 700;
        double g_scale = 1.0;
        bool g_showHazards = false;
        bool g_showRays = true;
        bool g_restart = false;
        int g_keyLift = -1;
        int g_clickCount = 0;

        struct Robot {
            double x = 0, y = 0, theta = 0;
            bool dead = false;
            std::string cause;
        };

        unsigned char cell_at(const Level& lv, double x, double y) {
            int ix = (int)std::floor(x), iy = (int)std::floor(y);
            if (ix < 0 || iy < 0 || ix >= lv.w || iy >= lv.h) return CELL_SOLID;
            if (lv.mask.empty()) return CELL_FREE;
            return lv.mask[(size_t)iy * lv.w + ix];
        }

        bool solid_px(double x, double y) { return cell_at(cur(), x, y) == CELL_SOLID; }

        bool free_at(double x, double y) {
            double r = radius_px();
            return !solid_px(x, y) &&
                !solid_px(x + r, y) && !solid_px(x - r, y) &&
                !solid_px(x, y + r) && !solid_px(x, y - r);
        }

        bool safe_at(double x, double y) {
            return free_at(x, y) && cell_at(cur(), x, y) != CELL_DANGER;
        }

        bool nearest_safe(double& x, double& y) {
            if (safe_at(x, y)) return true;
            for (int d = 1; d < 300; ++d)
                for (int dy = -d; dy <= d; ++dy)
                    for (int dx = -d; dx <= d; ++dx) {
                        if (std::max(std::abs(dx), std::abs(dy)) != d) continue;
                        if (safe_at(x + dx, y + dy)) { x += dx; y += dy; return true; }
                    }
            return false;
        }

        void move_robot(Robot& r, const geometry_msgs::msg::Twist& cmd, double dt) {
            if (r.dead) return;
            double v = std::clamp(cmd.linear.x, -MAX_LINEAR_MPS, MAX_LINEAR_MPS) / cur().mpp;
            double w = std::clamp(cmd.angular.z, -MAX_ANGULAR_RPS, MAX_ANGULAR_RPS);
            r.theta -= w * dt;

            double dist = std::fabs(v) * dt;
            int steps = std::max(1, (int)std::ceil(dist));
            double sdt = dt / steps;
            for (int i = 0; i < steps; ++i) {
                double nx = r.x + v * std::cos(r.theta) * sdt;
                double ny = r.y + v * std::sin(r.theta) * sdt;
                if (free_at(nx, ny)) { r.x = nx; r.y = ny; }
                else if (free_at(nx, r.y))    r.x = nx;
                else if (free_at(r.x, ny))    r.y = ny;
                else break;
            }
        }

        void check_hazard(Robot& r) {
            if (r.dead) return;
            const Level& lv = cur();
            if (cell_at(lv, r.x, r.y) != CELL_DANGER) return;
            bool onStairs = false;
            for (const Rect& s : lv.stairs)
                if (r.x >= s.x0 && r.x <= s.x1 && r.y >= s.y0 && r.y <= s.y1) onStairs = true;
            r.dead = true;
            r.cause = onStairs ? "fell down the stairs" : "fell through a hole in the floor";
            std::cout << "ROBOT DESTROYED: " << r.cause << " (floor " << lv.floor << "). Press R to restart.\n";
        }

        double cast_ray(const Level& lv, double ox, double oy, double angle, double maxPx) {
            const double step = 0.5;
            double dx = std::cos(angle), dy = std::sin(angle);
            for (double d = 0; d < maxPx; d += step)
                if (cell_at(lv, ox + d * dx, oy + d * dy) != CELL_FREE) return d;
            return maxPx;
        }

        std::array<double, NUM_BEAMS> beam_ranges_px(const Robot& r) {
            const Level& lv = cur();
            std::array<double, NUM_BEAMS> out{};
            double maxPx = lv.scanRangeM / lv.mpp;
            double rad = radius_px();
            for (int i = 0; i < NUM_BEAMS; ++i) {
                double alpha = i * 2.0 * PI / NUM_BEAMS;
                double a = r.theta - alpha;
                out[i] = cast_ray(lv, r.x + rad * std::cos(a), r.y + rad * std::sin(a), a, maxPx);
            }
            return out;
        }

        const Zone* zone_at(const Level& lv, double x, double y, const std::string& kind = "") {
            const Zone* hit = nullptr;
            double best = 1e18;
            for (const Zone& z : lv.zones) {
                if (!kind.empty() && z.kind != kind) continue;
                double d = std::hypot(x - z.x, y - z.y);
                if (d <= z.r && d < best) { best = d; hit = &z; }
            }
            return hit;
        }

        class SimNode : public rclcpp::Node {
        public:
            explicit SimNode(const Robot& robot)
                : rclcpp::Node("simulator"), robot_(robot), rng_(12345) {
                scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);
                fix_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/fix", 10);
                heading_pub_ = create_publisher<std_msgs::msg::Float64>("/heading", 10);
                tag_pub_ = create_publisher<std_msgs::msg::String>("/tag", 10);
                odom_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/odom", 10);

                cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
                    "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
                        cmd_ = *m;
                        cmdTime_ = now().seconds();
                        haveCmd_ = true;
                    });
                lift_sub_ = create_subscription<std_msgs::msg::Int32>(
                    "/lift_request", 10, [this](std_msgs::msg::Int32::SharedPtr m) {
                        liftRequest_ = m->data;
                        haveLiftRequest_ = true;
                    });

                create_wall_timer(std::chrono::duration<double>(SCAN_PERIOD_S), [this]() { publish_scan(); });
                create_wall_timer(std::chrono::duration<double>(GPS_PERIOD_S), [this]() { publish_fix(); });
                create_wall_timer(std::chrono::duration<double>(COMPASS_PERIOD_S), [this]() { publish_heading(); });
                create_wall_timer(std::chrono::duration<double>(TAG_PERIOD_S), [this]() { publish_tag(); });
                create_wall_timer(std::chrono::duration<double>(0.1), [this]() { publish_odom(); });
            }

            bool command_active() const { return haveCmd_ && now().seconds() - cmdTime_ <= CMD_TIMEOUT_S; }
            geometry_msgs::msg::Twist current_command() const {
                return command_active() ? cmd_ : geometry_msgs::msg::Twist();
            }
            bool take_lift_request(int& floor) {
                if (!haveLiftRequest_) return false;
                floor = liftRequest_;
                haveLiftRequest_ = false;
                return true;
            }

        private:
            double gauss(double sigma) { return std::normal_distribution<double>(0.0, sigma)(rng_); }
            double uniform() { return std::uniform_real_distribution<double>(0.0, 1.0)(rng_); }

            void publish_odom() {
                if (robot_.dead) return;
                geometry_msgs::msg::PoseStamped out;
                out.header.stamp = now().to_msg();
                out.header.frame_id = "map";
                out.pose.position.x = robot_.x;
                out.pose.position.y = robot_.y;
                out.pose.position.z = 0.0;

                out.pose.orientation.w = std::cos(robot_.theta / 2.0);
                out.pose.orientation.x = 0.0;
                out.pose.orientation.y = 0.0;
                out.pose.orientation.z = std::sin(robot_.theta / 2.0);

                odom_pub_->publish(out);
            }

            void publish_scan() {
                if (robot_.dead) return;
                const Level& lv = cur();
                sensor_msgs::msg::LaserScan out;
                out.header.stamp = now().to_msg();
                out.header.frame_id = "base_link";
                out.angle_min = 0.0f;
                out.angle_increment = (float)(2.0 * PI / NUM_BEAMS);
                out.angle_max = (float)(2.0 * PI - out.angle_increment);
                out.scan_time = (float)SCAN_PERIOD_S;
                out.range_min = 0.02f;
                out.range_max = (float)lv.scanRangeM;

                double maxPx = lv.scanRangeM / lv.mpp;
                auto px = beam_ranges_px(robot_);
                for (int i = 0; i < NUM_BEAMS; ++i) {
                    if (px[i] >= maxPx - 1e-9) {
                        out.ranges.push_back(std::numeric_limits<float>::infinity());
                    }
                    else {
                        double metres = px[i] * lv.mpp + gauss(SCAN_NOISE_M);
                        out.ranges.push_back((float)std::max((double)out.range_min, metres));
                    }
                }
                scan_pub_->publish(out);
            }

            void publish_fix() {
                if (robot_.dead) return;
                const Level& lv = cur();
                sensor_msgs::msg::NavSatFix out;
                out.header.stamp = now().to_msg();
                out.header.frame_id = "gps";
                if (lv.indoor) {
                    out.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
                    out.latitude = std::numeric_limits<double>::quiet_NaN();
                    out.longitude = std::numeric_limits<double>::quiet_NaN();
                    out.altitude = std::numeric_limits<double>::quiet_NaN();
                    fix_pub_->publish(out);
                    return;
                }
                double east_err_m = gauss(GPS_NOISE_M);
                double north_err_m = gauss(GPS_NOISE_M);
                double px = robot_.x + east_err_m / lv.mpp;
                double py = robot_.y - north_err_m / lv.mpp;

                out.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
                out.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
                pixel_to_latlon(lv, px, py, out.latitude, out.longitude);
                out.altitude = 0.0;
                out.position_covariance[0] = GPS_NOISE_M * GPS_NOISE_M;
                out.position_covariance[4] = GPS_NOISE_M * GPS_NOISE_M;
                out.position_covariance[8] = 4.0 * GPS_NOISE_M * GPS_NOISE_M;
                out.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
                fix_pub_->publish(out);
            }

            void publish_heading() {
                if (robot_.dead) return;
                double bearing = std::atan2(std::cos(robot_.theta), -std::sin(robot_.theta)) * 180.0 / PI;
                bearing += cur().northDeg + gauss(COMPASS_NOISE_DEG);
                bearing = std::fmod(bearing + 720.0, 360.0);
                std_msgs::msg::Float64 out;
                out.data = bearing;
                heading_pub_->publish(out);
            }

            void publish_tag() {
                if (robot_.dead) return;
                const Zone* hit = zone_at(cur(), robot_.x, robot_.y);
                std_msgs::msg::String out;
                if (hit && uniform() >= TAG_MISS_PROB) out.data = hit->tag;
                tag_pub_->publish(out);
            }

            const Robot& robot_;
            std::mt19937 rng_;

            rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
            rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
            rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tag_pub_;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr odom_pub_;
            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
            rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr lift_sub_;

            geometry_msgs::msg::Twist cmd_;
            double cmdTime_ = 0;
            bool haveCmd_ = false;
            int liftRequest_ = 0;
            bool haveLiftRequest_ = false;
        };

        LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
            switch (msg) {
            case WM_DESTROY:
                PostQuitMessage(0);
                return 0;
            case WM_ERASEBKGND:
                return 1;
            case WM_KEYDOWN:
                if (!(lp & (1 << 30))) {
                    if (wp == 'G') g_showHazards = !g_showHazards;
                    if (wp == 'S') g_showRays = !g_showRays;
                    if (wp == 'R') g_restart = true;
                    if (wp >= '0' && wp <= '9') g_keyLift = (int)(wp - '0');
                }
                return 0;
            case WM_LBUTTONDOWN: {
                int mx = (short)LOWORD(lp), my = (short)HIWORD(lp);
                std::cout << "room new_room_" << g_clickCount++ << " "
                    << (int)(mx / g_scale) << " " << (int)(my / g_scale) << " 22\n";
                return 0;
            }
            }
            return DefWindowProcA(hwnd, msg, wp, lp);
        }

        bool keyboard_command(geometry_msgs::msg::Twist& cmd) {
            if (GetForegroundWindow() != g_hwnd) return false;
            double speed = cur().keyboardSpeed;
            bool any = false;
            if (GetAsyncKeyState(VK_UP) & 0x8000) { cmd.linear.x += speed;            any = true; }
            if (GetAsyncKeyState(VK_DOWN) & 0x8000) { cmd.linear.x -= speed;            any = true; }
            if (GetAsyncKeyState(VK_LEFT) & 0x8000) { cmd.angular.z += KEYBOARD_ANGULAR; any = true; }
            if (GetAsyncKeyState(VK_RIGHT) & 0x8000) { cmd.angular.z -= KEYBOARD_ANGULAR; any = true; }
            return any;
        }

        struct Hud {
            double time = 0;
            std::string where;
            std::string goal;
            std::string cmd;
            std::string warning;
        };

        void draw(const Robot& r, const std::array<double, NUM_BEAMS>& rangesPx, const Hud& hud,
            const std::string& goal) {
            const Level& lv = cur();
            auto S = [](double v) { return (int)(v * g_scale); };

            HDC hdc = GetDC(g_hwnd);
            HDC mem = CreateCompatibleDC(hdc);
            HBITMAP bmp = CreateCompatibleBitmap(hdc, g_winW, g_winH);
            HGDIOBJ oldBmp = SelectObject(mem, bmp);

            RECT full{ 0, 0, g_winW, g_winH };
            FillRect(mem, &full, (HBRUSH)GetStockObject(WHITE_BRUSH));

            HBITMAP bgNow = (g_showHazards && lv.tint) ? lv.tint : lv.bg;
            if (bgNow) {
                HDC bg = CreateCompatibleDC(hdc);
                HGDIOBJ oldBg = SelectObject(bg, bgNow);
                SetStretchBltMode(mem, HALFTONE);
                SetBrushOrgEx(mem, 0, 0, nullptr);
                StretchBlt(mem, 0, 0, S(lv.w), S(lv.h), bg, 0, 0, lv.w, lv.h, SRCCOPY);
                SelectObject(bg, oldBg);
                DeleteDC(bg);
            }

            HPEN roomPen = CreatePen(PS_SOLID, 1, RGB(140, 60, 200));
            HPEN placePen = CreatePen(PS_SOLID, 1, RGB(0, 150, 150));
            HPEN liftPen = CreatePen(PS_SOLID, 2, RGB(0, 110, 220));
            HPEN visitedPen = CreatePen(PS_SOLID, 2, RGB(0, 170, 60));
            HPEN goalPen = CreatePen(PS_SOLID, 2, RGB(220, 0, 0));
            HPEN headPen = CreatePen(PS_SOLID, 2, RGB(0, 0, 0));
            HPEN rayHitPen = CreatePen(PS_SOLID, 1, RGB(230, 0, 0));
            HPEN rayClearPen = CreatePen(PS_SOLID, 1, RGB(0, 150, 230));
            HBRUSH body = CreateSolidBrush(r.dead ? RGB(120, 0, 0) : RGB(0, 90, 255));
            HGDIOBJ oldPen = SelectObject(mem, roomPen);
            HGDIOBJ oldBrush = SelectObject(mem, GetStockObject(NULL_BRUSH));
            SetBkMode(mem, TRANSPARENT);

            for (const Zone& z : lv.zones) {
                bool isGoal = !goal.empty() && (pretty(z.name) == goal || z.tag == goal);
                HPEN pen = z.kind == "lift" ? liftPen : (z.kind == "room" ? roomPen : placePen);
                SelectObject(mem, isGoal ? goalPen : (z.visited ? visitedPen : pen));
                Ellipse(mem, S(z.x - z.r), S(z.y - z.r), S(z.x + z.r), S(z.y + z.r));
                if (isGoal || z.visited) {
                    std::string label = pretty(z.name);
                    TextOutA(mem, S(z.x + z.r) + 4, S(z.y) - 8, label.c_str(), (int)label.size());
                }
            }

            if (g_showRays && !r.dead) {
                double maxPx = lv.scanRangeM / lv.mpp;
                double rad = radius_px();
                for (int i = 0; i < NUM_BEAMS; ++i) {
                    double a = r.theta - i * 2.0 * PI / NUM_BEAMS;
                    double ox = r.x + rad * std::cos(a), oy = r.y + rad * std::sin(a);
                    double d = rangesPx[i];
                    SelectObject(mem, d < maxPx ? rayHitPen : rayClearPen);
                    MoveToEx(mem, S(ox), S(oy), nullptr);
                    LineTo(mem, S(ox + d * std::cos(a)), S(oy + d * std::sin(a)));
                }
            }

            int cx = S(r.x), cy = S(r.y);
            int rr = std::max(3, S(radius_px()));
            SelectObject(mem, GetStockObject(BLACK_PEN));
            SelectObject(mem, body);
            Ellipse(mem, cx - rr, cy - rr, cx + rr, cy + rr);
            SelectObject(mem, headPen);
            MoveToEx(mem, cx, cy, nullptr);
            LineTo(mem, cx + (int)((rr + 4) * std::cos(r.theta)),
                cy + (int)((rr + 4) * std::sin(r.theta)));

            std::ostringstream l1;
            l1 << std::fixed << std::setprecision(1) << "Time: " << hud.time << " s";
            if (lv.indoor) l1 << "    Floor: " << lv.floor;
            l1 << "    Position (map px): (" << (int)r.x << ", " << (int)r.y << ")";
            std::string help = lv.indoor
                ? "Arrows: drive  0-4: lift (in a lift)  R: restart  G: danger zones  S: rays  Click: print a room line"
                : "Arrows: drive  R: restart  G: blocked areas  S: sensor rays  Click: print a room line";
            std::string lines[6] = { hud.warning, l1.str(), hud.where, hud.goal, hud.cmd, help };

            SetBkMode(mem, OPAQUE);
            int y = 8;
            for (int i = 0; i < 6; ++i) {
                if (lines[i].empty()) continue;
                if (i == 0) { SetBkColor(mem, RGB(200, 0, 0)); SetTextColor(mem, RGB(255, 255, 255)); }
                else { SetBkColor(mem, RGB(255, 255, 255)); SetTextColor(mem, RGB(0, 0, 0)); }
                TextOutA(mem, 8, y, lines[i].c_str(), (int)lines[i].size());
                y += 18;
            }

            BitBlt(hdc, 0, 0, g_winW, g_winH, mem, 0, 0, SRCCOPY);

            SelectObject(mem, oldPen);
            SelectObject(mem, oldBrush);
            SelectObject(mem, oldBmp);
            DeleteObject(roomPen); DeleteObject(placePen); DeleteObject(liftPen);
            DeleteObject(visitedPen); DeleteObject(goalPen); DeleteObject(headPen);
            DeleteObject(rayHitPen); DeleteObject(rayClearPen); DeleteObject(body);
            DeleteObject(bmp);
            DeleteDC(mem);
            ReleaseDC(g_hwnd, hdc);
        }

        struct Trip {
            bool active = false;
            double left = 0;
            int toLevel = 0;
            std::string liftId;
        };

        int find_goal_level(const std::string& goal) {
            if (goal.empty()) return -1;
            for (size_t i = 0; i < g_levels.size(); ++i)
                for (const Zone& z : g_levels[i].zones)
                    if (z.tag == goal || pretty(z.name) == goal) return (int)i;
            return -1;
        }

        void place_robot_at_start(Robot& robot) {
            g_cur = 0;
            const Level& lv = cur();
            robot = Robot();
            robot.x = lv.startX;
            robot.y = lv.startY;
            robot.theta = lv.startHeading * PI / 180.0;
            if (!nearest_safe(robot.x, robot.y))
                std::cout << "Warning: could not find a safe start point.\n";
        }

    }

    void run(const std::string& goal, const std::string& world) {
        std::string dir = SIM_ASSETS_DIR;
        std::vector<std::string> names;
        if (world == "spectra") {
            for (int i = 0; i < 10; ++i) {
                std::string n = "spectra" + std::to_string(i);
                if (file_exists(dir + "/" + n + ".txt")) names.push_back(n);
            }
        }
        else {
            names.push_back(world);
        }

        g_levels.clear();
        g_levels.reserve(names.size());
        for (const std::string& n : names) {
            g_levels.emplace_back();
            Level& lv = g_levels.back();
            lv.name = n;
            if (!load_level_text(dir + "/" + n + ".txt", lv))
                std::cout << "Could not open " << dir << "/" << n << ".txt\n";
            if (!load_level_image(dir + "/" + n + ".png", lv) && !load_level_image(dir + "/" + n + ".bmp", lv))
                std::cout << "Could not open " << n << ".png or " << n << ".bmp in " << dir << "\n";
        }
        if (g_levels.empty()) {
            std::cout << "No levels found for world \"" << world << "\" in " << dir << "\n";
            return;
        }

        write_directory(dir + (world == "campus" ? "/room_directory.csv" : "/room_directory_" + world + ".csv"));

        int goalLevel = find_goal_level(goal);
        if (!goal.empty() && goalLevel < 0)
            std::cout << "Goal \"" << goal << "\" is not in the level files\n";

        g_imgW = 0; g_imgH = 0;
        for (const Level& lv : g_levels) { g_imgW = std::max(g_imgW, lv.w); g_imgH = std::max(g_imgH, lv.h); }
        double sw = GetSystemMetrics(SM_CXSCREEN), sh = GetSystemMetrics(SM_CYSCREEN);
        g_scale = std::min({ 1.0, (sw - 40) / g_imgW, (sh - 120) / g_imgH });
        g_winW = (int)(g_imgW * g_scale);
        g_winH = (int)(g_imgH * g_scale);

        HINSTANCE inst = GetModuleHandleA(nullptr);
        WNDCLASSA wc{};
        wc.lpfnWndProc = WndProc;
        wc.hInstance = inst;
        wc.lpszClassName = "ROS2JLSim";
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        RegisterClassA(&wc);

        DWORD style = WS_OVERLAPPEDWINDOW & ~WS_THICKFRAME & ~WS_MAXIMIZEBOX;
        RECT rc{ 0, 0, g_winW, g_winH };
        AdjustWindowRect(&rc, style, FALSE);
        g_hwnd = CreateWindowA("ROS2JLSim", "ROS2-JL simulator", style | WS_VISIBLE,
            20, 20, rc.right - rc.left, rc.bottom - rc.top,
            nullptr, nullptr, inst, nullptr);

        Robot robot;
        place_robot_at_start(robot);

        rclcpp::detail::set_sim_time(0.0);
        SimNode sim_node(robot);

        const double DT = 0.01;
        using clock = std::chrono::steady_clock;
        auto last = clock::now();
        double accumulator = 0, simTime = 0, goalTime = -1;
        Trip trip;
        Hud hud;
        hud.cmd = "cmd_vel: none";
        bool running = true;

        while (running && rclcpp::ok()) {
            MSG m;
            while (PeekMessageA(&m, nullptr, 0, 0, PM_REMOVE)) {
                if (m.message == WM_QUIT) running = false;
                TranslateMessage(&m);
                DispatchMessageA(&m);
            }
            if (!running) break;

            auto now = clock::now();
            accumulator += std::min(0.2, std::chrono::duration<double>(now - last).count());
            last = now;

            int steps = 0;
            while (accumulator >= DT && steps < 20) {
                accumulator -= DT;
                ++steps;
                simTime += DT;
                rclcpp::detail::set_sim_time(simTime);
                rclcpp::spin_some();

                if (g_restart) {
                    g_restart = false;
                    for (Level& lv : g_levels) for (Zone& z : lv.zones) z.visited = false;
                    place_robot_at_start(robot);
                    trip = Trip();
                    goalTime = -1;
                    std::cout << "Restarted.\n";
                }

                int request = -1;
                bool asked = false;
                if (g_keyLift >= 0) { request = g_keyLift; g_keyLift = -1; asked = true; }
                else { int f = 0; if (sim_node.take_lift_request(f)) { request = f; asked = true; } }
                if (asked && !robot.dead && !trip.active) {
                    const Zone* lift = zone_at(cur(), robot.x, robot.y, "lift");
                    int target = -1;
                    for (size_t i = 0; i < g_levels.size(); ++i)
                        if (g_levels[i].floor == request) target = (int)i;
                    if (!lift) {
                        std::cout << "[WARN] lift request for floor " << request << " ignored: the robot is not in a lift\n";
                    }
                    else if (target < 0) {
                        std::cout << "[WARN] lift request ignored: there is no floor " << request << "\n";
                    }
                    else if (target == g_cur) {
                        std::cout << "[WARN] lift request ignored: already on floor " << request << "\n";
                    }
                    else {
                        bool found = false;
                        for (const Zone& z : g_levels[(size_t)target].zones)
                            if (z.kind == "lift" && z.id == lift->id) found = true;
                        if (!found) {
                            std::cout << "[WARN] lift " << lift->id << " does not reach floor " << request << "\n";
                        }
                        else {
                            trip.active = true;
                            trip.left = LIFT_TRAVEL_S;
                            trip.toLevel = target;
                            trip.liftId = lift->id;
                            std::cout << "Lift " << lift->id << " moving to floor " << request << "\n";
                        }
                    }
                }

                geometry_msgs::msg::Twist cmd;
                const char* source = "none";
                if (!robot.dead && !trip.active) {
                    if (keyboard_command(cmd)) {
                        source = "keyboard";
                    }
                    else if (sim_node.command_active()) {
                        cmd = sim_node.current_command();
                        source = "/cmd_vel";
                    }
                }

                if (trip.active) {
                    trip.left -= DT;
                    if (trip.left <= 0) {
                        trip.active = false;
                        g_cur = trip.toLevel;
                        for (const Zone& z : cur().zones)
                            if (z.kind == "lift" && z.id == trip.liftId) { robot.x = z.x; robot.y = z.y; }
                        std::cout << "Lift arrived at floor " << cur().floor << "\n";
                    }
                }
                else {
                    move_robot(robot, cmd, DT);
                    check_hazard(robot);
                }

                std::ostringstream t;
                t << std::fixed << std::setprecision(2) << "cmd_vel (" << source << "): linear "
                    << cmd.linear.x << " m/s, angular " << cmd.angular.z << " rad/s";
                hud.cmd = t.str();

                hud.where = "In: -";
                if (!robot.dead && !trip.active) {
                    for (Zone& z : cur().zones) {
                        if (std::hypot(robot.x - z.x, robot.y - z.y) <= z.r) {
                            hud.where = "In: " + pretty(z.name) + "  (tag " + z.tag + ")";
                            if (!z.visited) {
                                z.visited = true;
                                std::cout << "Reached " << pretty(z.name) << " (floor " << cur().floor
                                    << ") at " << std::fixed << std::setprecision(1) << simTime << " s\n";
                                if (z.tag == goal || pretty(z.name) == goal) goalTime = simTime;
                            }
                        }
                    }
                }
            }

            hud.time = simTime;
            hud.warning.clear();
            if (robot.dead) hud.warning = "ROBOT DESTROYED: " + robot.cause + ". Press R to restart.";
            else if (trip.active) {
                std::ostringstream w;
                w << "In the lift, going to floor " << g_levels[(size_t)trip.toLevel].floor << " ...";
                hud.warning = w.str();
            }
            hud.goal.clear();
            if (!goal.empty()) {
                std::ostringstream gs;
                gs << "Goal: " << goal;
                if (goalLevel >= 0 && g_levels[(size_t)goalLevel].indoor)
                    gs << " (floor " << g_levels[(size_t)goalLevel].floor << ")";
                if (goalTime >= 0) gs << "  REACHED at " << std::fixed << std::setprecision(1) << goalTime << " s";
                else               gs << "  (not reached yet)";
                hud.goal = gs.str();
            }

            std::string drawGoal = (goalLevel == g_cur) ? goal : std::string();
            draw(robot, beam_ranges_px(robot), hud, drawGoal);
            Sleep(10);
        }

        rclcpp::shutdown();
    }
}
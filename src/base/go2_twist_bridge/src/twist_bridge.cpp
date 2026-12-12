#include <algorithm>
#include <chrono>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "unitree_api/msg/request.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sport_model.hpp"
#include "nlohmann/json.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;

class TwistBridge : public rclcpp::Node
{
public:
    TwistBridge() : Node("twist_bridge_node_cpp")
    {
        max_vx_ = this->declare_parameter<double>("max_vx", 0.45);
        max_vy_ = this->declare_parameter<double>("max_vy", 0.25);
        max_wz_ = this->declare_parameter<double>("max_wz", 0.70);
        cmd_timeout_sec_ = this->declare_parameter<double>("cmd_timeout_sec", 0.5);

        RCLCPP_INFO(
            this->get_logger(),
            "TwistBridge启动（硬限幅: vx<=%.2f, vy<=%.2f, wz<=%.2f, 超时停步=%.2fs）",
            max_vx_, max_vy_, max_wz_, cmd_timeout_sec_);

        request_pub_ = this->create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);
        twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, std::bind(&TwistBridge::twist_cb, this, _1));
        watchdog_timer_ = this->create_wall_timer(
            100ms, std::bind(&TwistBridge::watchdog_cb, this));
        last_cmd_time_ = this->now();
    }

private:
    void send_stop()
    {
        unitree_api::msg::Request request;
        request.header.identity.api_id = ROBOT_SPORT_API_ID_BALANCESTAND;
        request_pub_->publish(request);
        moving_ = false;
    }

    void twist_cb(const geometry_msgs::msg::Twist::SharedPtr twist)
    {
        last_cmd_time_ = this->now();

        double x = std::clamp(twist->linear.x, -max_vx_, max_vx_);
        double y = std::clamp(twist->linear.y, -max_vy_, max_vy_);
        double z = std::clamp(twist->angular.z, -max_wz_, max_wz_);

        if (std::fabs(x) < 1e-3 && std::fabs(y) < 1e-3 && std::fabs(z) < 1e-3)
        {
            send_stop();
            return;
        }

        unitree_api::msg::Request request;
        request.header.identity.api_id = ROBOT_SPORT_API_ID_MOVE;
        nlohmann::json js;
        js["x"] = x;
        js["y"] = y;
        js["z"] = z;
        request.parameter = js.dump();
        request_pub_->publish(request);
        moving_ = true;
    }

    void watchdog_cb()
    {
        if (moving_ && (this->now() - last_cmd_time_).seconds() > cmd_timeout_sec_)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "超过 %.2fs 未收到 /cmd_vel，触发安全停步 (BALANCESTAND)", cmd_timeout_sec_);
            send_stop();
        }
    }

    double max_vx_, max_vy_, max_wz_, cmd_timeout_sec_;
    bool moving_{false};
    rclcpp::Time last_cmd_time_;
    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TwistBridge>());
    rclcpp::shutdown();
    return 0;
}

#pragma once
// C++ port of vlm_planner_py.debugtap - wire-compatible with the debugkit
// recorder: ONE flat JSON object per tick on /debug/<node_name>, gated by the
// bool parameter 'debug_tap' (default false, toggle live with `ros2 param set`).
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "av_common/json_io.hpp"

namespace av
{

    class DebugTap
    {
    public:
        // Declare the debug_tap parameter (unless the node already has it) and the JSON publisher.
        // @param node the node that owns the tap; its name names the default topic
        // @param topic publish topic; empty means /debug/<node name>
        explicit DebugTap(rclcpp::Node *node, const std::string &topic = "")
            : node_(node)
        {
            if (!node->has_parameter("debug_tap"))
                node->declare_parameter("debug_tap", false);
            pub_ = node->create_publisher<std_msgs::msg::String>(
                topic.empty() ? std::string("/debug/") + node->get_name() : topic, 10);
        }

        // Read debug_tap on every call, so `ros2 param set` switches the tap without a restart.
        bool enabled() const
        {
            return node_->get_parameter("debug_tap").as_bool();
        }

        // Add one key to this tick's JSON record; a no-op while the tap is off.
        // @param key field name in the flat record
        // @param value any JSON value
        void put(const std::string &key, const json &value)
        {
            if (enabled())
                data_[key] = value;
        }

        // Stamp this tick's record with the node clock (key t), publish it as one String and clear
        // it. Nothing is published while the tap is off or the record is empty.
        void flush()
        {
            if (!enabled() || data_.empty())
            {
                data_.clear();
                return;
            }
            data_["t"] = node_->now().seconds();
            pub_->publish(to_msg(data_));
            data_.clear();
        }

    private:
        rclcpp::Node *node_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
        json data_ = json::object();
    };

} // namespace av

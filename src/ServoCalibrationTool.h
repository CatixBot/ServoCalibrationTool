#pragma once

#include "ServoCalibrationToolWindow.h"

#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <catix_messages/msg/calibration_limit_value.hpp>
#include <catix_messages/msg/calibration_point_value.hpp>
#include <catix_messages/msg/signaling_channel_state.hpp>
#include <catix_messages/msg/servo_state.hpp>

#include <optional>

//------------------------------------------------------------------------

class ServoCalibrationTool 
{
    public:
        explicit ServoCalibrationTool(rclcpp::Node& node);

    private:
        void connectPwmControls();
        void connectAngleControl();
        void saveCalibration();

    private:
        rclcpp::Node& node;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr publisherSignalingDrop;
        rclcpp::Publisher<catix_messages::msg::CalibrationLimitValue>::SharedPtr publisherCalibrationLowerLimitValue;
        rclcpp::Publisher<catix_messages::msg::CalibrationLimitValue>::SharedPtr publisherCalibrationUpperLimitValue;
        rclcpp::Publisher<catix_messages::msg::CalibrationPointValue>::SharedPtr publisherCalibrationFirstPointValue;
        rclcpp::Publisher<catix_messages::msg::CalibrationPointValue>::SharedPtr publisherCalibrationSecondPointValue;
        rclcpp::Publisher<catix_messages::msg::ServoState>::SharedPtr publisherServoState;
        rclcpp::Publisher<catix_messages::msg::SignalingChannelState>::SharedPtr publisherSignalingChannel;
        rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr saveClient;
        std::optional<int64_t> pendingSave;

    private:

        ServoCalibrationToolWindow window;
        QTimer saveTimeout;
};

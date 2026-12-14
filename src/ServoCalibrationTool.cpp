#include "ServoCalibrationTool.h"

ServoCalibrationTool::ServoCalibrationTool(rclcpp::Node& node)
    : node(node)
{
    publisherServoState = node.create_publisher<catix_messages::msg::ServoState>("Catix/Servo", 1);
    saveClient = node.create_client<std_srvs::srv::Trigger>("servo_node/save_calibration");
    saveTimeout.setSingleShot(true);
    QObject::connect(&window, &ServoCalibrationToolWindow::onSaveCalibration, &window,
        [this] { saveCalibration(); });
    QObject::connect(&saveTimeout, &QTimer::timeout, &window, [this] {
        saveClient->remove_pending_request(*pendingSave);
        pendingSave.reset();
        window.setSaveStatus(QObject::tr("The robot did not confirm the save. You can try again."));
    });
    connectPwmControls();
    connectAngleControl();
    window.show();
}

void ServoCalibrationTool::saveCalibration()
{
    using Trigger = std_srvs::srv::Trigger;
    if (!saveClient->service_is_ready())
    {
        window.setSaveStatus(QObject::tr("Save service unavailable. Check that the servo node is running on the robot."));
        return;
    }

    window.setSaveStatus(QObject::tr("Saving calibration on the robot…"), true);
    try
    {
        auto request = saveClient->async_send_request(std::make_shared<Trigger::Request>(),
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
                saveTimeout.stop();
                pendingSave.reset();
                const auto response = future.get();
                const QString detail = QString::fromStdString(response->message);
                window.setSaveStatus(response->success
                    ? detail
                    : QObject::tr("Save failed. %1").arg(detail));
            });
        pendingSave = request.request_id;
        saveTimeout.start(8000);
    }
    catch (const std::exception& error)
    {
        window.setSaveStatus(QObject::tr("Save failed. %1").arg(QString::fromUtf8(error.what())));
    }
}

void ServoCalibrationTool::connectPwmControls()
{
    RCLCPP_INFO(node.get_logger(), "Create calibration table publishers");
    this->publisherSignalingDrop = node.create_publisher<std_msgs::msg::Empty>("Catix/SignalingDrop", 1);

    RCLCPP_INFO(node.get_logger(), "Create calibration table publishers");
    this->publisherCalibrationFirstPointValue = node.create_publisher<catix_messages::msg::CalibrationPointValue>("Catix/CalibrationFirstPoint", 1);
    this->publisherCalibrationSecondPointValue = node.create_publisher<catix_messages::msg::CalibrationPointValue>("Catix/CalibrationSecondPoint", 1);
    this->publisherCalibrationLowerLimitValue = node.create_publisher<catix_messages::msg::CalibrationLimitValue>("Catix/CalibrationLowerLimit", 1);
    this->publisherCalibrationUpperLimitValue = node.create_publisher<catix_messages::msg::CalibrationLimitValue>("Catix/CalibrationUpperLimit", 1);

    RCLCPP_INFO(node.get_logger(), "Create signaling channel state publisher");
    this->publisherSignalingChannel = node.create_publisher<catix_messages::msg::SignalingChannelState>("Catix/SignalingChannel", 1);

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onDropAll, [this]()
    {
        std_msgs::msg::Empty dropAllEventMessage;
        this->publisherSignalingDrop->publish(dropAllEventMessage);
        RCLCPP_INFO(node.get_logger(), "Drop signaling");
    });

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onSignalStrength, [this](size_t signalIndex, double signalStrength)
    {
        catix_messages::msg::SignalingChannelState channelStateMessage;
        channelStateMessage.signaling_channel_index = static_cast<uint8_t>(signalIndex);
        channelStateMessage.signal_strength_percentage = signalStrength;

        this->publisherSignalingChannel->publish(channelStateMessage);
        RCLCPP_INFO(node.get_logger(), "Signaling channel %zu: [%f%%]", signalIndex, signalStrength);
    });

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onFirstPoint, [this](size_t servoIndex, double signalStrength, double servoAngle)
    {
        catix_messages::msg::CalibrationPointValue firstPointMessage;
        firstPointMessage.servo_index = static_cast<uint8_t>(servoIndex);
        firstPointMessage.signal_strength_percentage = signalStrength;
        firstPointMessage.rotate_angle = servoAngle;

        this->publisherCalibrationFirstPointValue->publish(firstPointMessage);
        RCLCPP_INFO(node.get_logger(), "First calibration point %zu: [%f%%, %frad]", servoIndex, signalStrength, servoAngle);
    });

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onSecondPoint, [this](size_t servoIndex, double signalStrength, double servoAngle)
    {
        catix_messages::msg::CalibrationPointValue secondPointMessage;
        secondPointMessage.servo_index = static_cast<uint8_t>(servoIndex);
        secondPointMessage.signal_strength_percentage = signalStrength;
        secondPointMessage.rotate_angle = servoAngle;

        this->publisherCalibrationSecondPointValue->publish(secondPointMessage);
        RCLCPP_INFO(node.get_logger(), "Second calibration point %zu: [%f%%, %frad]", servoIndex, signalStrength, servoAngle);
    });

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onLowerLimit, [this](size_t servoIndex, double signalStrength)
    {
        catix_messages::msg::CalibrationLimitValue limitValueMessage;
        limitValueMessage.servo_index = static_cast<uint8_t>(servoIndex);
        limitValueMessage.signal_strength_percentage = signalStrength;

        this->publisherCalibrationLowerLimitValue->publish(limitValueMessage);
        RCLCPP_INFO(node.get_logger(), "Lower limit %zu: [%f%%]", servoIndex, signalStrength);
    });

    QObject::connect(&this->window, &ServoCalibrationToolWindow::onUpperLimit, [this](size_t servoIndex, double signalStrength)
    {
        catix_messages::msg::CalibrationLimitValue limitValueMessage;
        limitValueMessage.servo_index = static_cast<uint8_t>(servoIndex);
        limitValueMessage.signal_strength_percentage = signalStrength;

        this->publisherCalibrationUpperLimitValue->publish(limitValueMessage);
        RCLCPP_INFO(node.get_logger(), "Upper limit %zu: [%f%%]", servoIndex, signalStrength);
    });
}

void ServoCalibrationTool::connectAngleControl()
{
    QObject::connect(&window, &ServoCalibrationToolWindow::onServoAngle, &window,
        [this](size_t index, double angle) {
            catix_messages::msg::ServoState command;
            command.servo_index = static_cast<uint8_t>(index);
            command.rotate_angle = angle;
            publisherServoState->publish(command);
        });
}

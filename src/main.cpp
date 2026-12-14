#include "ServoCalibrationTool.h"

#include <QApplication>
#include <QMessageBox>
#include <QTimer>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    QApplication app(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("servo_calibration_tool");

    int result = 1;
    try
    {
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        ServoCalibrationTool tool(*node);
        QTimer rosTimer;
        QObject::connect(&rosTimer, &QTimer::timeout, &app, [&] {
            if (rclcpp::ok())
            {
                executor.spin_some();
            }
            else
            {
                app.quit();
            }
        });
        rosTimer.start(20);
        result = app.exec();
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        QMessageBox::critical(nullptr, QObject::tr("Calibration could not start"), error.what());
    }

    rclcpp::shutdown();
    return result;
}

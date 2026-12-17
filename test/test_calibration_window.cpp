#include "ServoCalibrationToolWindow.h"
#include "ServoCalibrationTool.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDial>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QTabWidget>
#include <gtest/gtest.h>

#include <cmath>
#include <chrono>
#include <memory>

namespace
{
    class CalibrationWindowTest : public testing::Test
    {
    protected:
        static void SetUpTestSuite()
        {
            app = std::make_unique<QApplication>(argc, argv);
        }

        static void TearDownTestSuite() { app.reset(); }

        void SetUp() override { window = std::make_unique<ServoCalibrationToolWindow>(); }

        template<typename Widget>
        Widget* control(const char* name)
        {
            return window->findChild<Widget*>(name);
        }

        QPushButton* button(const char* name) { return control<QPushButton>(name); }

        void enablePwm(int hundredths)
        {
            control<QDial>("signalStrengthDial")->setValue(hundredths);
            control<QCheckBox>("signalingChannelCheckBox")->setChecked(true);
        }

        std::unique_ptr<ServoCalibrationToolWindow> window;

    private:
        inline static int argc = 1;
        inline static char program[] = "calibration_window";
        inline static char* argv[] = {program, nullptr};
        inline static std::unique_ptr<QApplication> app;
    };
}

TEST_F(CalibrationWindowTest, ChangingServoDisarmsWithoutSendingMotion)
{
    size_t pwmCommands = 0;
    size_t angleCommands = 0;
    double lastAngle = 0.0;
    auto* picker = control<QComboBox>("servoIndexComboBox");
    auto* pwmEnabled = control<QCheckBox>("signalingChannelCheckBox");
    auto* angleEnabled = control<QCheckBox>("servoAngleCheckBox");
    auto* angleDial = control<QDial>("servoAngleDial");
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onSignalStrength,
        [&](size_t, double) { ++pwmCommands; });
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onServoAngle,
        [&](size_t index, double angle) {
            EXPECT_EQ(index, 1u);
            lastAngle = angle;
            ++angleCommands;
        });

    pwmEnabled->setChecked(true);
    EXPECT_EQ(pwmCommands, 0u);
    EXPECT_FALSE(button("firstPointButton")->isEnabled());
    enablePwm(1150);
    ASSERT_EQ(pwmCommands, 1u);
    ASSERT_TRUE(button("firstPointButton")->isEnabled());

    picker->setCurrentIndex(1);
    EXPECT_FALSE(pwmEnabled->isChecked());
    EXPECT_FALSE(button("firstPointButton")->isEnabled());
    EXPECT_EQ(pwmCommands, 1u);
    EXPECT_EQ(angleCommands, 0u);

    enablePwm(1100);
    EXPECT_EQ(angleDial->value(), 0);
    angleDial->setValue(-60);
    EXPECT_EQ(control<QLabel>("angleReadout")->text(), QStringLiteral("-60°"));
    EXPECT_EQ(angleCommands, 0u);
    angleEnabled->setChecked(true);
    EXPECT_FALSE(pwmEnabled->isChecked());
    EXPECT_FALSE(button("firstPointButton")->isEnabled());
    ASSERT_EQ(angleCommands, 1u);
    EXPECT_NEAR(lastAngle, -std::acos(-1.0) / 3, 1e-12);
    angleDial->setValue(30);
    ASSERT_EQ(angleCommands, 2u);
    EXPECT_NEAR(lastAngle, std::acos(-1.0) / 6, 1e-12);
    picker->setCurrentIndex(2);
    EXPECT_FALSE(angleEnabled->isChecked());
    EXPECT_EQ(angleCommands, 2u);
    EXPECT_EQ(pwmCommands, 2u);
}

TEST_F(CalibrationWindowTest, RecordsSentPwmForSelectedServoAndConvertsAngles)
{
    size_t points = 0;
    size_t limits = 0;
    const auto pi = std::acos(-1.0);
    auto* picker = control<QComboBox>("servoIndexComboBox");
    ASSERT_EQ(picker->count(), 8);
    picker->setCurrentIndex(3);
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onFirstPoint,
        [&](size_t index, double pwm, double angle) {
            EXPECT_EQ(index, 3u);
            EXPECT_DOUBLE_EQ(pwm, 11.5);
            EXPECT_NEAR(angle, -30.5 * pi / 180.0, 1e-12);
            ++points;
        });
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onSecondPoint,
        [&](size_t index, double pwm, double angle) {
            EXPECT_EQ(index, 3u);
            EXPECT_DOUBLE_EQ(pwm, 13.0);
            EXPECT_NEAR(angle, -60.5 * pi / 180.0, 1e-12);
            ++points;
        });
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onLowerLimit,
        [&](size_t index, double pwm) {
            EXPECT_EQ(index, 3u);
            EXPECT_DOUBLE_EQ(pwm, 10.5);
            ++limits;
        });
    QObject::connect(window.get(), &ServoCalibrationToolWindow::onUpperLimit,
        [&](size_t index, double pwm) {
            EXPECT_EQ(index, 3u);
            EXPECT_DOUBLE_EQ(pwm, 14.0);
            ++limits;
        });

    enablePwm(1150);
    control<QDoubleSpinBox>("servoAngleSpinBox")->setValue(-30.5);
    button("firstPointButton")->click();
    control<QDoubleSpinBox>("servoAngleSpinBox_2")->setValue(-60.5);
    EXPECT_FALSE(button("secondPointButton")->isEnabled());

    auto* dial = control<QDial>("signalStrengthDial");
    dial->setValue(1300);
    button("secondPointButton")->click();
    dial->setValue(1050);
    button("lowerLimitButton")->click();
    EXPECT_FALSE(button("upperLimitButton")->isEnabled());
    dial->setValue(1400);
    button("upperLimitButton")->click();

    EXPECT_EQ(points, 2u);
    EXPECT_EQ(limits, 2u);
    EXPECT_EQ(control<QTabWidget>("calibrationTab")->currentIndex(), 0);
}

TEST_F(CalibrationWindowTest, SaveButtonCallsServiceAndShowsTheResult)
{
    using namespace std::chrono_literals;
    using Trigger = std_srvs::srv::Trigger;
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    auto nodeOptions = rclcpp::NodeOptions().context(context);
    auto node = std::make_shared<rclcpp::Node>("calibration_window_test", nodeOptions);
    auto robot = std::make_shared<rclcpp::Node>("servo_node", nodeOptions);
    size_t requests = 0;
    auto service = robot->create_service<Trigger>("~/save_calibration",
        [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            response->success = ++requests > 1;
            response->message = response->success ? "Saved calibration" : "Servo 3 is not calibrated.";
        });
    rclcpp::ExecutorOptions executorOptions;
    executorOptions.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(executorOptions);
    executor.add_node(node);
    executor.add_node(robot);
    ServoCalibrationTool tool(*node);
    auto probe = node->create_client<Trigger>("/servo_node/save_calibration");
    ASSERT_TRUE(probe->wait_for_service(3s));

    ServoCalibrationToolWindow* visible = nullptr;
    for (auto* widget : QApplication::topLevelWidgets())
    {
        if (widget->isVisible())
        {
            visible = qobject_cast<ServoCalibrationToolWindow*>(widget);
        }
    }
    ASSERT_NE(visible, nullptr);
    const auto* status = visible->findChild<QLabel*>("saveStatusLabel");
    auto* save = visible->findChild<QPushButton*>("saveButton");
    const auto waitForResult = [&] {
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        while (!save->isEnabled() && std::chrono::steady_clock::now() < deadline)
        {
            executor.spin_once(20ms);
        }
        EXPECT_TRUE(save->isEnabled());
    };

    save->click();
    ASSERT_FALSE(save->isEnabled());
    save->click();
    waitForResult();
    EXPECT_EQ(requests, 1u);
    EXPECT_TRUE(status->text().contains("Servo 3 is not calibrated."));
    save->click();
    waitForResult();
    EXPECT_EQ(requests, 2u);
    EXPECT_EQ(status->text(), QString("Saved calibration"));
}

#pragma once

#include <QWidget>

#include <memory>
#include <optional>

QT_BEGIN_NAMESPACE
namespace Ui { class ServoCalibrationToolWindow; }
QT_END_NAMESPACE

class ServoCalibrationToolWindow : public QWidget
{
    Q_OBJECT

public:
    explicit ServoCalibrationToolWindow(QWidget *parent = nullptr);
    ~ServoCalibrationToolWindow() override;

    void setSaveStatus(const QString& message, bool saving = false);

signals:
    void onDropAll();
    void onSignalStrength(size_t channelIndex, double signalStrength);
    void onFirstPoint(size_t servoIndex, double signalStrength, double servoAngle);
    void onSecondPoint(size_t servoIndex, double signalStrength, double servoAngle);
    void onLowerLimit(size_t servoIndex, double signalStrength);
    void onUpperLimit(size_t servoIndex, double signalStrength);
    void onServoAngle(size_t servoIndex, double servoAngle);
    void onSaveCalibration();

private:
    size_t selectedServo() const;
    void connectChannelGroup();
    void connectCalibrationGroup();
    void connectServoGroup();
    void sendPwm();
    void sendAngle();
    void disarmControls();
    void resetCalibrationSteps();
    void updateCalibrationControls();

    std::unique_ptr<Ui::ServoCalibrationToolWindow> ui;
    std::optional<double> lastPwm;
    std::optional<double> firstPwm;
    std::optional<double> firstAngle;
    std::optional<double> lowerPwm;
};

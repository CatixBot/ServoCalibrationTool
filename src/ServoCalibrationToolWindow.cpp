#include "ServoCalibrationToolWindow.h"
#include "ui_servocalibrationtoolwindow.h"

#include <QtMath>

ServoCalibrationToolWindow::ServoCalibrationToolWindow(QWidget *parent)
    : QWidget(parent)
    , ui(std::make_unique<Ui::ServoCalibrationToolWindow>())
{
    ui->setupUi(this);

    connectChannelGroup();
    connectCalibrationGroup();
    connectServoGroup();
    connect(ui->servoIndexComboBox, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        disarmControls();
        resetCalibrationSteps();
    });
    connect(ui->pushButtonDropAll, &QPushButton::clicked, this, [this] {
        disarmControls();
        emit onDropAll();
    });
    connect(ui->saveButton, &QPushButton::clicked, this, &ServoCalibrationToolWindow::onSaveCalibration);

    ui->pwmReadout->setText(tr("%1%").arg(ui->signalStrengthDial->value() / 100.0, 0, 'f', 2));
    ui->angleReadout->setText(tr("%1°").arg(ui->servoAngleDial->value()));
    resetCalibrationSteps();
}

ServoCalibrationToolWindow::~ServoCalibrationToolWindow() = default;

size_t ServoCalibrationToolWindow::selectedServo() const
{
    return static_cast<size_t>(ui->servoIndexComboBox->currentIndex());
}

void ServoCalibrationToolWindow::setSaveStatus(const QString& message, bool saving)
{
    ui->saveStatusLabel->setText(message);
    ui->saveButton->setEnabled(!saving);
}

void ServoCalibrationToolWindow::connectChannelGroup()
{
    connect(ui->signalStrengthDial, &QDial::valueChanged, this, [this](int value) {
        ui->pwmReadout->setText(tr("%1%").arg(value / 100.0, 0, 'f', 2));
        if (ui->signalingChannelCheckBox->isChecked())
        {
            sendPwm();
        }
    });
    connect(ui->signalingChannelCheckBox, &QCheckBox::toggled, this, [this](bool enabled) {
        if (enabled)
        {
            ui->servoAngleCheckBox->setChecked(false);
            sendPwm();
        }
        else
        {
            lastPwm.reset();
            updateCalibrationControls();
        }
    });
}

void ServoCalibrationToolWindow::connectCalibrationGroup()
{
    connect(ui->firstPointButton, &QPushButton::clicked, this, [this] {
        firstPwm = lastPwm;
        firstAngle = ui->servoAngleSpinBox->value();
        emit onFirstPoint(selectedServo(), *firstPwm, qDegreesToRadians(*firstAngle));
        ui->calibrationTab->setTabEnabled(1, true);
        ui->calibrationTab->setTabEnabled(2, false);
        ui->calibrationTab->setTabEnabled(3, false);
        ui->calibrationTab->setCurrentIndex(1);
        updateCalibrationControls();
    });
    connect(ui->secondPointButton, &QPushButton::clicked, this, [this] {
        emit onSecondPoint(selectedServo(), *lastPwm, qDegreesToRadians(ui->servoAngleSpinBox_2->value()));
        ui->calibrationTab->setTabEnabled(2, true);
        ui->calibrationTab->setTabEnabled(3, false);
        ui->calibrationTab->setCurrentIndex(2);
    });
    connect(ui->lowerLimitButton, &QPushButton::clicked, this, [this] {
        lowerPwm = lastPwm;
        emit onLowerLimit(selectedServo(), *lowerPwm);
        ui->calibrationTab->setTabEnabled(3, true);
        ui->calibrationTab->setCurrentIndex(3);
        updateCalibrationControls();
    });
    connect(ui->upperLimitButton, &QPushButton::clicked, this, [this] {
        emit onUpperLimit(selectedServo(), *lastPwm);
        resetCalibrationSteps();
    });
    connect(ui->servoAngleSpinBox_2, qOverload<double>(&QDoubleSpinBox::valueChanged),
        this, [this] { updateCalibrationControls(); });
}

void ServoCalibrationToolWindow::connectServoGroup()
{
    connect(ui->servoAngleDial, &QDial::valueChanged, this, [this](int value) {
        ui->angleReadout->setText(tr("%1°").arg(value));
        if (ui->servoAngleCheckBox->isChecked())
        {
            sendAngle();
        }
    });
    connect(ui->servoAngleCheckBox, &QCheckBox::toggled, this, [this](bool enabled) {
        if (enabled)
        {
            ui->signalingChannelCheckBox->setChecked(false);
            sendAngle();
        }
    });
}

void ServoCalibrationToolWindow::sendPwm()
{
    const double pwm = ui->signalStrengthDial->value() / 100.0;
    if (pwm < 5.0)
    {
        lastPwm.reset();
        updateCalibrationControls();
        ui->lastPwmLabel->setText(tr("Set PWM to at least 5%."));
        return;
    }
    lastPwm = pwm;
    emit onSignalStrength(selectedServo(), *lastPwm);
    updateCalibrationControls();
}

void ServoCalibrationToolWindow::sendAngle()
{
    emit onServoAngle(selectedServo(),
        qDegreesToRadians(static_cast<double>(ui->servoAngleDial->value())));
}

void ServoCalibrationToolWindow::disarmControls()
{
    ui->signalingChannelCheckBox->setChecked(false);
    ui->servoAngleCheckBox->setChecked(false);
}

void ServoCalibrationToolWindow::resetCalibrationSteps()
{
    firstPwm.reset();
    firstAngle.reset();
    lowerPwm.reset();
    ui->servoAngleSpinBox->setValue(0);
    ui->servoAngleSpinBox_2->setValue(0);
    ui->calibrationTab->setCurrentIndex(0);
    for (int step = 1; step < ui->calibrationTab->count(); ++step)
    {
        ui->calibrationTab->setTabEnabled(step, false);
    }
    updateCalibrationControls();
}

void ServoCalibrationToolWindow::updateCalibrationControls()
{
    ui->lastPwmLabel->setText(lastPwm
        ? tr("Last sent PWM: %1%").arg(*lastPwm, 0, 'f', 2)
        : tr("Enable PWM control to record a value."));
    ui->firstPointButton->setEnabled(lastPwm.has_value());
    ui->secondPointButton->setEnabled(lastPwm && firstPwm && firstAngle && *lastPwm != *firstPwm
        && ui->servoAngleSpinBox_2->value() != *firstAngle);
    ui->lowerLimitButton->setEnabled(lastPwm.has_value());
    ui->upperLimitButton->setEnabled(lastPwm && lowerPwm && *lastPwm > *lowerPwm);
}

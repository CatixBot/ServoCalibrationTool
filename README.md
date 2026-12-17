# ServoCalibrationTool

Calibrate the eight MG90S servos on an assembled CatixBot. For each servo,
record two measured joint angles and the PWM values that produced them, then
record the lowest and highest usable PWM for that joint.

## Before you start

Stop Gazebo and [start `servo_node` on the Raspberry Pi](https://github.com/CatixBot/getting-started-guide#start-the-robot).
Support the body so all four feet are clear of the surface. Keep hands clear
of moving joints. In the workstation's `docker-compose` directory, open
ServoCalibrationTool.

```bash
./run.sh calibrate-servos
```

## Identify the eight servos

Look down on CatixBot with its front pointing away from you. Select the
corresponding number in **Servo index** and work from 0 to 7, one servo at a
time. The default wiring uses the same PCA9685 channel number as the servo
index. [Servo order and joint names](https://github.com/CatixBot/node-servo-control#servo-order)

![Top view with front left servos 0 and 1, front right 2 and 3, rear right 4 and 5, and rear left 6 and 7](docs/images/servo-order.png)

| Servo index | Leg | Joint |
| --- | --- | --- |
| 0 | Front left | Upper joint (hip) |
| 1 | Front left | Lower joint (knee) |
| 2 | Front right | Upper joint (hip) |
| 3 | Front right | Lower joint (knee) |
| 4 | Rear right | Upper joint (hip) |
| 5 | Rear right | Lower joint (knee) |
| 6 | Rear left | Upper joint (hip) |
| 7 | Rear left | Lower joint (knee) |

## Measure the signed angle

Use the assembled model with all eight RViz sliders at **0°** as your
reference. You can compare the printed robot with a side view in RViz and
use a protractor to measure the change from that pose.
[Open the model preview](https://github.com/CatixBot/3d-printing-model#ros-2-model-preview)

- **Upper joint (0, 2, 4, 6).** Measure the direction of the upper link from
  the upper joint axis to the knee axis, relative to the body.
- **Lower joint (1, 3, 5, 7).** Measure the direction from the knee axis to
  the same point on the foot, relative to the upper link. Use the knee bend
  in the zero pose as your reference.

![Side-view sketch of the zero pose with the upper joint axis, knee axis, and foot reference marked](docs/images/joint-zero.png)

Look at the leg from **its own side of the robot**. From the zero pose,
counterclockwise rotation of the upper joint is positive. Clockwise rotation
of the knee is positive. Rotation the other way gives a negative reading.
Record the signed angle in degrees for both calibration points.

## Calibrate one servo at a time

The PWM percentages in the screenshots illustrate the controls. Use the
actual motion of your assembled joint to choose its settings.
If the servo documentation gives a neutral pulse in milliseconds, multiply
it by 6 to get the duty cycle in percent at CatixBot's nominal 60 Hz. For
example, a documented neutral pulse of 1.5 ms corresponds to 9%.

### Steps 1 and 2 — Record two measured positions

1. Select the joint in **Servo index**. In **Direct PWM**, start with a PWM
   value known to be near neutral for that servo, then check **Enable PWM
   control**. Move the dial in small increments and wait for the joint to
   settle. **Last sent PWM** shows what ServoCalibrationTool sent.
2. Measure the signed angle. In **Step 1**, enter it in **Measured angle (°)**
   and click **Record first point**.
3. Move the PWM dial to a second position within the joint's usable travel.
   Measure again, enter the new angle in **Step 2**, and click **Record second
   point**. The two PWM values and the two angles must each be different. The
   two measurements let `servo_node` calculate how PWM changes with the joint
   angle, including the direction of motion.

![Step 1 with a negative measured angle and Last sent PWM above the calibration tabs](docs/images/calibration-point.png)

### Steps 3 and 4 — Record the usable PWM range

1. In **Step 3**, gradually reduce **Direct PWM** and stop before the servo or
   the linkage reaches its mechanical limit. Click **Use PWM as lower limit**.
2. In **Step 4**, gradually increase **Direct PWM**, again stopping before the
   mechanical limit. Click **Use PWM as upper limit**. The limits refer to the
   smaller and larger PWM percentages. Either percentage may produce the more
   negative angle, depending on how the servo is mounted.
   [Adafruit guidance on finding servo limits](https://learn.adafruit.com/16-channel-pwm-servo-driver/using-the-adafruit-library#calibrating-your-servos)
3. Write down the signed joint angles at both PWM limits for the test below.
   Click **Drop All Channels** to switch off PWM, then select the next servo
   and repeat Steps 1–4. Changing **Servo index** also clears the active
   controls in the window.

![Step 4 with the PWM reading and the Use PWM as upper limit button](docs/images/calibration-limits.png)

## Check and save the calibration

1. After recording all eight servos, keep the body supported and check that
   zero falls within each joint's calibrated travel. Select servo 0 and set a
   small signed angle within its calibrated travel in **Test angle** before
   checking **Enable angle control**. The first angle command also sends zero
   targets to the other seven servos.
2. Check the direction and measured angle. Select the next servo, set its
   test angle, and enable angle control again. Repeat through servo 7. If a
   joint moves in the wrong direction, recheck its two measurements against
   the zero pose and the sign convention, then redo its calibration.
3. Click **Drop All Channels**, then **Save on robot**. Wait for **Saved
   calibration to** below the controls. With `./run.sh robot`, the file is
   saved to `~/CatixBot/docker-compose/calibration/servo-calibration.yaml` on
   the Raspberry Pi and loaded at the next start. If the status names an
   uncalibrated servo, complete its four steps and save again.

![Test angle enabled with a negative target. Drop All Channels and Save on robot are below the controls](docs/images/calibration-test-angle.png)

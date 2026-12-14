# ServoCalibrationTool
ROS 2 Jazzy desktop tool for calibrating CatixBot's physical servos.
Start `servo_node` in hardware mode on the Pi. Open the calibration window
from `docker-compose` on the workstation:

```bash
./run.sh calibrate-servos
```

1. Select the servo at the top of the window. Set the PWM duty cycle and
   check **Enable PWM control**. Measure the resulting angle on the robot.
2. Enter the measured angle in degrees and click **Record first point**. The
   tool uses the last PWM it sent to that servo. Repeat with a different PWM
   and angle in **Step 2**.

   ![Step 1 showing the PWM sent to the selected servo and its measured angle](docs/images/calibration-point.png)

3. Use the dial to find the lowest and highest usable PWM for the assembled
   joint. Record them in **Step 3** and **Step 4**. The screenshots use example
   values for illustration.

   ![Step 4 with the last sent PWM ready to record as the upper limit](docs/images/calibration-limits.png)

Use **Enable angle control** to test a commanded angle. Selecting another
servo disarms both controls. **Drop All Channels** switches off PWM.
After calibrating all eight servos, click **Save on robot** and check the
message below the controls. The robot saves the values for its next start.

# ServoCalibrationTool
ROS 2 Jazzy desktop tool for calibrating CatixBot's physical servos.
Start `servo_node` in hardware mode on the Pi. Open the calibration window
from `docker-compose` on the workstation:

```bash
./run.sh calibrate-servos
```

Use the PWM dial to find two angle calibration points and the PWM limits for each
servo. Follow the [servo calibration instructions](https://github.com/CatixBot/node-servo-control#calibration)
to save the robot's calibration.

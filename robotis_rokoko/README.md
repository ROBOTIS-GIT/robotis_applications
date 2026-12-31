# ROBOTIS Rokoko Overview

**ROBOTIS Rokoko** lets you control the arms of the **AI Worker SH5** with Rokoko Smartgloves and a Coil Pro.

## Stack summary

| Component | Description |
|-----------|-------------|
| **Rokoko device SDK** | The hand solver and driver stream hand and forearm rotations and Coil Pro positions over TCP. |
| **ROBOTIS Rokoko** | Estimates upper arm directions and torso rotation, then publishes shoulder, elbow and wrist poses at 30 Hz. |
| **Robot / PC** | Cyclo Control runs `arm_retargeting` and `vr_controller`. The `robotis_vuer` watchdog handles activation and stops. |

## Quick start

Face the Coil Pro's **USB-C port**. The side on your **right** is **+X**. Move to that side, face the unit and keep both hands on the +X side.

![Top view of the Coil Pro with the USB-C port at the bottom and the operator on the right](images/coil_pro_side.svg)

Start the SH5 controllers, then run each command in a separate terminal.

```bash
rkk-hand-solver --emit-openxr --driver-arg=--auto-stream-usb --driver-arg=-ef --driver-arg=1024 \
  --driver-arg=--coil-half-space --driver-arg=x-pos
ros2 launch robotis_rokoko rokoko_teleop.launch.py speed:=0.33
ros2 topic pub --once /vr/reactivate std_msgs/msg/Bool "{data: true}"
```

Hold each of the five poses for 3 seconds, then return to the start pose. If only two poses appear, stop and check Coil Pro tracking before restarting.

**Stop teleoperation** with the following command.

```bash
ros2 topic pub --once /vr/reactivate std_msgs/msg/Bool "{data: false}"
```

Use `host` for a remote SDK and `speed` to scale arm motion (0 < speed ≤ 1, default 1.0). Keep `turn_base` off on hardware. Torso estimates can drift and collision checks may miss fingertips.

**Training data** · Project recordings, [AndyData](https://zenodo.org/records/3254403) and [TV assembly and packaging](https://zenodo.org/records/6472155). Both public datasets are CC BY 4.0 and were resampled to 30 Hz.

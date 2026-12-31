# robotis_applications

ROS Packages for Robotis Applications

This repository contains the official ROS 2 packages for the ROBOTIS applications.

For usage instructions and demonstrations of the ROBOTIS applications, check out:
  - [Tutorial Videos](https://www.youtube.com/@ROBOTISOpenSourceTeam)

To use the Docker image for running ROS packages with the ROBOTIS applications, visit:
  - [Docker Images](https://hub.docker.com/r/robotis/robotis-applications/tags)

## Docker Usage

The main entrypoint is `docker/container.sh`.
Docker builds for both `amd64` and `arm64` use the shared `docker/Dockerfile`.

Build and start the container:

```bash
./docker/container.sh start
```

On the first run, `start` also generates `robotis_vuer` certificates automatically
if `cert.pem` and `key.pem` are missing, using the host IP detected on the host
machine.

Enter the running container:

```bash
./docker/container.sh enter
```

Stop the container:

```bash
./docker/container.sh stop
```

## Launch VR Publisher

The `robotis_vuer` package provides one launch file with a `model` argument.

Run SH5: (default)

```bash
ros2 launch robotis_vuer vr.launch.py model:=sh5
```
or shortcut:
```bash
vr model:=sh5
```

Run SG2:

```bash
ros2 launch robotis_vuer vr.launch.py model:=sg2
```

or shortcut:
```bash
vr model:=sg2
```

Run W2:

```bash
ros2 launch robotis_vuer vr.launch.py model:=w2
```

or shortcut:
```bash
vr model:=w2
```

Run HX5:

```bash
ros2 launch robotis_vuer vr.launch.py model:=hx5
```

or shortcut:
```bash
vr model:=hx5
```

## Launch Rokoko Teleoperation

The `robotis_rokoko` package moves the arms of the SH5 with Rokoko Smartgloves and a Coil Pro,
without a headset:

```bash
ros2 launch robotis_rokoko rokoko_teleop.launch.py
```

See [robotis_rokoko/README.md](robotis_rokoko/README.md) for the setup and usage.

## Third-Party Notice

This project uses [`vuer`](https://github.com/vuer-ai/vuer), which is licensed under the MIT License.

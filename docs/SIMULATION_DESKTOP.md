# Desktop Simulation Guide (Docker + Gazebo)

Run the hexapod model in **Gazebo** (classic) and **RViz** on an amd64 Ubuntu desktop or laptop,
in a container built from the XPI-Blocks image.

> **What works today:** the hexapod spawns in the hilly terrain world with its IMU and contact
> sensors, ros2_control loads and activates its joint controllers, and the whole control stack
> (mux, gait, body kinematics, leveler, heading) runs next to it. The bridge from the stack's
> foot targets to the 18 joint commands is **not written yet**, so the model stands but does
> not walk ([Next Key Tasks](NEXT_KEY_TASKS.md#2-hexapod-from-foot-targets-to-servos)). You can
> move single joints by hand (step 4).

---

## 🛠 1. Prerequisites on the host

```bash
# Docker with the compose plugin, and xhost to let the container open windows
sudo apt update && sudo apt install docker.io docker-compose-v2 x11-xserver-utils -y
sudo usermod -aG docker $USER        # log out and in again

# Allow local containers to open windows on your display (until the next login)
xhost +local:docker
```

---

## 🚀 2. Build and start the simulation container

`docker-compose.sim.yml` builds [`Dockerfile.sim`](../Dockerfile.sim): the released XPI-Blocks
image plus Gazebo, ros2_control, xacro and RViz, which the robot image leaves out. The simulation
needs no hardware; hardware nodes run with `mock_hardware:=true`.

```bash
cd xpi-blocks                                    # the repository
docker compose -f docker-compose.sim.yml build   # once, ~1 GB on top of the image
docker compose -f docker-compose.sim.yml up -d
```
To simulate your own changes, build the robot image first and use it as the base:
```bash
docker build -t xpi-blocks .
docker compose -f docker-compose.sim.yml build --build-arg BASE=xpi-blocks
```

Open a shell in the container (as the user the nodes run as; the repository is `/xpi_ws`):
```bash
docker exec -it -u xpi xpi_sim bash
```

---

## 🎮 3. Start Gazebo with the hexapod

Inside the container:
```bash
cd /xpi_ws
ros2 launch projects/hexapod_master/scripts/gazebo.launch.py
```
Gazebo opens with the terrain; the log ends with `Configured and activated joint_state_broadcaster`
and `... hexapod_joint_controller`. Check from a second shell:
```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

The control stack, in another shell (its velocity inputs go through `cmd_vel_mux`):
```bash
ros2 launch projects/hexapod_master/scripts/hexapod_full.launch.py mock_hardware:=true
ros2 topic pub -r 10 /cmd_vel/web geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic echo /hexapod/leg_rf/goal_point  # the foot targets the gait computes
```

---

## 🦿 4. Move joints by hand

The position controller takes the 18 joint angles (radians) in the order of
`config/hexapod_controllers.yaml` (rf, rm, rb, lf, lm, lb; coxa, femur, tibia each):
```bash
ros2 topic pub --once /hexapod_joint_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0,0.4,-0.8, 0,0.4,-0.8, 0,0.4,-0.8, 0,0.4,-0.8, 0,0.4,-0.8, 0,0.4,-0.8]}"
```

RViz with sliders for every joint, without Gazebo:
```bash
ros2 launch projects/hexapod_master/scripts/view_hexapod.launch.py
```

---

## 💡 Troubleshooting

| Issue | Solution |
| :--- | :--- |
| **"No protocol specified"**, no window | Run `xhost +local:docker` on the **host**. |
| **Gazebo is black or crashes** | 3D acceleration: uncomment `/dev/dri` in `docker-compose.sim.yml` (Intel/AMD); NVIDIA needs the `nvidia-container-toolkit`. Without a display, only `gzserver` runs (fine for `ros2 control` checks). |
| **`hexapod_joint_controller` not loaded** | Look for the first error from `gzserver` in the launch output; the controller file is passed to the model by `gazebo.launch.py`. |
| **I2C/GPIO errors** | Expected on a PC: start hardware nodes with `mock_hardware:=true`. |
| **Permission denied on the Docker socket** | Add your user to the `docker` group (step 1). |

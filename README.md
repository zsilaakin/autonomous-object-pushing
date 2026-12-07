# autonomous-object-pushing
Autonomous Object-Pushing Challenge using ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox and Nav2

## Software versions

| Component | Version |
|---|---|
| OS | Ubuntu 24.04.5 LTS (Noble), running in WSL2 on Windows |
| ROS 2 | Jazzy Jalisco (`ros-jazzy-desktop` 0.11.0) |
| Simulator | Gazebo Sim (Harmonic) 8.15.0 |
| ROS–Gazebo bridge | `ros-jazzy-ros-gz` 1.0.25 |
| SLAM | `ros-jazzy-slam-toolbox` 2.8.5 |
| Navigation | `ros-jazzy-navigation2` 1.3.14 |

## Belgeler

- [Robot modeli ve Gazebo dünyası (Kişi 1)](docs/robot_and_world.md)
- [SLAM ve navigasyon (Kişi 2)](docs/slam_and_navigation.md)
- [Algılama ve görev (Kişi 3)](docs/perception_and_mission.md)

## Tam görev

```bash
ros2 launch pushing_simulation sim.launch.py rviz:=false   # Terminal 1
ros2 launch pushing_navigation nav2.launch.py              # Terminal 2
ros2 launch pushing_mission mission.launch.py              # Terminal 3
```

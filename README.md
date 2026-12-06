# autonomous-object-pushing
Autonomous Object-Pushing Challenge using ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox and Nav2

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

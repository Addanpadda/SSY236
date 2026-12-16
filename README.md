# SSY236

## Devcontainer

ROS 2 Humble with the TIAGo simulation (Gazebo Classic) runs in a devcontainer, so nothing needs to be installed or built on the host.

**Requirements:** Docker (running), VS Code with the *Dev Containers* extension, an X11 session (for the Gazebo/RViz windows).

1. Open this folder in VS Code and run **Dev Containers: Reopen in Container** (the first build takes a few minutes).
2. In the container terminal, build and launch manually, eg.:
   ```
   cd 02
   colcon build
   source install/setup.bash
   ros2 launch world_perception tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world
   ```

## Final: find the table and drive to it

`final/src/world_symbolic_perception` has a `GoToTable` behaviour tree next to the original `WorldPerception` tree. It finds the table by its colour in the head camera image and drives to it (`ApproachColorBehaviour`). It does not grasp anything.

From `final/src` inside the devcontainer:
```
./world_symbolic_perception/scripts/run_all.sh --build --tree GoToTable
```
This starts Gazebo, the table learning node, the tree executor and sends the tree. The learning node (T02) learns to recognise the table from the camera while the robot searches, and the tree steers with its detections; see the T02 section of `final/README.md`. Its view is on `/table_learning/image`, its online evaluation (confusion matrices, learning curve) in `final/src/world_symbolic_perception/results/table_learning/`. Use `--tree WorldPerception` for the original continuous perception tree (needs MongoDB on `localhost:27017`).

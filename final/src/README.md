

# Package
In order to avoid renaming references, the package is still called "tiago_the_explorer" from project 4.

# Build and source
`colcon build`
`source install/setup.bash`

# Run
## Knowledge
### Clear
`python3 /path/to/ssy236-dependencies/kb_interface/test/clear_kb.py`
### Start inference
`ros2 launch kb_interface kb_interface.launch.py`
### Printer
`python3 /path/to/ssy236-dependencies/kb_interface/test/kb_state_debugger.py`

# Launch our package
`ros2 launch tiago_the_explorer tiago_gazebo.launch.py is_public_sim:=True base_type:=omni_base world_name:=custom_world navigation:=True slam:=True`

# Robot controller
`ros2 run teleop_twist_keyboard teleop_twist_keyboard --remap cmd_vel:=/mobile_base_controller/cmd_vel_unstamped`






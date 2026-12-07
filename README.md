*Running the project*

Then, make sure you run `source /opt/ros/<DISTRO>/setup.bash` every time you open a new terminal before running any `ros2` commands. This is to ensure the environment is set up for ros2. Alternatively, you can add this to your `bash.rc` file so you don't have to run this every time.

Additionally, every time you build the workspace, you need to source the setup file in the `install` folder by running `source <path to project>/install/setup.bash` (`source install/setup.bash` if you're in the root project directory) in the terminal you are running from.

*Editing code*

When editing code, ONLY edit files in the `src/` folder from the main directory. Do NOT edit anything else (`build` stores intermediate files after compiling code, `install` has the executables after compilation, `log` has debugging information).

When making changes: you will need to rebuild executables and refresh the environment. So, run these before running nodes:
`colcon build` (or `colcon build --packages-select <package_name>`)
`source install/setup.bash`

*Running the entire project*

Use the `start_all.sh` to start all nodes at the same time. This will open in a separate terminal window.
Leave the tmux window with `tmux kill-session -t blackjack`

*Running nodes*

Card Detection Node
Run with: `ros2 run card_detection cd_node`
For testing images, run: `ros2 run card_detection cd_node --ros-args -p test_image:="<image path>"`

Arm Kinematics Node

Motor IDs are 1, 2, and 3 for the base motor, middle motor, and top motor, respectively

Set 0 angle for arms:
`x>d cfg-set-output 0`
`x>conf write`
Replace x with the motor id

Open the motor GUI with: `tview`
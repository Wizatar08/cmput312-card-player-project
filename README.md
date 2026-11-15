*Running the project*

Make sure you run `source /opt/ros/jazzy/setup.bash` every time you open a new terminal before running any `ros2` commands. This is to ensure the environment is set up for ros2. Alternatively, you can add this to your `bash.rc` file so you don't have to run this every time.

Additionally, every time you build the workspace, you need to source the setup file in the `install` folder (`source <path to project>/install/setup.bash`) in the terminal you are running from.

*Editing code*

When editing code, ONLY edit files in the `src/` folder from the main directory. Do NOT edit anything else (`build` stores intermediate files after compiling code, `install` has the executables after compilation, `log` has debugging information).
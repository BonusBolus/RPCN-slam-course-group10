# Docker and ROS data extraction: A2

This guide explains which terminals to open and where to run each command for A2. The workflow uses the bags under the repository's `bagfiles/` directory and saves its outputs under the matching exercise's `data/` folder.

## How the terminals connect

There are two environments, and each VS Code terminal can switch from one to the other:

- **WSL host**: The prompt looks like `lenve@...`. This is where Docker commands such as `./run_docker.sh` and `docker exec` run. It can access the repository files directly.
- **Container**: The prompt looks like `root@docker-desktop`. This is the Linux environment that contains ROS. After `./run_docker.sh`, Terminal 1 is attached to the container. `docker exec -it assignment_part_a bash` opens another shell in that **same running container**; it does not create a second container.

The two container shells are separate terminals but share the container's files and ROS environment. `roscore` runs the ROS master, which lets ROS nodes such as bag players and sensor listeners find and communicate with each other. Keep it running in Terminal 1 while the extractor runs in Terminal 2. Run `source /opt/ros/noetic/setup.bash` in each container shell to make ROS commands available there.

## A2: Extract IMU data from rosbag files

The A2 extractor plays every `.bag` file and records `/imu/data` as CSV, preserving the bagfile group folders.

### Before starting

- Open the repository in VS Code using its WSL/Linux environment. Use WSL terminals for the host commands below, not PowerShell.
- Confirm the bags are in the repository's `bagfiles/` directory. The supplied layout has `group6/`, `group8/`, and `group10/` subfolders.
- Build the A2 image once if it has not already been built, or if its Dockerfile has changed:

  ```bash
  cd /path/to/RPCN-slam-course-group10/RPCN_PART_A2
  docker build . -t rpcna
  ```

### Terminal 1: Start the container and ROS master

1. Open a VS Code terminal with a WSL/Linux prompt (for example, `lenve@...`), then go to the A2 folder:

   ```bash
   cd /path/to/RPCN-slam-course-group10/RPCN_PART_A2
   ```

2. Start the container:

   ```bash
   ./run_docker.sh
   ```

   The prompt should change to a container prompt, such as `root@docker-desktop`. If it does not, you are not inside the container yet.

3. In this container terminal, source ROS and start the master:

   ```bash
   source /opt/ros/noetic/setup.bash
   roscore
   ```

   Leave `roscore` running. Do not close this terminal while extraction is in progress.

### Terminal 2: Run the extractor

1. Open a **second** VS Code terminal with a WSL/Linux prompt. This is a host terminal, not the `root@docker-desktop` terminal.
2. Connect it to the already-running A2 container:

   ```bash
   docker exec -it assignment_part_a bash
   ```

   The prompt should now be a container prompt, such as `root@docker-desktop`.

3. Source ROS in this terminal too, then run the extractor:

   ```bash
   source /opt/ros/noetic/setup.bash
   bash /usr/local/bin/extract_imu_data.sh
   ```

The script plays each bag in turn. Wait for `Finished extracting ... bag(s)` before closing the terminal. The CSV files are written on the host under:

```text
RPCN_PART_A2/data/<group>/<bag-name>.csv
```

For example:

```text
RPCN_PART_A2/data/group10/_202611301535.32.csv
```

Existing CSVs with the same names are replaced when the script is run again.

### Stop the A2 session

After extraction finishes, press `Ctrl+C` in Terminal 1 to stop `roscore`. Then type `exit` in Terminal 2 and, once back at the container shell in Terminal 1, type `exit` there as well to stop the container.

### A2 troubleshooting

- **`/opt/ros/noetic/setup.bash: No such file or directory`**: The command was run on the WSL host. Run it only after the prompt changes to `root@docker-desktop`.
- **`docker: command not found`**: Docker commands such as `docker exec` belong in a WSL host terminal, not inside the container.
- **`ROS master is not running`**: Check that `roscore` is still running in Terminal 1. Both terminals must be connected to the same `assignment_part_a` container.
- **`Timed out waiting for a subscriber to /imu/data`**: Ensure the updated A2 container was started with `./run_docker.sh`, `roscore` is still running, and the bag contains the `/imu/data` topic. The extractor starts playback before attaching its listener.


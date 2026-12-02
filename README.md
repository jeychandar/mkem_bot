# mkem_bot
This repository contains the ROS 2 simulation environment (`mkem1883_wheeled`), behavior-based navigation controller (`mkem1883_controller`), task worlds, and evaluation scripts for running and analyzing autonomous mobile robot trials across three coordination mechanisms (**Priority**, **Action Selection**, and **Voting**) and 10 random seeds (`1, 2, 3, 4, 5, 6, 7, 8, 9, 11`).

---

## Repository Structure

```text
.
├── mkem1883_controller/   # ROS 2 controller package, experiment runner, evaluation & plotting scripts
├── mkem1883_wheeled/      # Robot URDF/xacro, meshes, Gazebo launch files, and world generator
├── results/               # Experiment logs, figures, CSV metrics, and ROS 2 bags
├── worlds/                # Generated SDF world files and JSON metadata
├── LICENSE
└── README.md
```

---

## Prerequisites

Ensure your ROS 2 workspace (`~/mkem_ws`) is built and sourced before running any commands:

```bash
source ~/mkem_ws/install/setup.bash
```

---

## Running a Single Trial

### 1. Generate Task Worlds (Terminal 1)

Generate the world model and initial robot pose for Seed 1:

```bash
source ~/mkem_ws/install/setup.bash
ros2 run mkem1883_wheeled generate_task_world.py --group 4 --seed 1 --out ~/mkem_ws/worlds
```

> **Note:** Running this script prints the starting pose for the seed (e.g., for Seed 1: `x:=-0.617 y:=-0.329 yaw:=-0.848`). Repeat this command for the remaining seeds (`2, 3, 4, 5, 6, 7, 8, 9, 11`) before launching simulations for those seeds.

---

### 2. Launch the Gazebo Simulation (Terminal 1)

Launch the simulation using the generated world file and its corresponding starting pose:

```bash
source ~/mkem_ws/install/setup.bash
ros2 launch mkem1883_wheeled sim.launch.py \
  world:=$HOME/mkem_ws/worlds/task_g4_s1.sdf \
  x:=-0.617 y:=-0.329 yaw:=-0.848
```

---

### 3. Record Telemetry with ROS 2 Bag (Terminal 2)

Create the bags directory and start recording the required topics:

```bash
source ~/mkem_ws/install/setup.bash
mkdir -p ~/mkem_ws/bags
ros2 bag record -o ~/mkem_ws/bags/priority_s1 --use-sim-time \
  /ground_truth/odom /odom /imu \
  /sonar/front /sonar/left /sonar/right \
  /bumper /cmd_vel
```

---

### 4. Run the Controller (Terminal 3)

Start the behavior controller with your chosen coordination mechanism (`priority`, `action_selection`, or `voting`):

```bash
source ~/mkem_ws/install/setup.bash
ros2 run mkem1883_controller controller --ros-args \
  -p mechanism:=priority \
  -p heading_a_deg:=180.0 \
  -p heading_b_deg:=90.0 \
  -p exit_on_complete:=true
```

---

### 5. Stop the Trial Cleanly

Once **Terminal 3** prints `Task sequence completed` and exits:
1. Press `Ctrl+C` in **Terminal 2** to stop recording and close the rosbag cleanly.
2. Press `Ctrl+C` in **Terminal 1** to shut down Gazebo.

---

## Evaluating a Single Bag

Open **Terminal 4**, navigate to the repository root directory, and run the evaluation script:

```bash
source ~/mkem_ws/install/setup.bash
cd /path/to/mkem1883_wheeled

python3 mkem1883_controller/mkem1883_controller/evaluate_bags.py \
  --bag ~/mkem_ws/bags/priority_s1 \
  --world-json ~/mkem_ws/worlds/task_g4_s1.json
```

---

## Batch Experiment (All 30 Trials)

To automatically run all **3 mechanisms × 10 seeds (30 trials)**, compute metrics, and generate plots, open a new terminal, source your workspace, and run the following three commands in order:

```bash
source ~/mkem_ws/install/setup.bash
```

### 1. Run All 30 Headless Trials
Launches Gazebo in headless mode, runs all seeds (`1, 2, 3, 4, 5, 6, 7, 8, 9, 11`) across all three mechanisms (`priority`, `action_selection`, `voting`) sequentially, and records the corresponding ROS 2 bags:

```bash
python3 mkem1883_controller/mkem1883_controller/run_experiment.py \
  --group 4 \
  --out-dir results
```

### 2. Evaluate All Bags and Export Metrics
Reads all recorded bags, computes performance metrics, and exports the summary CSV for all 30 trials:

```bash
python3 mkem1883_controller/mkem1883_controller/evaluate_bags.py \
  --bags-dir results/bags \
  --out-csv results/group4_results.csv
```

### 3. Generate Plots
Generates trajectory overlays, time-series plots, and metric summary figures from the bags and CSV:

```bash
python3 mkem1883_controller/mkem1883_controller/plot_results.py \
  --bags-dir results/bags \
  --csv results/group4_results.csv \
  --seed 1 \
  --out-dir results/figures
```

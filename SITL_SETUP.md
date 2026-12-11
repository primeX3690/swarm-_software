# Multi-vehicle PX4 SITL on Ubuntu or WSL2

`SIM_MODE=STANDALONE` opens the existing Ursina application with its configured SwarmOS profile. `SIM_MODE=SITL` opens a separate telemetry viewer with a fleet banner, per-aircraft state and a persistent coverage grid. It uses the existing `pymavlink` dependency and receives packets on IPv4 loopback. PX4 and the viewer need to run in the same Linux environment.

## 1. Install and build PX4

Use Ubuntu 24.04, either directly or in WSL2. Run from a Linux terminal. These commands use PX4 v1.16.0 and its pinned Gazebo assets. The PX4 installer installs the Ubuntu build and Gazebo packages. [PX4 Ubuntu setup](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu)

```bash
sudo apt-get update
sudo apt-get install -y git python3-venv
git clone --recursive --branch v1.16.0 https://github.com/PX4/PX4-Autopilot.git "$HOME/PX4-Autopilot"
bash "$HOME/PX4-Autopilot/Tools/setup/ubuntu.sh" --no-nuttx
```

Restart Ubuntu or restart the WSL distribution after installation. Then build the POSIX SITL executable and Gazebo plugins. Two parallel jobs limit build memory on an 8 GB machine.

```bash
make -C "$HOME/PX4-Autopilot" -j2 px4_sitl_default px4 px4_gz_plugins
```

## 2. Prepare SwarmOS

In the SwarmOS checkout, create a Linux Python environment. The following commands use a venv in the Linux home directory so they also work when the checkout is on a Windows drive.

```bash
python3 -m venv "$HOME/.swarmos-sitl-venv"
source "$HOME/.swarmos-sitl-venv/bin/activate"
python -m pip install -r requirements.txt
```

Run the civilian standalone checks before launching PX4.

```bash
python validate_sitl.py --report reports/sitl_offline.json
```

## 3. Launch headless PX4 instances

In a Linux terminal in the SwarmOS checkout, run the launcher. It starts one headless Gazebo server and two PX4 x500 instances by default. Start with two on an 8 GB laptop. Increase `DRONES` up to 10 when resources permit. PX4 v1.16 reuses UDP port 14549 beyond ten instances. [PX4 headless simulation](https://docs.px4.io/v1.16/en/sim_gazebo_gz/#headless-mode), [PX4 SITL UDP defaults](https://docs.px4.io/v1.16/en/simulation/#default-px4-mavlink-udp-ports)

```bash
PX4_DIR="$HOME/PX4-Autopilot" DRONES=2 bash launch_px4_sitl.sh
```

Keep that terminal open. The launcher prints the log directory and maps drone `i` to MAVLink system ID `i + 1` and UDP listener port `14540 + i`. The grid places x500s 30 m apart in one Gazebo world. Press `Ctrl+C` to stop the processes started by this launcher.

## 4. Validate telemetry or open the viewer

In a second Linux terminal in the same checkout, run the telemetry check. `--live` adds the telemetry check to the civilian offline suite. Use the same drone count as the launcher in either case.

```bash
source "$HOME/.swarmos-sitl-venv/bin/activate"
python validate_sitl.py --telemetry-only --drones 2 --timeout 60 --report reports/sitl_px4_telemetry.json
```

After the check exits, you can use the same ports in the viewer. The Ursina window needs a desktop session or WSLg. Start the viewer while the aircraft are on the ground so it can anchor each local NED frame to its launcher pad. The coverage grid shows received airborne positions. GPS fix and EKF status are the reported MAVLink values. [MAVLink message reference](https://mavlink.io/en/messages/common.html)

```bash
SIM_MODE=SITL python sitl_bridge.py --drones 2
```

To open the original interactive simulator, use the standalone entry point. PX4 and `pymavlink` are optional for this selection.

```bash
SIM_MODE=STANDALONE python sitl_bridge.py
```

## Reading the report

| Evidence field | What the check measures |
| --- | --- |
| `standalone` | Civilian sector missions and formation presets using the existing engine, plus civilian survey behavior during synthetic GPS/link loss and removal of a survey aircraft. |
| `in_process_mesh` | Authenticated TDMA membership, unique slots, signed DAG replication and capability routing for four simulation role profiles. |
| `synthetic_trajectory` | Swept separation margins and the 5 cm **radial** touchdown-error evaluator, using fixture tracks and explicit pad-lock evidence. |
| `live_loopback_mavlink` | Fresh messages for the expected PX4 system on each local port, including pose, attitude, battery, GPS, landed state and estimator flags. |

The launcher uses x500 physics for every instance. The viewer's SMALL, MID, HEAVY and HALE_RELAY labels describe the simulated roles. The 5 cm check exercises measurement and stage acceptance on synthetic data. PX4 flight behavior and measured precision landings require independent evidence. The report records `hitl_readiness: NOT_ASSESSED` and exits with code 1 if a requested check fails.

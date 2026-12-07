# docker_files - NDT1.0

## Overview

This repository contains the Dockerfiles, Docker Compose configurations and Tmuxinator configurations used to deploy the AutoPilotNDT software stack for the miniThex fully actuated UAV.

The deployment provides an isolated and reproducible development environment, allowing the required ROS, GenoM, Gazebo, FAST-LIVO2 and graphical user interface components to operate without requiring their dependencies to be installed directly on the host.

The current simulation deployment uses two Docker containers:

| Container | Main functionality |
|---|---|
| GenoM container | GenoM components, Gazebo Classic, high-level controller, ROS bridge, React GUI and LiDAR point cloud exporter |
| ROS Noetic SLAM container | FAST-LIVO2, LiDAR preprocessing and RViz visualization |

Both containers use host networking, allowing their ROS components to communicate through a common ROS master.

The current deployment also uses host-mounted source repositories, allowing the software to be developed and maintained directly from the host while preserving the isolated execution environments provided by Docker.

## Installation and usage

### Prerequisites

The current simulation configuration requires:

- Linux host operating system (Ubuntu 24.04 tested).
- Docker Engine with Docker Compose and BuildKit support.
- NVIDIA graphics card with compatible host drivers.
- NVIDIA Container Toolkit.
- X11 graphical session with accessible Xauthority credentials.
- Git and SSH authentication configured for GitHub and GitLab.
- Access to the following repositories:

| Organization | Repository |
|---|---|
| CroboticSolutions | [docker_files](https://github.com/CroboticSolutions/docker_files) |
| CroboticSolutions | [genom_ros_ctl](https://github.com/CroboticSolutions/genom_ros_ctl) |
| CroboticSolutions | [FAST-LIVO2](https://github.com/CroboticSolutions/FAST-LIVO2) |
| CroboticSolutions | [ros_gui_bridge](https://github.com/CroboticSolutions/ros_gui_bridge) |
| CroboticSolutions | [minithex_react_gui](https://github.com/CroboticSolutions/minithex_react_gui) |
| CroboticSolutions | [webrtc_test](https://github.com/CroboticSolutions/webrtc_test) |
| AIR-TEAM | [minithex-cntrl-python-scripts](https://gitlab.com/AIR-TEAM/minithex-cntrl-python-scripts) |
| AIR-TEAM | [air-phynt-genom3](https://gitlab.com/AIR-TEAM/air-phynt-genom3) |
| DFKI-NI | [rospy_message_converter](https://github.com/DFKI-NI/rospy_message_converter) |

ROS, GenoM, Gazebo and the development dependencies are provided by the Docker images and do not need to be installed directly on the host.

### Source repositories

Create a common directory containing the six AutoPilotNDT repositories:

```bash
mkdir -p ~/projects/autopilot_ndt
cd ~/projects/autopilot_ndt
```

Clone the `NDT_1.0` branch of each repository:

```bash
git clone -b NDT_1.0 \
    git@github.com:CroboticSolutions/docker_files.git

git clone -b NDT_1.0 \
    git@github.com:CroboticSolutions/genom_ros_ctl.git

git clone -b NDT_1.0 \
    git@github.com:CroboticSolutions/FAST-LIVO2.git

git clone -b NDT_1.0 \
    git@github.com:CroboticSolutions/ros_gui_bridge.git

git clone -b NDT_1.0 \
    git@github.com:CroboticSolutions/minithex_react_gui.git

git clone -b NDT_1.0 \
    git@gitlab.com:AIR-TEAM/minithex-cntrl-python-scripts.git
```

The resulting directory structure should be:

```text
autopilot_ndt/
├── docker_files/
├── FAST-LIVO2/
├── genom_ros_ctl/
├── minithex-cntrl-python-scripts/
├── minithex_react_gui/
└── ros_gui_bridge/
```

Define the root directory used by the Docker Compose configuration:

```bash
export AUTOPILOT_NDT_ROOT="$HOME/projects/autopilot_ndt"
```

This variable must point to the directory containing all six repositories.

### Docker image generation

Before building the images, ensure that the required SSH key is available through the SSH agent:

```bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519
```

The SSH key must be registered with the corresponding GitHub and GitLab accounts.

#### GenoM image

Build the GenoM image with Gazebo Classic, ROS integration and React GUI support:

```bash
cd "$AUTOPILOT_NDT_ROOT/docker_files/genom/gz_classic"

docker build \
    --progress=plain \
    --ssh default \
    --target react_ui \
    --build-arg MIDDLEWARE=ros \
    --build-arg SETUP_CATKIN=true \
    --build-arg SETUP_ROS_GENOM_BRIDGE=true \
    -t genom_img:gz_classic_react .
```

#### ROS Noetic SLAM image

Build the ROS Noetic image containing FAST-LIVO2:

```bash
cd "$AUTOPILOT_NDT_ROOT/docker_files/ros/noetic/FAST-LIVO2"

docker build \
    --progress=plain \
    --ssh default \
    --build-arg BUILD_SLAM=true \
    -t ros_slam_img:noetic .
```

Note that the FAST-LIVO2 Dockerfile is located inside `ros/noetic/FAST-LIVO2`, rather than directly inside `ros/noetic`.

### Docker container initialization

The main Docker Compose configuration is located in:

```text
composers/autopilot_ndt/docker-compose.yml
```

Before creating the containers, verify the host graphical session configuration:

```bash
echo "$DISPLAY"
echo "$XAUTHORITY"
```

The Xauthority file must exist and contain the credentials required to access the current graphical session.

Verify that the NVIDIA graphics card is available on the host:

```bash
nvidia-smi
```

Create and start the containers:

```bash
cd "$AUTOPILOT_NDT_ROOT/docker_files"

docker compose \
    -f composers/autopilot_ndt/docker-compose.yml \
    up -d --no-build
```

The running containers can be inspected using:

```bash
docker ps
```

### Initial workspace compilation

Since the source repositories are mounted from the host, the Catkin workspaces must be consistent with the mounted source files.

Enter the GenoM container and compile the workspace:

```bash
cd /root/catkin_ws
catkin_make
source devel/setup.bash
```

If FAST-LIVO2 requires recompilation, execute the following commands inside the ROS Noetic SLAM container:

```bash
cd /root/catkin_ws
catkin build fast_livo -j4
source devel/setup.bash
```

The two containers use different Catkin build procedures due to their respective software environments.

### Simulation execution

Inside the GenoM container, launch the simulation using:

```bash
tmuxinator start sim_minithex_demo
```

The simulation Tmuxinator configuration initializes the following components:

| Component | Functionality |
|---|---|
| Gazebo Classic | Simulated UAV and environment |
| GenoM components | State estimation, trajectory generation and flight control |
| High-level controller | FSM and SLAM-to-POM integration |
| React GUI | Web-based control and visualization |
| ROS bridge | Communication between ROS and the GUI |
| LiDAR point cloud exporter | Live registered point cloud visualization |

Once the required simulation components have been initialized, launch FAST-LIVO2 inside the ROS Noetic SLAM container:

```bash
roslaunch fast_livo mapping_sim.launch
```

The graphical user interface can then be accessed through the address provided by the React development server.

### Development and compilation

The current Docker Compose configuration mounts the source repositories from the host into their corresponding container directories.

| Repository | Container | Source directory |
|---|---|---|
| `genom_ros_ctl` | GenoM | `/root/catkin_ws/src/genom_ros_ctl` |
| `ros_gui_bridge` | GenoM | `/root/catkin_ws/src/ros_gui_bridge` |
| `minithex-cntrl-python-scripts` | GenoM | `/root/devel/minithex-cntrl-python-scripts` |
| `minithex_react_gui` | GenoM | `/root/devel/minithex_react_gui` |
| `FAST-LIVO2` | SLAM | `/root/catkin_ws/src/FAST-LIVO2` |

Source code modifications can therefore be performed directly on the host using a development environment such as Visual Studio Code.

Depending on the type of modification, different actions are required:

| Modification | Required action |
|---|---|
| Existing Python scripts | Restart the affected ROS nodes |
| ROS launch and YAML files | Restart the affected ROS nodes |
| FAST-LIVO2 C++ source files | Recompile inside the SLAM container and restart FAST-LIVO2 |
| GenoM ROS package definitions or dependencies | Recompile the corresponding Catkin workspace |
| React source files | Development server generally applies changes automatically |
| React dependencies | Execute `npm ci` inside the GenoM container |
| Gazebo model and world files | Restart the simulation |
| Docker Compose configuration | Recreate the affected containers |
| Dockerfiles and system dependencies | Rebuild the affected Docker images |

Git operations should be performed directly on the host repositories.

Rebuilding Docker images is therefore not necessary for most source code modifications.

## Changes introduced in NDT_1.0

### 1. NVIDIA graphics acceleration

**Modified components:** Docker Compose and simulation Tmuxinator configurations.

**Problem**

Gazebo and RViz were not consistently using the dedicated NVIDIA graphics card.

This resulted in poor rendering performance and low visualization frame rates, affecting the usability of the simulation environment.

**Solution**

NVIDIA GPU access and the corresponding OpenGL rendering configuration were integrated into the Docker deployment. The following environment variables were introduced:

```bash
__NV_PRIME_RENDER_OFFLOAD=1
__GLX_VENDOR_LIBRARY_NAME=nvidia
```

The Docker Compose configuration was also adapted to provide access to the NVIDIA GPU.

These modifications enable hardware-accelerated graphics rendering inside the containers. They do not transfer the CPU-based Gazebo physics calculations to the GPU.

**Validation**

A substantial improvement in Gazebo and RViz visualization performance was observed. RViz achieved approximately 30 FPS during the tested configuration. Gazebo achieved approximately 60 FPS during the tested configuration.

**Related commits:**

- [52e84f5 - Enable NVIDIA rendering and live LiDAR exporter in simulation](https://github.com/CroboticSolutions/docker_files/commit/52e84f5)
- [fe39b1f - Configure portable X11 authentication and NVIDIA rendering](https://github.com/CroboticSolutions/docker_files/commit/fe39b1f)

### 2. Correction of X11 graphical authentication

**Modified file:** `composers/autopilot_ndt/docker-compose.yml`

**Problem**

Gazebo and RViz could not access the host graphical session because the containers did not have the required X11 authentication credentials.

A temporary workaround consisted of granting graphical access manually using `xhost`. However, this required additional manual configuration and modified the X server access permissions. The X11 socket directory configuration also required correction.

**Solution**

The host Xauthority file is mounted into the containers using a read-only bind mount.

The container environment specifies:

```bash
XAUTHORITY=/tmp/host.Xauthority
```

The host X11 socket directory is mounted using:

```text
/tmp/.X11-unix
```

This allows graphical applications inside the containers to authenticate using the existing host graphical session credentials.

**Validation**

Gazebo and RViz successfully accessed the host graphical session without requiring the previous manual `xhost` workaround.

**Related commit:** [fe39b1f - Configure portable X11 authentication and NVIDIA rendering](https://github.com/CroboticSolutions/docker_files/commit/fe39b1f)

### 3. Automatic initialization of live LiDAR visualization

**Modified component:** `sim_minithex_demo.yml`

**Problem**

The live LiDAR point cloud exporter implemented in the `ros_gui_bridge` repository initially required manual execution. Consequently, launching the simulation did not automatically initialize all the components required for live point cloud visualization.

**Solution**

An additional pane was introduced into the simulation Tmuxinator configuration to execute the point cloud exporter. The registered point cloud provided by FAST-LIVO2 is automatically converted into the PLY file required by the React GUI.

**Validation**

Live LiDAR point cloud visualization was successfully initialized as part of the complete simulation startup procedure.

**Related commit:** [52e84f5 - Enable NVIDIA rendering and live LiDAR exporter in simulation](https://github.com/CroboticSolutions/docker_files/commit/52e84f5)

### 4. Integration of the NDT_1.0 repository branches

**Modified components:** GenoM and FAST-LIVO2 Dockerfiles.

**Problem**

The original Dockerfiles retrieved repository versions that did not contain the modifications introduced during the AutoPilotNDT software integration and debugging process. Consequently, rebuilding the Docker images did not necessarily reproduce the corrected software environment.

**Solution**

The repository branch references used by the Dockerfiles were updated to retrieve the corresponding `NDT_1.0` branches.

This integrates the corrected versions of the AutoPilotNDT repositories into the Docker image generation process.

**Related commit:** [5b3f58d - Build AutoPilotNDT from NDT_1.0 repository branches](https://github.com/CroboticSolutions/docker_files/commit/5b3f58d)

### 5. Integration of OpenGL diagnostic tools

**Modified components:** GenoM and ROS Noetic SLAM Dockerfiles.

**Problem**

The original Docker images did not include the OpenGL diagnostic tools required to verify which graphics renderer was being used inside the containers. This complicated the investigation of Gazebo and RViz rendering performance.

**Solution**

The corresponding OpenGL diagnostic tools were included in the Docker images.

The active OpenGL renderer can be inspected using:

```bash
glxinfo -B
```

This allows the user to verify whether graphical applications are using the dedicated NVIDIA GPU or an alternative rendering implementation.

**Related commit:** [05398c3 - Add OpenGL diagnostic tools to simulation images](https://github.com/CroboticSolutions/docker_files/commit/05398c3)

### 6. Standardization of FAST-LIVO2 OpenCV dependencies

**Modified file:** `ros/noetic/FAST-LIVO2/Dockerfile`

**Problem**

The original SLAM image configuration could introduce inconsistencies between the OpenCV dependencies used by ROS Noetic and those used during the compilation of FAST-LIVO2. These inconsistencies affected the reproducibility of the SLAM software environment.

**Solution**

The SLAM image was standardized on the system-provided OpenCV 4.2 version associated with the Ubuntu 20.04 and ROS Noetic environment. The dependency configuration was adapted to avoid conflicting OpenCV installations.

**Validation**

The FAST-LIVO2 Docker image was successfully rebuilt and tested within the clean simulation installation.

**Related commit:** [93166ce - Standardize SLAM dependencies on system OpenCV 4.2](https://github.com/CroboticSolutions/docker_files/commit/93166ce)

### 7. Host-mounted source repository architecture

**Modified file:** `composers/autopilot_ndt/docker-compose.yml`

**Problem**

The original deployment primarily relied on source repositories retrieved during Docker image generation.

Developing directly inside the containers made it more difficult to maintain consistent repository versions, track modifications and preserve changes when recreating the containers. Temporary file-specific bind mounts were initially used to integrate individual software corrections.

However, this approach became increasingly difficult to maintain as the number of modifications increased.

**Solution**

The Docker Compose configuration was adapted to mount the complete AutoPilotNDT source repositories from the host.

The common source directory is defined through:

```bash
AUTOPILOT_NDT_ROOT
```

The source repositories are maintained on the host, while compilation and execution remain inside their corresponding Docker containers.

A dedicated Docker volume is used for the React `node_modules` directory, preventing the source bind mount from hiding the installed application dependencies.

This architecture provides several advantages:

- Direct source code development from the host.
- Centralized Git repository management.
- Preservation of source code modifications when recreating containers.
- Reduced need to rebuild Docker images.
- Consistent development and execution environments.

**Validation**

The complete host-mounted architecture was tested through a clean installation of the AutoPilotNDT simulation environment.

**Related commit:** [6b5890a - Adopt host-mounted repositories for AutoPilotNDT simulation](https://github.com/CroboticSolutions/docker_files/commit/6b5890a)

### 8. Correction of the React image and Catkin environment initialization

**Modified component:** `genom/gz_classic/Dockerfile`

**Problem**

The original GenoM image generation procedure did not consistently retrieve the corrected React GUI implementation. 

Additionally, an incorrect Catkin environment setup command affected the initialization of the software environment.

**Solution**

The React source reference was updated to include the corrected GUI implementation.

The Catkin environment setup syntax was also corrected.

**Validation**

The GenoM image was successfully rebuilt, and the graphical user interface and ROS components were initialized during the clean simulation installation.

**Related commit:** [db1b59a - Build corrected React GUI and fix Catkin setup syntax](https://github.com/CroboticSolutions/docker_files/commit/db1b59a)

### 9. Reproducible React dependency installation

**Modified component:** `genom/gz_classic/Dockerfile`

**Problem**

Installing React dependencies using `npm install` did not guarantee that the exact dependency versions defined in the repository lock file would be installed consistently across different Docker builds.

This could introduce dependency differences between software environments.

**Solution**

The React dependency installation procedure was changed to:

```bash
npm ci
```

This installs the dependencies according to the existing `package-lock.json` file.

**Validation**

The React dependencies were successfully installed and the graphical user interface operated correctly during the clean installation.

**Related commit:** [e84d942 - Install React dependencies reproducibly using npm ci](https://github.com/CroboticSolutions/docker_files/commit/e84d942)

### 10. Preservation of existing PATH entries during GenoM initialization

**Modified component:** GenoM environment initialization.

**Problem**

The GenoM environment initialization overwrote the existing PATH environment variable. Consequently, executable paths configured by other software components could be lost.

In particular, this affected the availability of the Node.js and npm executables required by the React graphical user interface.

**Solution**

The GenoM environment initialization was modified to preserve the existing PATH entries while adding the directories required by GenoM.

This maintains access to the previously configured software executables.

**Validation**

The corrected environment initialization allowed the GenoM components and React graphical user interface to operate within the same container environment.

**Related commit:** [da108e0 - Preserve existing PATH during GenoM environment initialization](https://github.com/CroboticSolutions/docker_files/commit/da108e0)

## Validation status

The adapted Docker deployment was tested through a clean installation of the complete AutoPilotNDT simulation environment in December 2026.

The validation included:

- Generation of both Docker images.
- Initialization of the host-mounted source repositories.
- Catkin workspace compilation.
- Communication between the two Docker containers.
- NVIDIA-accelerated Gazebo and RViz visualization.
- Initialization of the GenoM components and high-level controller.
- FAST-LIVO2 odometry and mapping.
- SLAM-based POM state estimation.
- React graphical user interface operation.
- Live LiDAR point cloud visualization.
- UAV arming, takeoff, position commands, inspection and landing.

The current deployment provides a functional environment for simulation, software development and system integration.

## Known limitations and future work

- Further investigation of graphical session compatibility across different display configurations.
- Automation of the complete installation and startup procedures.
- Additional physical-platform validation of the latest integrated software baseline.

## Related repositories

- [FAST-LIVO2](https://github.com/CroboticSolutions/FAST-LIVO2/tree/NDT_1.0): LiDAR-inertial odometry and mapping.
- [genom_ros_ctl](https://github.com/CroboticSolutions/genom_ros_ctl/tree/NDT_1.0): high-level controller, GenoM configuration and SLAM-to-POM integration.
- [minithex-cntrl-python-scripts](https://gitlab.com/AIR-TEAM/minithex-cntrl-python-scripts/-/tree/NDT_1.0): GenoM startup scripts, Gazebo models and simulation environments.
- [ros_gui_bridge](https://github.com/CroboticSolutions/ros_gui_bridge/tree/NDT_1.0): ROS communication with the graphical user interface and live LiDAR point cloud export.
- [minithex_react_gui](https://github.com/CroboticSolutions/minithex_react_gui/tree/NDT_1.0): web-based UAV control and visualization.
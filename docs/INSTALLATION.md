# Installation Guide

Target stack: **Ubuntu 24.04 LTS · ROS 2 Jazzy · Gazebo Harmonic · Python 3.12 · GCC 13 · Node 22 LTS**.

This guide assumes nothing is installed. Part A covers Windows 11 + WSL2. Part B covers Ubuntu 24.04 itself
(the same for WSL2 and a native install). Part C covers the project's own dependencies.

> Commands prefixed with `PS>` run in **Windows PowerShell (as Administrator where stated)**.
> Commands prefixed with `$` run in the **Ubuntu shell**.

---

## Part A — Windows 11 + WSL2

### A1. Prerequisites

- Windows 11, virtualization enabled in firmware (verified on the dev machine: `VirtualizationFirmwareEnabled = True`)
- WSL ≥ 2.3 (`PS> wsl --version`). Update with `PS> wsl --update`.
- ≥ 30 GB free on the drive that will hold the distro. **On the dev machine C: has only ~12 GB free, so install on H:.**

### A2. Install Ubuntu 24.04 on a non-system drive

```powershell
PS> wsl --update
PS> New-Item -ItemType Directory -Force H:\WSL\Ubuntu-24.04
PS> wsl --install -d Ubuntu-24.04 --location H:\WSL\Ubuntu-24.04
```

Create your Linux user when prompted. If the distro was already installed on C:, move it instead:

```powershell
PS> wsl --shutdown
PS> wsl --manage Ubuntu-24.04 --move H:\WSL\Ubuntu-24.04
```

Make it the default distro (Docker Desktop's distro is currently the default):

```powershell
PS> wsl --set-default Ubuntu-24.04
```

### A3. Configure WSL resources

Create `C:\Users\<you>\.wslconfig`:

```ini
[wsl2]
memory=10GB          # leave ~6 GB for Windows
processors=12
swap=8GB
swapFile=H:\\WSL\\swap.vhdx
# Optional: lets Windows and WSL share 'localhost' in both directions
networkingMode=mirrored
```

Apply with `PS> wsl --shutdown`, then reopen Ubuntu.

### A4. Graphics (WSLg)

WSLg ships with WSL 2.x and provides X11/Wayland + GPU acceleration through Mesa's D3D12 driver.

1. Install the latest **NVIDIA** and **AMD** Windows drivers (do *not* install Linux GPU drivers inside WSL).
2. Verify inside Ubuntu after Part B:
   ```bash
   $ sudo apt install -y mesa-utils
   $ glxinfo -B | grep -E "OpenGL renderer|OpenGL version"
   ```
   You want a `D3D12 (NVIDIA GeForce RTX 3050 ...)` renderer and OpenGL ≥ 4.5.
3. If Gazebo GUI crashes or renders black (common on hybrid-GPU laptops):
   ```bash
   $ export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA   # prefer the discrete GPU
   $ gz sim --render-engine ogre shapes.sdf          # older Ogre1 engine
   $ LIBGL_ALWAYS_SOFTWARE=1 gz sim shapes.sdf       # last resort: CPU rendering
   ```
   Or skip the GUI entirely and use **headless mode** (Part D).

### A5. Work inside the Linux filesystem

Clone and build the repo under `~/` (e.g. `~/physica-robotics`), **not** under `/mnt/c` or `/mnt/h`.
Access it from Windows at `\\wsl$\Ubuntu-24.04\home\<you>\physica-robotics`, or use VS Code's
**WSL** extension (`$ code .` from the Ubuntu shell).

---

## Part B — Ubuntu 24.04: ROS 2 Jazzy + Gazebo Harmonic

### B1. Locale and base tools

```bash
$ sudo apt update && sudo apt upgrade -y
$ sudo apt install -y locales software-properties-common curl git build-essential
$ sudo locale-gen en_US en_US.UTF-8
$ sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
$ export LANG=en_US.UTF-8
$ sudo add-apt-repository -y universe
```

### B2. Add the ROS 2 apt repository

The ROS project distributes its apt source via the `ros2-apt-source` package:

```bash
$ export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
$ curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
$ sudo dpkg -i /tmp/ros2-apt-source.deb
$ sudo apt update
```

(If this method changes, follow https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html.)

### B3. Install ROS 2 Jazzy, Gazebo Harmonic and tooling

```bash
$ sudo apt install -y \
    ros-jazzy-desktop \
    ros-dev-tools \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-launch-testing ros-jazzy-launch-testing-ament-cmake
```

`ros-jazzy-ros-gz` pulls in **Gazebo Harmonic** (gz-sim 8) — the version officially paired with Jazzy.
Do not install a different Gazebo release from packages.osrfoundation.org alongside it.

### B4. Environment and rosdep

```bash
$ echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
$ source ~/.bashrc
$ sudo rosdep init        # only once per machine; ignore "already initialized"
$ rosdep update
```

### B5. Verify ROS 2 and Gazebo

```bash
# Terminal 1
$ ros2 run demo_nodes_cpp talker
# Terminal 2 — a Python node receiving from a C++ node
$ ros2 run demo_nodes_py listener

$ gz sim --version              # expect 8.x
$ gz sim -v4 shapes.sdf         # GUI test (skip if using headless)
$ gz sim -s -r --headless-rendering -v4 shapes.sdf   # headless test, Ctrl+C to quit
```

---

## Part C — Project dependencies

### C1. C++ and Python system packages

```bash
$ sudo apt install -y \
    cmake clang-format clang-tidy \
    python3-pip python3-venv python3-opencv python3-numpy python3-pytest python3-psutil \
    libgtest-dev
```

### C2. Python virtual environment (for packages not in apt)

Ubuntu 24.04 forbids `pip install` into the system interpreter (PEP 668). ROS 2 needs the system
Python 3.12, so create a venv that *can see* system packages:

```bash
$ python3 -m venv --system-site-packages ~/physica-venv
$ source ~/physica-venv/bin/activate
$ pip install onnxruntime fastapi "uvicorn[standard]" pydantic ruff matplotlib
$ touch ~/physica-venv/COLCON_IGNORE
```

Always activate the venv *after* sourcing ROS. The project's Python packages use
`/usr/bin/env python3` shebangs so ROS nodes run inside the active venv.

### C3. Node.js 22 LTS (dashboard)

```bash
$ curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.40.1/install.sh | bash
$ source ~/.bashrc
$ nvm install 22
$ node --version   # v22.x
```

(The Windows Node 20.18 on the dev machine is too old for current Vite.)

### C4. Clone and build (from Phase 1 onward)

```bash
$ cd ~ && git clone <repo-url> physica-robotics    # or copy from H:\Physica
$ cd ~/physica-robotics/ros2_ws
$ rosdep install --from-paths src --ignore-src -y
$ colcon build --symlink-install
$ source install/setup.bash
$ colcon test && colcon test-result --verbose
```

---

## Part D — Headless simulation

Use this when the Gazebo GUI is unavailable (CI, SSH, broken WSLg graphics):

```bash
$ ros2 launch physica_bringup sim.launch.py headless:=true     # available from Phase 2
```

Under the hood this runs `gz sim -s -r --headless-rendering <world>` (server only; camera sensors still
render via EGL). Visualize with RViz2 or the dashboard instead.

---

## Part E — Native Ubuntu 24.04

Skip Part A. Follow Parts B–D unchanged. GPU: install the proprietary NVIDIA driver
(`sudo ubuntu-drivers install`) for Gazebo GUI performance.

---

## Part F — Fedora (or any non-Ubuntu Linux) via container

ROS 2 Jazzy only ships packages for Ubuntu 24.04, so on Fedora the project runs inside the
official ROS image with rootless podman (preinstalled on Fedora Workstation; docker also works).

```bash
cd ~/Desktop/Physica
scripts/dev_container.sh          # once: creates "physica-dev" from ros:jazzy-ros-base and installs
                                  # Gazebo Harmonic, ros2_control, OpenCV, FastAPI, ONNX Runtime (~3 GB)
scripts/ros_shell.sh scripts/build.sh                      # build + test
scripts/ros_shell.sh ros2 launch physica_bringup full.launch.py world:=arena headless:=true
scripts/ros_shell.sh                                       # interactive shell, workspace sourced
```

After a reboot run `scripts/dev_container.sh` again (it just starts the existing container).
`ros_shell.sh` execs into `physica-dev` if it is running, otherwise falls back to a throwaway
container from `PHYSICA_IMAGE` (default `localhost/physica-dev:jazzy` if built, else
`ros:jazzy-ros-base`).

Why not `podman build -f docker/Containerfile`? Committing the ~2.5 GB layer needs 2–3× that in
temporary space; on the development machine (7.5 GB free) it failed with "no space left on
device". Installing into a running container avoids the commit. `docker/Containerfile` is kept for
machines (and CI) with enough disk.

### Optional: keep Physica's containers on a separate data partition

The image is ~3.8 GB. To keep it off a full system disk, give Physica its own podman store.
`ros_shell.sh` and `dev_container.sh` use it automatically when
`~/.config/physica/storage.conf` exists; other projects keep the default store.

1. Create a directory you own on the data partition, e.g. `/mnt/data/physica-data`, with
   subdirectories `containers` and `tmp`.
2. Write `~/.config/physica/storage.conf`:
   ```ini
   [storage]
   driver = "overlay"
   graphroot = "/mnt/data/physica-data/containers"
   runroot = "/run/user/1000/physica-containers"
   ```
3. Build the image there and create the container:
   ```bash
   export CONTAINERS_STORAGE_CONF=~/.config/physica/storage.conf TMPDIR=/mnt/data/physica-data/tmp
   podman build -t localhost/physica-dev:jazzy -f docker/Containerfile docker/   # ~10 min
   scripts/dev_container.sh          # creates physica-dev from the image
   ```

The partition must be mounted before using the scripts. A partition opened in the file manager
(`/run/media/...`) is unmounted at logout; for a permanent mount add an `/etc/fstab` line such as
`UUID=<uuid> /mnt/data ext4 defaults,nofail 0 2`.

The container uses host networking (DDS discovery, ports 7400/8000 reachable from the host
browser) and disables SELinux relabelling of the checkout. Build artefacts in
`ros2_ws/{build,install,log}` are owned by your user (rootless podman maps container root to you).

Gazebo runs headless in the container (`headless:=true`, EGL software rendering via Mesa). A GUI
would need the display socket and `/dev/dri` passed in; not set up (PLAN risk R15). The
dashboard (http://localhost:8000) gives a 2D live view instead.

The dashboard is built on the host with Node 22: `cd dashboard && npm ci && npm run build`.

---

## Troubleshooting quick reference

| Symptom | Fix |
|---|---|
| `wsl --install` fails: not enough space | Use `--location` on a drive with ≥ 30 GB free |
| `ros2: command not found` | `source /opt/ros/jazzy/setup.bash` |
| Talker/listener don't see each other | Same `ROS_DOMAIN_ID` in both shells; check `ROS_LOCALHOST_ONLY`/`ROS_AUTOMATIC_DISCOVERY_RANGE` |
| `error: externally-managed-environment` | Activate the venv (C2) |
| Gazebo GUI black/crash | See A4; or use headless mode |
| Very slow `colcon build` | Repo is on `/mnt/...`; move it to `~/` |
| Dashboard not reachable from Windows browser | Use `http://localhost:<port>`; enable `networkingMode=mirrored` |
| Two runs disturb each other (odd latencies, duplicate action servers) | Use different `ROS_DOMAIN_ID`s; `scripts/ros_shell.sh scripts/stop_sim.sh` kills leftovers |
| Python node uses ~100 % CPU in simulation | It runs with `use_sim_time:=true` and processes 250 Hz `/clock`; use wall time |

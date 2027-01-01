# Simulation environment setup (`v2v` container, WSL2, macOS)

How to build the toolchain in the `v2v` container layout. The `sumo-project` container has its own
layout (`/opt/...`), which the scripts use by default. For this layout, set before using `scripts/`:

```bash
export OMNETPP_ROOT=~/src/omnetpp-6.2.0 VEINS_HOME=~/src/veins PLEXE_HOME=~/src/plexe
export SUMO_HOME=$OMNETPP_ROOT/.venv/lib/python3.12/site-packages/sumo
```

The container sees only the mounted folder, so clone this repository inside it. Plexe stays
unmodified: the project's C++ is built by `scripts/build.sh`.

Team setup notes (from setup session, 24 Oct 2026; CARLA added 7 Dec 2026; macOS added 7 Dec 2026).

## Team overview (who uses what)
| Teammate OS | Plexe stack (OMNeT++/Veins/Plexe/SUMO) | CARLA 0.9.11 |
|---|---|---|
| Linux (Fedora) | Docker container `v2v` (Ubuntu 24.04) | Inside `v2v`, OpenGL, works (slow on iGPU) |
| Windows | WSL2 + Docker Desktop, same image (or plain Ubuntu 24.04 in WSL2) | Same steps via WSL; untested |
| macOS | **Native install** (no Docker) — see macOS section | **Not supported on macOS** — use the Linux machine or a lab PC |

Everyone uses the SAME versions so results are comparable.

## Versions (from Plexe 3.2 build page, tested on Ubuntu 24.04 and macOS 15.6.1)
- Ubuntu 24.04 (in Docker) — Linux/Windows
- OMNeT++ 6.2.0
- Veins 5.3.1
- Plexe 3.2
- SUMO 1.22.0 — do NOT go above 1.22.0 (Veins 5.3.1 doesn't support newer TraCI API)
- CARLA 0.9.11 (version required by the professor; client needs Python 3.7; Linux/Windows only)

## Folder layout (Fedora host)
- `docker/v2v/Dockerfile` (this repository) — image definition
- `~/v2v/` — mounted as `/home/dev` inside the container (all sources, builds, results, .bashrc live here and persist)
- `~/v2v/src/` = `~/src` inside container (omnetpp-6.2.0, veins, plexe, carla)

## Dockerfile
See [docker/v2v/Dockerfile](../docker/v2v/Dockerfile).

## Host setup (Fedora)
1. Install **Docker Engine** (docker-ce), NOT Docker Desktop:
   ```bash
   sudo dnf -y install dnf-plugins-core xhost
   sudo dnf config-manager addrepo --from-repofile=https://download.docker.com/linux/fedora/docker-ce.repo
   sudo dnf -y install docker-ce docker-ce-cli containerd.io
   sudo systemctl enable --now docker
   sudo usermod -aG docker $USER   # log out/in
   docker context use default
   ```
2. Build image:
   ```bash
   cd docker/v2v
   docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) -t v2v-ubuntu .
   ```
3. Create container (GUI via X11):
   ```bash
   xhost +local:
   docker run -it --name v2v \
     -e DISPLAY=$DISPLAY \
     -v /tmp/.X11-unix:/tmp/.X11-unix \
     -v $HOME/v2v:/home/dev \
     --device /dev/dri --shm-size=2g \
     --security-opt label=disable \
     v2v-ubuntu bash
   ```

## Inside the container (Linux/Windows)
```bash
# OMNeT++ (archive omnetpp-6.2.0-linux-x86_64.tgz must be in ~/src)
cd ~/src
wget https://github.com/omnetpp/omnetpp/releases/download/omnetpp-6.2.0/omnetpp-6.2.0-linux-x86_64.tgz  # if not downloaded
tar xzf omnetpp-6.2.0-linux-x86_64.tgz && cd omnetpp-6.2.0
python3 -m venv .venv && source .venv/bin/activate
pip install -r python/requirements.txt
source setenv
./configure WITH_OSG=no
make -j$(nproc)

# SUMO 1.22.0 (includes sumo-gui)
pip install eclipse-sumo==1.22.0

# Veins + Plexe
cd ~/src
wget https://github.com/sommer/veins/archive/refs/tags/veins-5.3.1.zip
wget https://github.com/michele-segata/plexe/archive/refs/tags/plexe-3.2.zip
unzip veins-5.3.1.zip && mv veins-veins-5.3.1 veins
unzip plexe-3.2.zip && mv plexe-plexe-3.2 plexe
cd veins && ./configure && make -j$(nproc)
cd ../plexe && ./configure --with-veins=../veins && make -j$(nproc)

# Environment on every shell
cat >> ~/.bashrc <<'EOF'
source ~/src/omnetpp-6.2.0/.venv/bin/activate
source ~/src/omnetpp-6.2.0/setenv
export SUMO_HOME=$(python -c "import sumo; print(sumo.SUMO_HOME)")
cd ~/src/plexe && source setenv && cd ~
EOF

# Analysis
pip install pandas scipy matplotlib
```
Test: `sumo-gui`, `omnetpp` (IDE), then Plexe tutorial "Example 1 – Running Plexe" (veins_launchd in a second terminal).

## macOS (native install, no Docker)
Why native: Plexe officially supports macOS (tested on macOS 15.6.1), OMNeT++ ships native macOS builds, and Docker on Mac runs in a VM with poor GUI/OpenGL support. Not yet tested by the team — report problems.

1. Check chip: Apple menu → About This Mac (Apple M-series = aarch64, Intel = x86_64).
2. Tools:
   ```bash
   xcode-select --install
   # Install Homebrew from https://brew.sh, then:
   brew install python@3.12 wget
   ```
   Install **XQuartz** (https://www.xquartz.org) — needed for sumo-gui. Log out/in afterwards.
3. OMNeT++ 6.2.0: download `omnetpp-6.2.0-macos-aarch64.tgz` (Apple Silicon) or `omnetpp-6.2.0-macos-x86_64.tgz` (Intel only — never the x86_64 build under Rosetta) from https://omnetpp.org/download/old into `~/src`:
   ```bash
   cd ~/src && tar xzf omnetpp-6.2.0-macos-*.tgz && cd omnetpp-6.2.0
   ./install.sh        # installs Homebrew dependencies + builds (follow prompts)
   ```
   If install.sh is not used / fails, manual way:
   ```bash
   python3 -m venv .venv --upgrade-deps --clear --prompt "omnetpp/.venv"
   source .venv/bin/activate
   pip install -r python/requirements.txt
   source setenv
   ./configure WITH_OSG=no
   make -j$(sysctl -n hw.ncpu)
   ```
   Plexe's macOS notes (MacPorts variant: qt6 on PATH, system clang, configure edits) are at https://plexe.car2x.org/building/ — use them if the build can't find Qt.
4. SUMO 1.22.0 (inside the OMNeT++ venv): `pip install eclipse-sumo==1.22.0`
5. Veins + Plexe: same commands as Linux, but `make -j$(sysctl -n hw.ncpu)`.
6. Environment: macOS uses zsh, so put the 4 environment lines in `~/.zshrc` instead of `~/.bashrc`.
7. Known issue: "cMersenneTwister is not a subclass of cRNG" when running → see Plexe FAQ https://plexe.car2x.org/faq
8. CARLA: not available for macOS. The Mac teammate works on Plexe/OMNeT++ parts (controllers, FSMs, network, analysis); CARLA runs on the Linux machine or a lab PC.

## CARLA 0.9.11 (Linux / Windows-WSL)
The official tar.gz download (carla-releases S3) is no longer available. Files are copied out of the official Docker image instead; no NVIDIA GPU needed for this, and CARLA then runs inside the `v2v` container with OpenGL (works on an integrated GPU, slowly).

On the host:
```bash
docker pull carlasim/carla:0.9.11          # ~4.35 GB download
docker create --name carla-tmp carlasim/carla:0.9.11
docker cp carla-tmp:/home/carla ~/v2v/src/carla
docker rm carla-tmp
docker rmi carlasim/carla:0.9.11           # optional, frees space
```
Inside the container:
```bash
sudo apt-get update
sudo apt-get install -y libomp5 libvulkan1 mesa-vulkan-drivers libgl1-mesa-dri xdg-user-dirs
cd ~/src/carla
./CarlaUE4.sh -opengl -quality-level=Low -ResX=800 -ResY=600 -nosound   # or -vulkan
```
Python 3.7 client (separate terminal, since .bashrc loads the OMNeT++ venv):
```bash
cd ~ && wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash Miniconda3-latest-Linux-x86_64.sh -b -p ~/miniconda3
~/miniconda3/bin/conda create -y -n carla37 python=3.7
source ~/miniconda3/bin/activate carla37
pip install pygame numpy networkx
export PYTHONPATH=$PYTHONPATH:~/src/carla/PythonAPI/carla/dist/carla-0.9.11-py3.7-linux-x86_64.egg
python -c "import carla; print('ok')"
python ~/src/carla/PythonAPI/examples/spawn_npc.py
```
SUMO bridge (not yet tested; SUMO 1.22's Python tools may need a newer Python than 3.7):
```bash
cd ~/src/carla/Co-Simulation/Sumo
python run_synchronization.py examples/Town04.sumocfg --sumo-gui
```
Notes: apt packages installed by hand are lost if the container is recreated → add them to the Dockerfile. Integrated GPU = low FPS; a lab PC with NVIDIA GPU (≥ RTX 2070, 6 GB VRAM) is recommended for real runs. OpenCDA (cooperative driving framework with platooning) is tested on CARLA 0.9.11/0.9.12 — possibly why this version was chosen.

## Daily use (Linux/Windows)
- Start: `xhost +local:` (after each reboot, Linux only), then `docker start -ai v2v`
- Extra terminal: `docker exec -it v2v bash`
- Edit code from host in the mounted folder with any editor.
- Mac: no container; just open a terminal (env loaded from ~/.zshrc).

## Problems hit and fixes
- **"mounts denied: /tmp/.X11-unix is not shared"** → was using Docker Desktop on Linux (runs in a VM, can't share the X11 socket). Fix: switch to Docker Engine (`docker context use default`) and rebuild image.
- **"pull access denied for v2v-ubuntu"** → image not built in the current Docker engine/context (images with and without `sudo` are separate). Build again; use either always `sudo` or the docker group, not mixed.
- **Dockerfile exit code 4 at useradd/groupadd** → UID/GID 1000 already taken by Ubuntu 24.04's default `ubuntu` user/group. Fixed with the robust RUN line above.
- **tar: omnetpp-6.2.0-linux-x86_64.tgz not found** → archive wasn't in `~/src`. Move/download it there; remove stray `~/src/.venv` if created.
- **"Warning: overwriting previous environment"** when sourcing .bashrc → harmless (setenv sourced twice in same shell).
- **sumo-gui text too small** → sumo-gui uses FOX, not Qt (QT_SCALE_FACTOR does nothing). `mkdir -p ~/.foxrc && echo 'normalfont="Sans,140"' >> ~/.foxrc/Desktop`.
- **CARLA tar.gz link dead** → copy files from `carlasim/carla:0.9.11` Docker image (see CARLA section).
- **`docker-credential-desktop: executable file not found`** on pull → leftover Docker Desktop config on Linux. `sed -i '/"credsStore"/d' ~/.docker/config.json` (backup first). Do NOT do this on Windows/WSL or Mac where Docker Desktop is in use.

## Windows teammate
- Need Windows 11 or Windows 10 build 19044+ (WSLg for GUI), WSL2 + Ubuntu, Docker Desktop with WSL integration.
- Run docker commands from the WSL Ubuntu terminal, not PowerShell. Run command:
  ```bash
  docker run -it --name v2v \
    -e DISPLAY=$DISPLAY -e WAYLAND_DISPLAY=$WAYLAND_DISPLAY -e XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR \
    -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg \
    -v $HOME/v2v:/home/dev --shm-size=2g \
    v2v-ubuntu bash
  ```
- Keep files in the WSL filesystem (`~/v2v`), never `/mnt/c` (slow builds).
- Simpler alternative: Ubuntu 24.04 in WSL2 directly (no Docker), follow the "Inside the container" steps.
- CARLA in WSL: GPU access goes through WSLg; untested.

## Performance
Docker Engine on Linux: negligible CPU/memory overhead; code on bind mount avoids OverlayFS write penalty. Docker Desktop (Windows/Mac) and WSL2 add VM overhead.

## Sources
- Plexe building guide: https://plexe.car2x.org/building/
- Plexe documentation: https://plexe.car2x.org/documentation/
- OMNeT++ macOS install guide: https://docs.omnetpp.org/6.4/installguide/ch-macos
- OMNeT++ older downloads: https://omnetpp.org/download/old
- WSLg containers: https://github.com/microsoft/wslg/blob/main/samples/container/Containers.md
- CARLA Docker docs: https://carla.readthedocs.io/en/0.9.14/build_docker/

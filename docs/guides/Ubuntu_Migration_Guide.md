# Moving WTA-LAB (and the assistant's context) from Windows to Ubuntu

> Goal: continue this project on Ubuntu with the same files, the same project notes, and the same assistant memory.
> Tested assumptions: Windows 11 host, Git Bash; Ubuntu 24.04 LTS target (ROS 2 Jazzy + Gazebo Harmonic pairing).

---

## 1. What actually moves

| Item | Where it lives now | Portable? | How |
|---|---|---|---|
| Project files | `E:\Workspace` | Yes | Git (recommended) or archive |
| Research/guides | `E:\Workspace\WTA-LAB\` | Yes | travels with project |
| Assistant memory | `C:\Users\U-ser\.rayu\projects\E--Workspace\memory\` | **Not automatic** | copy manually — see §4 |
| Assistant config | `C:\Users\U-ser\.rayu\settings.json` | Partly | re-create by hand if needed |
| Credentials / API keys | `rayu-apikey-state.json`, `providers.json` | **No** | sign in again on Ubuntu |
| Sim runtime (`~/drone-sim`, PX4 build) | Ubuntu machine already | — | stays where it is |

Key point: the assistant's memory is stored **per project path**. `E:\Workspace` and `/home/<you>/Workspace` are different keys, so the memory will not follow the folder by itself. Copy it once, as described in §4.

---

## 2. Path hygiene before you copy

Do this once on Windows, and every future doc/script will be portable.

- Use **forward slashes** and **relative paths** in docs: `guides/...`, `./sim.sh`.
- Never hardcode `/home/os` or `E:\`; use `$HOME` and `$(dirname "$0")`.
- Save text as **LF**, not CRLF. Add `.gitattributes`:

```gitattributes
* text=auto eol=lf
*.sh text eol=lf
*.md text eol=lf
```

- Scripts start with `#!/usr/bin/env bash` and no Windows CR characters.
- Use `python3`, not `python`.

---

## 3. Move the project files

### Option A — Git (recommended, also good for your portfolio)

```bash
cd /e/Workspace            # Git Bash
git init
printf '%s\n' '* text=auto eol=lf' '*.sh text eol=lf' '*.md text eol=lf' > .gitattributes
cat > .gitignore <<'EOF'
runs/
logs/
*.ulg
*.bag
*.db3
build/
install/
log/
Video Editing/
EOF
git add .
git commit -m "WTA-LAB: initial research and simulation guides"
# create an empty GitHub repo, then:
git remote add origin git@github.com:<you>/wta-lab.git
git push -u origin main
```

On Ubuntu:

```bash
sudo apt update && sudo apt install -y git
git clone git@github.com:<you>/wta-lab.git ~/Workspace
```

### Option B — Archive (no GitHub)

```bash
cd /e/Workspace
tar -czf /d/wta-workspace.tar.gz \
  --exclude='Video Editing' \
  --exclude='*.ulg' --exclude='runs' .
```

Transfer by USB or `scp`, then:

```bash
mkdir -p ~/Workspace
tar -xzf wta-workspace.tar.gz -C ~/Workspace
```

**Do not** zip/transfer `build/`, `runs/`, `*.ulg` or `Video Editing` — they are large and machine-specific.

---

## 4. Migrate the assistant memory

### 4.1 Copy it out on Windows

```bash
mkdir -p /d/transfer/rayu-memory
cp -r "C:/Users/U-ser/.rayu/projects/E--Workspace/memory/." /d/transfer/rayu-memory/
ls /d/transfer/rayu-memory        # expect MEMORY.md, user_profile.md, ...
```

Optional, if you customized the model choice:

```bash
cp "C:/Users/U-ser/.rayu/settings.json" /d/transfer/
```

Do **not** copy `rayu-apikey-state.json` or `providers.json` — they can contain credentials. Sign in fresh on Ubuntu.

### 4.2 Let Ubuntu create the project folder

On Ubuntu, first install/start the CLI and run it **inside the workspace**, so it creates the path-keyed project directory:

```bash
cd ~/Workspace
rayu          # start once, then exit
ls -dt ~/.rayu/projects/*/ | head
```

The folder name is the working directory with `/` replaced by `-`, e.g. `-home-somnang-Workspace` (on the Windows side the same rule produced `E--Workspace`). Confirm with `ls -dt` rather than guessing.

### 4.3 Copy the memory in

```bash
NEW=$(ls -dt ~/.rayu/projects/*/ | head -1)
mkdir -p "$NEW/memory"
cp /media/$USER/<USB>/rayu-memory/* "$NEW/memory/"
cat "$NEW/memory/MEMORY.md"
```

If you also moved `settings.json`:

```bash
mkdir -p ~/.rayu
cp /media/$USER/<USB>/settings.json ~/.rayu/settings.json
```

### 4.4 Why `PORTABLE_CONTEXT.md` exists

Because memory is keyed to a path, keep a plain-Markdown context file **inside the project** (`E:\Workspace\PORTABLE_CONTEXT.md`). It survives any move, any machine, any assistant — just ask: "read PORTABLE_CONTEXT.md first". That is the durable backup; the memory folder is the convenience layer.

---

## 5. Bootstrap the simulation environment on Ubuntu

### 5.1 Base

```bash
sudo apt update
sudo apt install -y build-essential git cmake python3 python3-pip \
  curl wget unzip lsb-release gnupg
sudo usermod -aG dialout "$USER"      # real hardware later; re-login to apply
```

### 5.2 PX4 + Gazebo Harmonic

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh          # installs Gazebo + deps
make px4_sitl gz_x500                 # first build; smoke test
```

Verify:

```bash
gz sim --versions
ls Tools/simulation/gz/models | head
```

### 5.3 QGroundControl

```bash
cd ~/applications
chmod +x QGroundControl.AppImage
sudo apt install -y libfuse2t64      # Ubuntu 24.04; libfuse2 on 22.04
./QGroundControl.AppImage
```

### 5.4 ROS 2 Jazzy (optional, for autonomy)

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
# follow https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz
source /opt/ros/jazzy/setup.bash
```

### 5.5 GPU

```bash
ubuntu-drivers devices
sudo ubuntu-drivers autoinstall
# after reboot:
glxinfo -B | head -20
```

If Gazebo renders black, test `PX4_GZ_SIM_RENDER_ENGINE=ogre` before blaming the driver.

---

## 6. Fix the paths in existing documents

Your existing `QGroundControl_Gazebo_Guide.md` assumes `/home/os`:

```bash
grep -rn "/home/os" E:/Workspace --include='*.md' --include='*.txt'   # Windows
```

Replace with `$HOME` (in scripts) or your actual home path (in prose). Same for any QGC AppImage path, PX4 checkout, and `drone-sim` location.

---

## 7. WSL2 vs native Ubuntu

| Aspect | WSL2 | Native Ubuntu |
|---|---|---|
| Gazebo GUI | Works via WSLg; slower | Best |
| GPU acceleration | Works with Windows driver | Best; simpler |
| Real-time factor | Lower / variable | Highest |
| USB radios (later) | Not directly (needs usbipd) | Direct |
| Setup effort | Low if Windows is your daily driver | Medium |

For a portfolio demo, **native Ubuntu** gives the most reliable RTF and screenshots. Use WSL2 only for quick file edits if needed.

---

## 8. Verification checklist

- [ ] `ls ~/Workspace/WTA-LAB` shows `README.md`, `research/`, `guides/`
- [ ] `file` on a `.sh` shows Unix line endings, not CRLF
- [ ] `rayu` starts in `~/Workspace` and recalls the WTA-LAB project
- [ ] `cat ~/.rayu/projects/*/memory/MEMORY.md` lists the migrated memories
- [ ] `make px4_sitl gz_x500` launches one drone; QGC connects on UDP 14550
- [ ] Two instances launch with distinct `MAV_SYS_ID` and appear in QGC
- [ ] `gz stats` real-time factor ≥ 0.9
- [ ] `PORTABLE_CONTEXT.md` readable and current

---

## 9. Rollback / keeping both machines in sync

If you work on both machines:

- Push/pull the Git repo (code + docs).
- Keep `PORTABLE_CONTEXT.md` current; it is the single source of truth for project context.
- Memory is per-machine: after a meaningful discovery, update the project docs rather than relying on memory alone.
- Do not sync `build/`, `runs/`, or `~/.rayu` via cloud storage while the CLI is running (file locking and stale state).

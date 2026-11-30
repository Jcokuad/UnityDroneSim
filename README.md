## Unity 6 version with Sionna RT radio links


![alt text](sim_image.png)

---
 
This branch (`unity6-sionna-drone`) ports the simulator to **Unity 6** and adds a ray-traced radio link between a movable ground antenna and the drone, computed with [NVIDIA Sionna RT](https://nvlabs.github.io/sionna/). Both radios are modeled as **phased arrays**: grids of small antennas that can steer a beam electronically.
 
The radio physics is too slow to run live, so it's **precomputed in Python** and played back in Unity:
 
```
Unity: Tools > RF > Export Sionna Scene  ->  Assets/StreamingAssets/RF/{scene.xml, meshes/, rf_config.json}
Python: rf-python/precompute_rf.py       ->  Assets/StreamingAssets/RF/rf_dataset.json
Unity: Play                              ->  looks up and draws the precomputed results
```
 
### Requirements
 
| Tool | Version | Notes |
|---|---|---|
| Unity | **6.0 LTS** (6000.0.x) or **6.1** | Install through Unity Hub. Project uses URP and the Input System package. |
| Blender | **4.5 LTS**, Windows `.msi` installer | Unity uses it to convert `Assets/Models/drone.blend`. Don't use the Store, Steam or portable versions, which Unity may not detect. |
| Git | any | |
| Python | 3.10+ in **WSL2 Ubuntu** (recommended) | Only needed to run the RF precompute. |
 
### 1. Get the project
 
```powershell
git clone -b unity6-sionna-drone https://github.com/Jcokuad/UnityDroneSim.git
```
 
In **Unity Hub**, click **Add > Add project from disk** and select the cloned `UnityDroneSim` folder, the one that contains `Assets`. The first open takes a few minutes while Unity rebuilds its `Library` cache.
 
If Unity shows an API updater prompt, accept it. The Console should have no red errors.
 
### 2. Check the drone imported
 
Click `Assets/Models/drone` in the Project window. If the preview is empty, Blender isn't installed or isn't the default app for `.blend` files. Install Blender, then right-click the model and choose **Reimport**.
 
### 3. Set up Python (one time)
 
In PowerShell as Administrator, run `wsl --install -d Ubuntu-24.04` and reboot. Then, in the Ubuntu terminal:
 
```bash
sudo apt update && sudo apt install -y python3-venv llvm
python3 -m venv ~/sionna
source ~/sionna/bin/activate
pip install -r /mnt/c/PATH/TO/UnityDroneSim/rf-python/requirements.txt
```
 
`llvm` lets Sionna run on the CPU. Windows drives appear under `/mnt/c/...` inside Ubuntu.
 
**Optional check:** this runs Sionna on a small built-in test scene, without Unity.
 
```bash
cd /mnt/c/PATH/TO/UnityDroneSim/rf-python
python make_demo_export.py demo_rf
python precompute_rf.py demo_rf --radio-maps
```
 
It should end with `Wrote .../rf_dataset.json`. It takes about a minute or less on a CPU.
 
### 4. Generate the radio data
 
`rf_dataset.json` isn't stored in the repo, because it's generated. Create it before pressing Play:
 
1. Open the main scene: `Assets/Scenes/SCENE_NAME.unity`.
2. In Unity: **Tools > RF > Export Sionna Scene**.
3. In Ubuntu:
```bash
source ~/sionna/bin/activate
cd /mnt/c/PATH/TO/UnityDroneSim/rf-python
python precompute_rf.py ../Assets/StreamingAssets/RF --radio-maps
```
 
With an NVIDIA GPU set up for CUDA in WSL, add `--variant cuda_ad_mono_polarized` for a faster run.
 
Re-run steps 2 and 3 after changing buildings, the flight path, arrays, the antenna grid or the RF settings.
 
### 5. Play
 
Press **Play** and click inside the Game view. The HUD in the top left shows the live link.
 
| Keys | Action |
|---|---|
| `I` / `K`, `J` / `L` | Fly forward/back, left/right |
| `A` / `D`, `W` / `S` | Turn, climb/descend |
| `P`, `R`, `T` | Flight path: play/stop, restart, switch Replay/Fly mode |
| `Shift` + `W A S D`, `Shift` + `Q` / `E` | Move the ground antenna, lower/raise it |
| `Shift` + `G` | Snap the antenna to the nearest precomputed point |
| `1` – `4` | Beam mode: single element, steer at drone, best beam, optimal |
| `V`, `M`, `H` | Toggle rays, coverage map, HUD |
 
The Game view's **Display** dropdown switches between the third-person chase camera (Display 1) and first-person (Display 2).
 
**Reading the scene.** The lines are radio paths. Green is line of sight, cyan is a reflection, orange passed through a wall, and magenta bent around an edge. Thicker lines carry more power. The HUD compares four beamforming strategies, and SNR above 0 dB means a usable link.
 
Results exist only at the precomputed antenna grid points and flight samples. When the antenna or drone is between them, the nearest one is shown, and white lines mark the snap.
 
### Project layout
 
| Path | Contents |
|---|---|
| `Assets/Scripts/VelocityControl/` | Flight controller (from the original repo, updated for Unity 6) |
| `Assets/Scripts/RF/` | Flight path follower, phased arrays, antenna grid, RF playback and HUD |
| `Assets/Editor/SionnaSceneExporter.cs` | **Tools > RF > Export Sionna Scene** |
| `Assets/StreamingAssets/RF/` | `flight_path.csv` (waypoints, `x,y,z` in metres), exported scene, generated results |
| `rf-python/precompute_rf.py` | Sionna RT precompute |
| `rf-python/make_demo_export.py` | Standalone test scene for checking the Python setup |
 
### Troubleshooting
 
- **Pink materials**: open Window > Rendering > Render Pipeline Converter, choose "Built-in to URP", tick **Material Upgrade**, then click **Initialize And Convert**.
- **HUD says "No RF dataset loaded"**: run step 4.
- **Console warns that the flight paths differ in length**: the CSV, speed or time step changed after precomputing. Re-run step 4.
- **Keys do nothing**: click the Game view first, and check that the **Input System** package is installed in Package Manager.
- **`LLVM` errors in Python**: run `sudo apt install llvm` in Ubuntu.
- **Export log says "enable Read/Write"**: select that model and tick **Read/Write** in its import settings.

---
### Members 

#### ML@Berkeley:
*Project Managers:* Suneel Belkhale, Alex Li  
*Project Members:* Gefen Kohavi, Murtaza Dalal, Daniel Ho, Franklin Rice, Allan Levy

##### UAV's@Berkeley:
*Project Managers:* Suneel Belkhale  
*Project Members:* Alex Chan, Kevin Yang, Valmik Prabhu, Isabella Maceda, Erin Song, Dilan Bhalla, Asad Abbasi, Jason Kim

---
### References

[1] For RPY PID Controller code: https://github.com/WebdiverShaka/DroneControl

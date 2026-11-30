## Unity 6 version with Sionna RT radio links


![alt text](sim_image.png)

---
 
The Unity 6 simulator uses [NVIDIA Sionna RT](https://nvlabs.github.io/sionna/) to model the radio link between a movable ground antenna and the drone. Both radios use phased arrays. The `fastapi-sionna-replay` branch serves the same precomputed dataset to multiple clients and can also calculate individual links on demand.

### Architecture

```mermaid
flowchart TD
    exportSource["Unity scene exporter or Python demo generator"]
    sceneInputs["Scene XML and meshes, flight-path CSV, RF config"]
    precompute["Python precompute · Sionna RT"]
    dataset["rf_dataset.json · flight frames and RF results"]
    unityLocal["Unity scene · local ray renderer"]
    api["FastAPI · owns playback clock, frame, and antenna selection"]
    worker["Optional Sionna RT worker · one link at a time"]
    clients["HTTP and WebSocket clients"]

    exportSource --> sceneInputs
    sceneInputs --> precompute --> dataset
    dataset -->|"Load from disk"| unityLocal
    dataset -->|"Load at startup"| api
    sceneInputs -.->|"Load when live tracing is enabled"| worker
    api -.->|"Current flight frame and antenna"| worker
    worker -.->|"Paths, RF metrics, and solve time"| api
    clients -->|"HTTP · play, pause, seek, or select antenna"| api
    api -->|"HTTP snapshot or WebSocket stream · frame, poses, and RF results"| clients
```

Each server snapshot includes the precomputed result for its current frame. Live results carry their own frame, antenna, and source revision so clients can tell when a result belongs to an earlier pose. The [Unity Editor probe](#check-the-server-from-unity-editor) reads HTTP snapshots. The existing Unity ray renderer uses the dataset directly.
 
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

### Run the FastAPI replay without Unity

From `rf-python/`, use Python 3.12 and a Sionna RT-supported backend:

```sh
python3.12 -m venv .venv
source .venv/bin/activate
pip install -r requirements-server.txt
python make_demo_export.py demo_rf
python precompute_rf.py demo_rf --max-samples 12
RF_DATASET=demo_rf/rf_dataset.json python -m uvicorn replay_server:app
```

The server starts paused on frame zero and owns playback for all viewers. Run a single Uvicorn worker so clients share one replay. Open `/docs` to inspect the HTTP endpoints. A scene exported from Unity can also be precomputed and replayed with the same commands.

| Endpoint | Purpose |
|---|---|
| `GET /health` | Replay readiness and optional solver backend, version, and setup time |
| `GET /v1/replay/state` | Current frame, positions, antenna, and precomputed RF entry |
| `POST /v1/replay/commands` | `{"action":"play"}`, `{"action":"pause"}`, `{"action":"seek","frame":4}`, or `{"action":"select_antenna","antennaIndex":1}` |
| `WS /v1/replay/events` | Full snapshot on connection, then the latest snapshots as state changes |

To enable on-demand tracing, restart the server with `RF_LIVE_DIR=demo_rf` alongside `RF_DATASET`. Both paths must refer to the same run. Optionally set `RF_VARIANT` to the desired Mitsuba backend. The Sionna worker loads the scene once and solves one transmitter/receiver pair at a time. The replay always includes `rf` for the current frame, while `liveRf` identifies the frame, antenna, and source revision used for its calculation. Compare those indices against the current snapshot before drawing live paths. A seek or antenna switch invalidates results still in flight, and the worker skips frames that have already passed while it was busy.

`liveRf.timing.solveMs` measures the synchronized `PathSolver` call. `totalMs` also includes RF result extraction in the worker, and `/health` reports scene setup separately. To sample single-frame timings, keep playback paused, seek to successive frames, and wait for a `liveRf` result with the requested frame before seeking again. Compare the first solve separately from subsequent solves. The default loopback address is for development. Connecting a headset over a LAN requires a reachable bind address, and anyone who can reach this prototype can issue playback commands.

#### Demo benchmark

Measured on an **Apple M2 Mac** with **Sionna RT 2.2.0** and the Mitsuba **Metal** backend (`metal_ad_mono_polarized`). The bundled demo used 12 flight frames and 9 antenna positions. HTTP and WebSocket clients ran on localhost.

| Measurement | Time | Scope |
|---|---:|---|
| Worker and scene setup | 849.5 ms | Load the scene, antenna arrays, and solver |
| FastAPI ready | 1.37 s | Process launch to the first successful `GET /health` |
| First live solve | 121.0 ms | One transmitter–receiver link |
| Subsequent live solves | 55.6 ms median | 53.8–61.2 ms across 10 frames |
| Live solve plus RF result extraction | 58.6 ms median | 56.5–64.1 ms across the same 10 frames |
| HTTP seek to WebSocket result | 61.0 ms median | 59.1–67.5 ms across the same 10 frames |
| Batch precompute | 3.95 s solve, 4.31 s with extraction | 108 antenna–frame links in one batch |

#### Check the server from Unity Editor

The existing Unity scene reads the baked file through `RFDataset`. Use this temporary script for a direct HTTP check of the new server. It runs in an empty Unity project, so the drone assets are optional for this check.

1. Start FastAPI on the same computer and confirm `http://127.0.0.1:8000/health` reports `ready`.
2. Save the following in `Assets/ReplayServerProbe.cs` and attach it to an empty GameObject. Press Play and check the Unity Console.
3. In `http://127.0.0.1:8000/docs`, send `{"action":"seek","frame":4}` to `POST /v1/replay/commands`. The next Unity log should show `frame=4 playing=False`. Send `{"action":"play"}` and check that the frame advances. With live tracing enabled, the Console should also report `Live RF frame 4` after seeking while paused.

```csharp
using System.Collections;
using UnityEngine;
using UnityEngine.Networking;

public class ReplayServerProbe : MonoBehaviour
{
    [System.Serializable] private class LiveResult { public int frame; }
    [System.Serializable] private class Snapshot
    {
        public int frame;
        public bool playing;
        public float[] dronePositionM;
        public LiveResult liveRf;
    }

    public string serverUrl = "http://127.0.0.1:8000";

    private IEnumerator Start()
    {
        while (true)
        {
            using (var request = UnityWebRequest.Get(serverUrl + "/v1/replay/state"))
            {
                request.timeout = 5;
                yield return request.SendWebRequest();
                if (request.result == UnityWebRequest.Result.Success)
                {
                    var state = JsonUtility.FromJson<Snapshot>(request.downloadHandler.text);
                    var p = state.dronePositionM;
                    transform.position = new Vector3(p[0], p[1], p[2]);
                    Debug.Log($"frame={state.frame} playing={state.playing} position={transform.position}");
                    if (state.liveRf != null)
                        Debug.Log($"Live RF frame {state.liveRf.frame}");
                }
                else
                {
                    Debug.LogError($"Replay server request failed: {request.error}");
                }
            }
            yield return new WaitForSecondsRealtime(0.25f);
        }
    }
}
```

If Unity blocks plain HTTP, enable it for development builds in Player Settings or use a local HTTPS endpoint. For the WebSocket check, connect a WebSocket client to `ws://127.0.0.1:8000/v1/replay/events` and confirm it receives an initial snapshot and a new snapshot after a seek. To check the existing Unity ray visualization separately, generate `rf_dataset.json` from the Unity scene as described below and press Play. The HTTP probe does not wire the server into the existing ray renderer.
 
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

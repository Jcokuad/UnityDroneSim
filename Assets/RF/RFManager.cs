using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.InputSystem;

// Holds the RF settings used by the exporter, and at runtime plays back the
// precomputed Sionna results: rays, beam directions, link budget HUD and an
// optional coverage map.
// Keys: V rays on/off, H HUD on/off, M radio map on/off, 1-4 beamforming mode.
public class RFManager : MonoBehaviour {

    public enum BeamMode { SingleElement, SteerAtDrone, BestBeam, Optimal }

    [Header("Radio")]
    public float frequencyGHz = 3.5f;
    public float bandwidthMHz = 20f;
    public float txPowerDbm = 30f;
    public float noiseFigureDb = 7f;

    [Header("Ray tracing (used by the precompute)")]
    [Range(0, 6)] public int maxDepth = 3;
    public int samplesPerSource = 1000000;
    public int maxPathsPerSource = 1000000;
    public bool refraction = true;
    [Tooltip("Bending around building edges. Without it, most shadowed links find no path at all.")]
    public bool diffraction = true;
    [Range(1, 20)] public int topKPaths = 5;
    [Tooltip("Antenna grid points solved together; lower it if you run out of memory.")]
    public int txBatch = 8;
    public float radioMapCellSize = 2f;

    [Header("Scene references")]
    public PhasedArray antennaArray;   // on the ground antenna
    public PhasedArray droneArray;     // on a child of DroneParent
    public AntennaGrid grid;
    public FlightPathFollower follower; // on DroneParent

    [Header("Runtime display")]
    public string datasetFile = "rf_dataset.json";
    public BeamMode beamMode = BeamMode.BestBeam;
    public bool showRays = true;
    public bool showHud = true;
    public bool showRadioMap = false;
    public float beamLength = 12f;

    public float Wavelength => 299792458f / (frequencyGHz * 1e9f);
    public RFDataset Dataset { get; private set; }

    private readonly List<LineRenderer> rayPool = new List<LineRenderer>();
    private LineRenderer txBeam, rxBeam, snapTx, snapRx;
    private Material lineMat;
    private GameObject mapQuad;
    private readonly Dictionary<int, Texture2D> mapCache = new Dictionary<int, Texture2D>();
    private int curGrid = -1, curSample = -1, shownMapGrid = -1;
    private float gridDist, sampleDist;
    private RFEntry cur;
    private GUIStyle style;

    void Start() {
        lineMat = new Material(Shader.Find("Sprites/Default"));
        string path = Path.Combine(FlightPath.RFFolder, datasetFile);
        Dataset = RFDataset.Load(path);
        if (Dataset == null) {
            Debug.LogWarning($"No RF dataset at {path}. Export the scene and run precompute_rf.py.");
            return;
        }
        if (follower != null && follower.Path != null && follower.Path.Count != Dataset.numSamples)
            Debug.LogWarning("Flight path in Unity and in rf_dataset.json differ in length. " +
                             "Re-export and re-run the precompute after changing the CSV, speed or dt.");
        txBeam = NewLine("TxBeam", new Color(1f, 0.6f, 0.1f), 0.15f);
        rxBeam = NewLine("RxBeam", new Color(1f, 0.9f, 0.2f), 0.1f);
        snapTx = NewLine("SnapTx", new Color(1, 1, 1, 0.4f), 0.03f);
        snapRx = NewLine("SnapRx", new Color(1, 1, 1, 0.4f), 0.03f);
    }

    void Update() {
        Keyboard k = Keyboard.current;
        if (k != null && !k.shiftKey.isPressed) {
            if (k.vKey.wasPressedThisFrame) showRays = !showRays;
            if (k.hKey.wasPressedThisFrame) showHud = !showHud;
            if (k.mKey.wasPressedThisFrame) showRadioMap = !showRadioMap;
            if (k.digit1Key.wasPressedThisFrame) beamMode = BeamMode.SingleElement;
            if (k.digit2Key.wasPressedThisFrame) beamMode = BeamMode.SteerAtDrone;
            if (k.digit3Key.wasPressedThisFrame) beamMode = BeamMode.BestBeam;
            if (k.digit4Key.wasPressedThisFrame) beamMode = BeamMode.Optimal;
        }
        if (Dataset == null || antennaArray == null || follower == null) return;

        Vector3 txPos = antennaArray.transform.position;
        Vector3 dronePos = follower.transform.position;

        curGrid = Dataset.NearestGrid(txPos, out gridDist);
        if (follower.IsFollowing && follower.Path != null && follower.Path.Count == Dataset.numSamples) {
            curSample = follower.CurrentSampleIndex;
            sampleDist = Vector3.Distance(Dataset.SamplePosition(curSample), dronePos);
        } else {
            curSample = Dataset.NearestSample(dronePos, out sampleDist);
        }
        cur = Dataset.Get(curGrid, curSample);

        DrawRays();
        DrawBeams(txPos, dronePos);
        SetLine(snapTx, txPos, Dataset.GridPoint(curGrid));
        SetLine(snapRx, dronePos, Dataset.SamplePosition(curSample));
        UpdateRadioMap();
    }

    // ------------------------------------------------------------------ rays

    void DrawRays() {
        int n = showRays ? cur.pathKinds.Length : 0;
        while (rayPool.Count < n) rayPool.Add(NewLine("Ray" + rayPool.Count, Color.white, 0.05f));
        float strongest = n > 0 ? cur.pathPowerDb[0] : 0;
        int offset = 0;
        for (int i = 0; i < rayPool.Count; i++) {
            LineRenderer lr = rayPool[i];
            if (i >= n) { lr.enabled = false; continue; }
            int count = cur.pathPointCount[i];
            lr.enabled = true;
            lr.positionCount = count;
            for (int j = 0; j < count; j++) {
                int b = 3 * (offset + j);
                lr.SetPosition(j, new Vector3(cur.pathPoints[b], cur.pathPoints[b + 1], cur.pathPoints[b + 2]));
            }
            offset += count;
            // Width shows power relative to the strongest path (30 dB range).
            float rel = Mathf.Clamp01(1f + (cur.pathPowerDb[i] - strongest) / 30f);
            lr.widthMultiplier = Mathf.Lerp(0.02f, 0.2f, rel);
            Color c = KindColor(cur.pathKinds[i]);
            c.a = Mathf.Lerp(0.3f, 1f, rel);
            lr.startColor = lr.endColor = c;
        }
    }

    static Color KindColor(int kind) {
        if (kind == 0) return Color.green;                       // line of sight
        if ((kind & 8) != 0) return Color.magenta;               // diffraction
        if ((kind & 4) != 0) return new Color(1f, 0.5f, 0f);     // through a wall
        if ((kind & 2) != 0) return Color.yellow;                // diffuse
        return Color.cyan;                                       // specular reflection
    }

    // ----------------------------------------------------------------- beams

    void DrawBeams(Vector3 txPos, Vector3 dronePos) {
        bool none = beamMode == BeamMode.SingleElement || cur.numValidPaths == 0;
        txBeam.enabled = rxBeam.enabled = !none;
        if (none) return;
        Vector3 txDir, rxDir;
        if (beamMode == BeamMode.SteerAtDrone) {
            txDir = (dronePos - txPos).normalized;
            rxDir = -txDir;
        } else {
            // Best beam and optimal: the strongest path's directions
            // (optimal SVD weights are usually dominated by that path).
            txDir = cur.bestAod;
            rxDir = cur.bestAoa;
        }
        SetLine(txBeam, txPos, txPos + txDir * beamLength);
        Vector3 rxOrigin = droneArray != null ? droneArray.transform.position : dronePos;
        SetLine(rxBeam, rxOrigin, rxOrigin + rxDir * beamLength * 0.5f);
    }

    // ------------------------------------------------------------ radio map

    void UpdateRadioMap() {
        if (!showRadioMap || Dataset.radioMaps == null || Dataset.radioMaps.Length == 0) {
            if (mapQuad) mapQuad.SetActive(false);
            return;
        }
        RFRadioMap info = System.Array.Find(Dataset.radioMaps, m => m.grid == curGrid);
        if (info == null) { if (mapQuad) mapQuad.SetActive(false); return; }

        if (mapQuad == null) {
            mapQuad = GameObject.CreatePrimitive(PrimitiveType.Quad);
            mapQuad.name = "RadioMap";
            Destroy(mapQuad.GetComponent<Collider>());
            Shader sh = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Texture");
            mapQuad.GetComponent<Renderer>().material = new Material(sh);
        }
        mapQuad.SetActive(true);
        if (shownMapGrid != curGrid) {
            if (!mapCache.TryGetValue(curGrid, out Texture2D tex)) {
                tex = new Texture2D(2, 2);
                tex.LoadImage(File.ReadAllBytes(Path.Combine(FlightPath.RFFolder, info.file)));
                tex.filterMode = FilterMode.Point;
                mapCache[curGrid] = tex;
            }
            mapQuad.GetComponent<Renderer>().material.mainTexture = tex;
            // Lying flat, facing up: quad +X = world +X, quad +Y = world +Z.
            mapQuad.transform.SetPositionAndRotation(
                new Vector3(info.centerX, info.height, info.centerZ), Quaternion.Euler(90, 0, 0));
            mapQuad.transform.localScale = new Vector3(info.sizeX, info.sizeZ, 1);
            shownMapGrid = curGrid;
        }
    }

    // ------------------------------------------------------------------- HUD

    void OnGUI() {
        if (!showHud) return;
        if (style == null) style = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, fontSize = 13, richText = true };
        string text;
        if (Dataset == null) {
            text = "<b>No RF dataset loaded.</b>\nTools > RF > Export Sionna Scene, then run precompute_rf.py.";
        } else if (cur == null) {
            text = "Waiting for antenna and drone...";
        } else {
            float noise = Dataset.noiseDbm;
            text =
                $"<b>Sionna RT link</b>  {Dataset.frequencyHz / 1e9f:F2} GHz, noise {noise:F1} dBm\n" +
                $"Antenna grid point {curGrid + 1}/{Dataset.numGrid}  (antenna is {gridDist:F1} m away)\n" +
                $"Flight sample {curSample + 1}/{Dataset.numSamples}  (drone is {sampleDist:F1} m away)\n" +
                $"Paths {cur.numValidPaths}   LOS {(cur.losVisible ? "yes" : "no")}   " +
                $"Doppler {cur.dopplerHz:F0} Hz   delay spread {cur.delaySpreadNs:F1} ns\n\n" +
                (cur.numValidPaths == 0
                    ? "  <color=#ff8866>No propagation path found here (deep shadow).</color>\n\n\n\n"
                    : Row(BeamMode.SingleElement, "1 single element", cur.rssSingleDbm) + "\n" +
                      Row(BeamMode.SteerAtDrone, "2 steer at drone", cur.rssSteeredDbm) + "\n" +
                      Row(BeamMode.BestBeam, "3 best beam", cur.rssBestBeamDbm) + "\n" +
                      Row(BeamMode.Optimal, "4 optimal (SVD)", cur.rssOptimalDbm) + "\n\n") +
                "<size=11>Drone: IJKL move, A/D turn, W/S height | Path: P play, R restart, T replay/fly\n" +
                "Antenna: Shift+WASD/QE move, Shift+G snap | V rays, M map, H hud, 1-4 beam</size>";
            if (gridDist > 1f || sampleDist > 2f)
                text += "\n<color=#ff8866>Off the precomputed points: showing the nearest ones.</color>";
        }
        GUI.Box(new Rect(10, 10, 520, 250), text, style);
    }

    // --------------------------------------------------------------- helpers

    string Row(BeamMode m, string label, float rss) {
        string line = $"{label,-16} {rss,7:F1} dBm   SNR {rss - Dataset.noiseDbm,6:F1} dB";
        return m == beamMode ? $"<b><color=#ffcc33>> {line}</color></b>" : "  " + line;
    }

    LineRenderer NewLine(string name, Color c, float width) {
        var go = new GameObject(name);
        go.transform.SetParent(transform, false);
        var lr = go.AddComponent<LineRenderer>();
        lr.material = lineMat;
        lr.startColor = lr.endColor = c;
        lr.widthMultiplier = width;
        lr.positionCount = 2;
        lr.numCapVertices = 2;
        return lr;
    }

    static void SetLine(LineRenderer lr, Vector3 a, Vector3 b) {
        lr.positionCount = 2;
        lr.SetPosition(0, a);
        lr.SetPosition(1, b);
    }
}

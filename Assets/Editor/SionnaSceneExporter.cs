using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;

// Tools > RF > Export Sionna Scene
// Writes everything precompute_rf.py needs into Assets/StreamingAssets/RF:
//   scene.xml + meshes/*.ply   geometry of every object with an RFMaterial,
//                              in Sionna coordinates (Z up, right-handed)
//   rf_config.json            radio, array, grid and flight-path settings
// The flight path CSV is expected to already be in that folder.
public static class SionnaSceneExporter {

    const string OutDir = "Assets/StreamingAssets/RF";

    [Serializable] class ArrayCfg {
        public int rows, cols; public float verticalSpacing, horizontalSpacing;
        public string pattern, polarization;
    }

    [Serializable] class ExportCfg {
        public int version = 1;
        public double frequencyHz, bandwidthHz;
        public float txPowerDbm, noiseFigureDb;
        public int maxDepth, samplesPerSrc, maxPathsPerSrc;
        public bool diffraction, refraction;
        public int topKPaths, txBatch;
        public float flightSpeed, sampleDt;
        public string waypointsFile;
        public ArrayCfg txArray, rxArray;
        public Vector3 antennaBoresight;
        public Vector3 droneArrayBoresightLocal;
        public float[] gridPoints;
        public Vector3 sceneMin, sceneMax;
        public float radioMapCellSize;
    }

    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    [MenuItem("Tools/RF/Export Sionna Scene")]
    public static void Export() {
        var rf = UnityEngine.Object.FindFirstObjectByType<RFManager>();
        if (rf == null) { Fail("Add an RFManager to the scene first."); return; }
        if (rf.antennaArray == null || rf.droneArray == null || rf.grid == null || rf.follower == null) {
            Fail("Assign Antenna Array, Drone Array, Grid and Follower on the RFManager."); return;
        }
        string csv = Path.Combine(OutDir, rf.follower.waypointsFile);
        if (!File.Exists(csv)) { Fail($"Flight path CSV not found: {csv}"); return; }

        string meshDir = Path.Combine(OutDir, "meshes");
        Directory.CreateDirectory(meshDir);
        foreach (string f in Directory.GetFiles(meshDir, "*.ply")) File.Delete(f);

        var materials = new SortedDictionary<string, (string itu, float thick)>();
        var shapes = new StringBuilder();
        var names = new HashSet<string>();
        Vector3 min = Vector3.one * float.MaxValue, max = Vector3.one * float.MinValue;
        int meshCount = 0, triCount = 0;

        foreach (RFMaterial m in UnityEngine.Object.FindObjectsByType<RFMaterial>(FindObjectsSortMode.InstanceID)) {
            if (!m.isActiveAndEnabled) continue;
            if (m.GetComponentInParent<VelocityControl>() || m.GetComponentInParent<PhasedArray>()) {
                Debug.LogWarning($"Skipping {m.name}: RFMaterial on the drone or antenna would block its own rays.");
                continue;
            }
            string thick = m.thickness.ToString("0.###", Inv);
            string matId = $"mat-{m.material}-{thick}";
            materials[matId] = (m.material.ToString(), m.thickness);

            foreach (MeshFilter mf in m.GetComponentsInChildren<MeshFilter>()) {
                Mesh mesh = mf.sharedMesh;
                if (mesh == null) continue;
                if (!mesh.isReadable) {
                    Debug.LogWarning($"Skipping {mf.name}: enable Read/Write on its model import settings.");
                    continue;
                }
                string name = Unique(Sanitize(mf.name), names);
                int tris = WritePly(Path.Combine(meshDir, name + ".ply"), mesh, mf.transform, ref min, ref max);
                shapes.AppendLine($"  <shape type=\"ply\" id=\"mesh-{name}\">");
                shapes.AppendLine($"    <string name=\"filename\" value=\"meshes/{name}.ply\"/>");
                shapes.AppendLine("    <boolean name=\"face_normals\" value=\"true\"/>");
                shapes.AppendLine($"    <ref id=\"{matId}\" name=\"bsdf\"/>");
                shapes.AppendLine("  </shape>");
                meshCount++; triCount += tris;
            }
        }
        if (meshCount == 0) { Fail("No meshes found. Add RFMaterial to the ground and buildings."); return; }

        var xml = new StringBuilder("<scene version=\"2.1.0\">\n");
        foreach (var kv in materials) {
            xml.AppendLine($"  <bsdf type=\"itu-radio-material\" id=\"{kv.Key}\">");
            xml.AppendLine($"    <string name=\"type\" value=\"{kv.Value.itu}\"/>");
            xml.AppendLine($"    <float name=\"thickness\" value=\"{kv.Value.thick.ToString("R", Inv)}\"/>");
            xml.AppendLine("  </bsdf>");
        }
        xml.Append(shapes).AppendLine("</scene>");
        File.WriteAllText(Path.Combine(OutDir, "scene.xml"), xml.ToString());

        Transform droneBody = rf.follower.transform;
        var gridPts = rf.grid.GetPoints();
        var flat = new float[gridPts.Length * 3];
        for (int i = 0; i < gridPts.Length; i++) {
            flat[3 * i] = gridPts[i].x; flat[3 * i + 1] = gridPts[i].y; flat[3 * i + 2] = gridPts[i].z;
        }
        var cfg = new ExportCfg {
            frequencyHz = rf.frequencyGHz * 1e9, bandwidthHz = rf.bandwidthMHz * 1e6,
            txPowerDbm = rf.txPowerDbm, noiseFigureDb = rf.noiseFigureDb,
            maxDepth = rf.maxDepth, samplesPerSrc = rf.samplesPerSource, maxPathsPerSrc = rf.maxPathsPerSource,
            diffraction = rf.diffraction, refraction = rf.refraction,
            topKPaths = rf.topKPaths, txBatch = rf.txBatch,
            flightSpeed = rf.follower.speed, sampleDt = rf.follower.sampleDt,
            waypointsFile = rf.follower.waypointsFile,
            txArray = ToCfg(rf.antennaArray), rxArray = ToCfg(rf.droneArray),
            antennaBoresight = rf.antennaArray.transform.forward,
            // Drone array direction in the drone's own frame; the precompute
            // rotates it to match the heading at each flight sample.
            droneArrayBoresightLocal = droneBody.InverseTransformDirection(rf.droneArray.transform.forward),
            gridPoints = flat, sceneMin = min, sceneMax = max,
            radioMapCellSize = rf.radioMapCellSize,
        };
        File.WriteAllText(Path.Combine(OutDir, "rf_config.json"), JsonUtility.ToJson(cfg, true));

        AssetDatabase.Refresh();
        Debug.Log($"Sionna export: {meshCount} meshes, {triCount} triangles, {gridPts.Length} antenna grid points " +
                  $"-> {Path.GetFullPath(OutDir)}");
        EditorUtility.RevealInFinder(Path.Combine(OutDir, "rf_config.json"));
    }

    static ArrayCfg ToCfg(PhasedArray a) => new ArrayCfg {
        rows = a.rows, cols = a.cols,
        verticalSpacing = a.verticalSpacing, horizontalSpacing = a.horizontalSpacing,
        pattern = a.pattern.ToString(), polarization = a.polarization.ToString()
    };

    // Binary PLY in Sionna coordinates. Unity (x, y, z) -> Sionna (x, z, y).
    // Swapping two axes mirrors the mesh, which also turns Unity's clockwise
    // front faces into the counter-clockwise faces Mitsuba expects.
    static int WritePly(string path, Mesh mesh, Transform t, ref Vector3 min, ref Vector3 max) {
        Vector3[] v = mesh.vertices;
        var tris = new List<int>();
        for (int s = 0; s < mesh.subMeshCount; s++) {
            if (mesh.GetTopology(s) == MeshTopology.Triangles) tris.AddRange(mesh.GetTriangles(s));
        }
        using (var w = new BinaryWriter(File.Create(path))) {
            string header = "ply\nformat binary_little_endian 1.0\n" +
                            $"element vertex {v.Length}\nproperty float x\nproperty float y\nproperty float z\n" +
                            $"element face {tris.Count / 3}\nproperty list uchar int vertex_indices\nend_header\n";
            w.Write(Encoding.ASCII.GetBytes(header));
            foreach (Vector3 lv in v) {
                Vector3 p = t.TransformPoint(lv);
                min = Vector3.Min(min, p); max = Vector3.Max(max, p);
                w.Write(p.x); w.Write(p.z); w.Write(p.y);
            }
            for (int i = 0; i < tris.Count; i += 3) {
                w.Write((byte)3); w.Write(tris[i]); w.Write(tris[i + 1]); w.Write(tris[i + 2]);
            }
        }
        return tris.Count / 3;
    }

    static string Sanitize(string s) {
        var sb = new StringBuilder();
        foreach (char c in s) sb.Append(char.IsLetterOrDigit(c) || c == '_' || c == '-' ? c : '_');
        return sb.Length > 0 ? sb.ToString() : "mesh";
    }

    static string Unique(string s, HashSet<string> used) {
        string n = s; int i = 1;
        while (!used.Add(n)) n = $"{s}_{i++}";
        return n;
    }

    static void Fail(string msg) {
        EditorUtility.DisplayDialog("Sionna export", msg, "OK");
    }
}

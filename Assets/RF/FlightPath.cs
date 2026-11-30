using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

// Flight path loading and resampling. Resample() is the same algorithm as
// resample_path() in precompute_rf.py, so sample i here is sample i there.
public class FlightPathData {
    public Vector3[] positions;
    public Vector3[] velocities;
    public float dt;

    public int Count => positions.Length;
    public float Duration => (Count - 1) * dt;

    public int IndexAtTime(float t) {
        return Mathf.Clamp(Mathf.RoundToInt(t / dt), 0, Count - 1);
    }

    // Linear interpolation between samples.
    public void Evaluate(float t, out Vector3 pos, out Vector3 vel) {
        float f = Mathf.Clamp(t / dt, 0, Count - 1);
        int i = Mathf.Min((int)f, Count - 2);
        float a = f - i;
        pos = Vector3.Lerp(positions[i], positions[i + 1], a);
        vel = Vector3.Lerp(velocities[i], velocities[i + 1], a);
    }

    // Nearest sample to p, optionally searching only near a hint index
    // (avoids jumping to the other end of a path that loops back on itself).
    public int NearestIndex(Vector3 p, int hint = -1, int window = 40) {
        int lo = 0, hi = Count - 1;
        if (hint >= 0) { lo = Mathf.Max(0, hint - window); hi = Mathf.Min(Count - 1, hint + window); }
        int best = lo;
        float bestD = float.MaxValue;
        for (int i = lo; i <= hi; i++) {
            float d = (positions[i] - p).sqrMagnitude;
            if (d < bestD) { bestD = d; best = i; }
        }
        return best;
    }
}

public static class FlightPath {

    public static string RFFolder => Path.Combine(Application.streamingAssetsPath, "RF");

    // CSV: one waypoint per line, "x,y,z" in Unity world metres. A header
    // line and lines starting with '#' are skipped. Extra columns are ignored.
    public static List<Vector3> ReadCsv(string path) {
        var pts = new List<Vector3>();
        foreach (string raw in File.ReadAllLines(path)) {
            string line = raw.Trim();
            if (line.Length == 0 || line.StartsWith("#")) continue;
            string[] c = line.Split(',');
            if (c.Length < 3) continue;
            if (float.TryParse(c[0], NumberStyles.Float, CultureInfo.InvariantCulture, out float x) &&
                float.TryParse(c[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float y) &&
                float.TryParse(c[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float z)) {
                pts.Add(new Vector3(x, y, z));
            }
        }
        return pts;
    }

    // Constant-speed resampling at a fixed time step.
    public static FlightPathData Resample(List<Vector3> wps, float speed, float dt) {
        int nSeg = wps.Count - 1;
        var cum = new float[wps.Count];
        for (int i = 0; i < nSeg; i++) cum[i + 1] = cum[i] + Vector3.Distance(wps[i], wps[i + 1]);
        float total = cum[nSeg];
        float step = speed * dt;

        var s = new List<float>();
        int n = Mathf.FloorToInt(total / step) + 1;
        for (int i = 0; i < n; i++) s.Add(i * step);
        if (total - s[s.Count - 1] > 1e-6f) s.Add(total);

        var data = new FlightPathData {
            positions = new Vector3[s.Count],
            velocities = new Vector3[s.Count],
            dt = dt
        };
        int k = 0;
        for (int i = 0; i < s.Count; i++) {
            while (k < nSeg - 1 && s[i] >= cum[k + 1]) k++;
            float len = cum[k + 1] - cum[k];
            float t = len < 1e-9f ? 0 : (s[i] - cum[k]) / len;
            Vector3 seg = wps[k + 1] - wps[k];
            data.positions[i] = wps[k] + t * seg;
            data.velocities[i] = len > 1e-9f ? seg / len * speed : Vector3.zero;
        }
        data.velocities[s.Count - 1] = Vector3.zero;  // stop at the last waypoint
        return data;
    }

    public static FlightPathData Load(string fileName, float speed, float dt) {
        string path = Path.Combine(RFFolder, fileName);
        if (!File.Exists(path)) {
            Debug.LogWarning($"Flight path not found: {path}");
            return null;
        }
        var wps = ReadCsv(path);
        if (wps.Count < 2) {
            Debug.LogWarning($"Flight path needs at least 2 waypoints: {path}");
            return null;
        }
        return Resample(wps, speed, dt);
    }
}

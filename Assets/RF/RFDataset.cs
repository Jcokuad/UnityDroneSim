using System;
using System.IO;
using UnityEngine;

// Mirrors rf_dataset.json written by precompute_rf.py. Positions are Unity
// world coordinates. Entry index = gridIndex * numSamples + sampleIndex.

[Serializable]
public class RFEntry {
    public float rssSingleDbm;     // one element at each end, no beamforming
    public float rssSteeredDbm;    // both arrays steered at each other's position
    public float rssBestBeamDbm;   // both arrays steered along the strongest path
    public float rssOptimalDbm;    // SVD beamforming (upper bound)
    public int numValidPaths;
    public bool losVisible;
    public float dopplerHz;        // strongest path
    public float delaySpreadNs;    // RMS
    public Vector3 bestAod;        // departure direction of strongest path (unit)
    public Vector3 bestAoa;        // arrival direction at drone, pointing back along the path (unit)
    public int[] pathKinds;        // 0 = LOS, else bitmask: 1 specular, 2 diffuse, 4 refraction, 8 diffraction
    public float[] pathPowerDb;
    public int[] pathPointCount;
    public float[] pathPoints;     // flattened xyz for all top-K paths
}

[Serializable]
public class RFRadioMap {
    public int grid;
    public string file;
    public float centerX, centerZ, sizeX, sizeZ, height, minDbm, maxDbm;
}

[Serializable]
public class RFDataset {
    public int version;
    public float frequencyHz;
    public float txPowerDbm;
    public float noiseDbm;
    public int numGrid;
    public int numSamples;
    public float sampleDt;
    public float flightSpeed;
    public float[] gridPoints;
    public float[] samplePositions;
    public float[] sampleVelocities;
    public float[] sampleTimes;
    public RFEntry[] entries;
    public RFRadioMap[] radioMaps;

    public Vector3 GridPoint(int i) => new Vector3(gridPoints[3 * i], gridPoints[3 * i + 1], gridPoints[3 * i + 2]);
    public Vector3 SamplePosition(int i) => new Vector3(samplePositions[3 * i], samplePositions[3 * i + 1], samplePositions[3 * i + 2]);
    public RFEntry Get(int grid, int sample) => entries[grid * numSamples + sample];

    public int NearestGrid(Vector3 p, out float distance) {
        int best = 0;
        float bestD = float.MaxValue;
        for (int i = 0; i < numGrid; i++) {
            float d = (GridPoint(i) - p).sqrMagnitude;
            if (d < bestD) { bestD = d; best = i; }
        }
        distance = Mathf.Sqrt(bestD);
        return best;
    }

    public int NearestSample(Vector3 p, out float distance) {
        int best = 0;
        float bestD = float.MaxValue;
        for (int i = 0; i < numSamples; i++) {
            float d = (SamplePosition(i) - p).sqrMagnitude;
            if (d < bestD) { bestD = d; best = i; }
        }
        distance = Mathf.Sqrt(bestD);
        return best;
    }

    public static RFDataset Load(string path) {
        if (!File.Exists(path)) return null;
        var ds = JsonUtility.FromJson<RFDataset>(File.ReadAllText(path));
        if (ds == null || ds.entries == null || ds.entries.Length != ds.numGrid * ds.numSamples) {
            Debug.LogError($"rf_dataset.json looks incomplete: {path}");
            return null;
        }
        return ds;
    }
}

using UnityEngine;

// The set of antenna positions that get precomputed. The ground antenna can
// be moved anywhere at runtime; RF results come from the nearest grid point.
// Grid is axis-aligned in world space and centred on this object.
public class AntennaGrid : MonoBehaviour {

    public Vector3 size = new Vector3(60, 0, 20);       // metres
    public Vector3Int count = new Vector3Int(3, 1, 3);  // points per axis

    public int PointCount => Mathf.Max(1, count.x) * Mathf.Max(1, count.y) * Mathf.Max(1, count.z);

    public Vector3[] GetPoints() {
        int nx = Mathf.Max(1, count.x), ny = Mathf.Max(1, count.y), nz = Mathf.Max(1, count.z);
        var pts = new Vector3[nx * ny * nz];
        int i = 0;
        for (int iz = 0; iz < nz; iz++)
            for (int iy = 0; iy < ny; iy++)
                for (int ix = 0; ix < nx; ix++)
                    pts[i++] = transform.position + new Vector3(
                        Offset(ix, nx, size.x), Offset(iy, ny, size.y), Offset(iz, nz, size.z));
        return pts;
    }

    static float Offset(int i, int n, float extent) {
        return n == 1 ? 0 : (i / (float)(n - 1) - 0.5f) * extent;
    }

    void OnDrawGizmos() {
        Gizmos.color = new Color(0.2f, 0.8f, 1f, 0.8f);
        Gizmos.DrawWireCube(transform.position, size);
        foreach (Vector3 p in GetPoints()) Gizmos.DrawSphere(p, 0.4f);
    }
}

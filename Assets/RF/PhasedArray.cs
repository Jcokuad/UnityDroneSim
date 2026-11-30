using UnityEngine;

// Describes a uniform planar phased array, mirroring Sionna's PlanarArray.
// The array face is perpendicular to this object's forward (blue) axis:
// rows run along transform.up, columns along transform.right, and the
// boresight is transform.forward. Spacing is in wavelengths.
// Put one on the ground antenna (transmitter) and one on a child of the drone
// (receiver). The exporter copies these settings to rf_config.json.
public class PhasedArray : MonoBehaviour {

    public enum ElementPattern { iso, dipole, hw_dipole, tr38901 }
    public enum Polarization { V, H, VH, cross }

    [Min(1)] public int rows = 4;
    [Min(1)] public int cols = 4;
    public float verticalSpacing = 0.5f;    // wavelengths
    public float horizontalSpacing = 0.5f;  // wavelengths
    public ElementPattern pattern = ElementPattern.tr38901;
    public Polarization polarization = Polarization.V;

    [Header("Display only")]
    [Tooltip("Gizmo scale; real element spacing is only a few cm at 3.5 GHz.")]
    public float gizmoScale = 10f;
    public Color gizmoColor = new Color(1f, 0.6f, 0.1f);

    public int ElementCount => rows * cols * (polarization == Polarization.VH || polarization == Polarization.cross ? 2 : 1);
    public Vector3 Boresight => transform.forward;

    // Element positions in world space for a given wavelength (metres).
    public Vector3 ElementPosition(int r, int c, float wavelength) {
        float dz = (r - (rows - 1) * 0.5f) * verticalSpacing * wavelength;
        float dy = (c - (cols - 1) * 0.5f) * horizontalSpacing * wavelength;
        return transform.position + transform.up * dz + transform.right * dy;
    }

    void OnDrawGizmos() {
        RFManager rf = FindFirstObjectByType<RFManager>();
        float lambda = rf != null ? rf.Wavelength : 0.0857f;
        Gizmos.color = gizmoColor;
        float s = gizmoScale;
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < cols; c++) {
                Vector3 p = transform.position + (ElementPosition(r, c, lambda) - transform.position) * s;
                Gizmos.DrawSphere(p, 0.05f * s * lambda * 2f);
            }
        Gizmos.DrawLine(transform.position, transform.position + transform.forward * 2f);
    }
}

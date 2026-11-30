using UnityEngine;
using UnityEngine.InputSystem;

// Move the ground antenna during Play.
//   Shift + W/A/S/D  move horizontally     Shift + Q/E  down / up
//   Shift + G        snap to the nearest precomputed grid point
// You can also drag it with the Move tool in the Scene view while playing.
// Only translation is supported: the precompute assumes a fixed boresight.
public class MovableAntenna : MonoBehaviour {

    public float moveSpeed = 8f;   // m/s
    public AntennaGrid grid;
    [Tooltip("Keep the antenna inside the grid box (plus this margin, m). Negative = no limit.")]
    public float clampMargin = 2f;

    void Update() {
        Keyboard k = Keyboard.current;
        if (k == null || !k.shiftKey.isPressed) return;

        Vector3 d = Vector3.zero;
        if (k.wKey.isPressed) d.z += 1;
        if (k.sKey.isPressed) d.z -= 1;
        if (k.dKey.isPressed) d.x += 1;
        if (k.aKey.isPressed) d.x -= 1;
        if (k.eKey.isPressed) d.y += 1;
        if (k.qKey.isPressed) d.y -= 1;
        Vector3 p = transform.position + d * moveSpeed * Time.deltaTime;

        if (grid != null && k.gKey.wasPressedThisFrame) {
            float best = float.MaxValue;
            foreach (Vector3 g in grid.GetPoints()) {
                float dist = (g - p).sqrMagnitude;
                if (dist < best) { best = dist; p = g; }
            }
        }

        if (grid != null && clampMargin >= 0) {
            Vector3 half = grid.size * 0.5f + Vector3.one * clampMargin;
            Vector3 c = grid.transform.position;
            p = new Vector3(Mathf.Clamp(p.x, c.x - half.x, c.x + half.x),
                            Mathf.Clamp(p.y, c.y - half.y, c.y + half.y),
                            Mathf.Clamp(p.z, c.z - half.z, c.z + half.z));
        }
        transform.position = p;
    }
}

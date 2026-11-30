using UnityEngine;

// Marks geometry that radio waves interact with. Only objects with this
// component (and their child meshes) are exported to Sionna. Do NOT put it on
// the drone or the antenna, or they will block their own rays.
// Materials are the ITU-R P.2040 set built into Sionna RT. Each is only defined
// over a frequency range (e.g. brick 1-40 GHz, grounds 1-10 GHz).
public class RFMaterial : MonoBehaviour {

    public enum ITU {
        concrete, brick, plasterboard, wood, glass, ceiling_board, chipboard,
        plywood, marble, floorboard, metal, very_dry_ground, medium_dry_ground, wet_ground
    }

    public ITU material = ITU.concrete;
    [Tooltip("Slab thickness in metres; affects transmission through walls.")]
    public float thickness = 0.2f;
}

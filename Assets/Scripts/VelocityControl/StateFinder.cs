using UnityEngine;

// Reads the drone's attitude, altitude and velocities for VelocityControl.
// Updated for Unity 6 (Rigidbody.velocity -> Rigidbody.linearVelocity).
public class StateFinder : MonoBehaviour {

    public float Altitude;                 // world Y of the drone, m
    public Vector3 Angles;                 // (pitch, yaw deg, roll), small-angle
    public Vector3 VelocityVector;         // drone-frame linear velocity, m/s
    public Vector3 AngularVelocityVector;  // drone-frame angular velocity, rad/s
    public Vector3 Inertia;
    public float Mass;

    public VelocityControl vc;

    private bool flag = true;  // read mass and inertia once
    private Rigidbody rb;

    public void GetState() {
        if (rb == null) rb = vc.GetComponent<Rigidbody>();
        Transform t = vc.transform;

        Vector3 worldDown = t.InverseTransformDirection(Vector3.down);
        float pitch = worldDown.z;   // small-angle approximation
        float roll = -worldDown.x;
        float yaw = t.eulerAngles.y;
        Angles = new Vector3(pitch, yaw, roll);

        Altitude = t.position.y;
        VelocityVector = t.InverseTransformDirection(rb.linearVelocity);
        AngularVelocityVector = t.InverseTransformDirection(rb.angularVelocity);

        if (flag) {
            Inertia = rb.inertiaTensor;
            Mass = rb.mass;
            flag = false;
        }
    }

    public void Reset() {
        flag = true;
        VelocityVector = Vector3.zero;
        AngularVelocityVector = Vector3.zero;
        Angles = Vector3.zero;
        Altitude = 0.0f;
        enabled = true;
    }
}

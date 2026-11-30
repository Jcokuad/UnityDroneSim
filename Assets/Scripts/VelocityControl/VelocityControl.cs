using UnityEngine;

// Cascaded velocity -> attitude -> rate controller from UnityDroneSim, updated
// for Unity 6. Field names are unchanged so the prefab's references survive.
//
// Fix vs. the 2018 original: thrust was multiplied by mass while also using
// ForceMode.Acceleration (which already ignores mass), so a 3 kg drone got 3x
// the thrust and settled ~3 m above desired_height. Thrust is now applied as a
// pure acceleration, so the drone holds the height it is told to.
public class VelocityControl : MonoBehaviour {

    public StateFinder state;

    public GameObject propFL;
    public GameObject propFR;
    public GameObject propRR;
    public GameObject propRL;

    private const float gravity = 9.81f;
    private const float time_constant_z_velocity = 1.0f;
    private const float time_constant_acceleration = 0.5f;
    private const float time_constant_omega_xy_rate = 0.1f;
    private const float time_constant_alpha_xy_rate = 0.05f;
    private const float time_constant_alpha_z_rate = 0.05f;

    private const float max_pitch = 0.175f; // ~10 degrees, small-angle model
    private const float max_roll = 0.175f;
    private const float max_alpha = 10.0f;

    public float desired_height = 4.0f;
    public float desired_vx = 0.0f;   // forward, m/s, drone frame
    public float desired_vy = 0.0f;   // right, m/s, drone frame
    public float desired_yaw = 0.0f;  // yaw rate, rad/s, + = turn right
    public float initial_height = 4.0f;

    private const float speedScale = 500.0f;
    private Rigidbody rb;

    void Awake() {
        rb = GetComponent<Rigidbody>();
    }

    void FixedUpdate() {
        state.GetState();

        // Vector order below is (sideways, up, forward) in the drone frame.
        float heightError = state.Altitude - desired_height;
        Vector3 desiredVelocity = new Vector3(desired_vy, -heightError / time_constant_z_velocity, desired_vx);
        Vector3 velocityError = state.VelocityVector - desiredVelocity;
        Vector3 desiredAcceleration = -velocityError / time_constant_acceleration;

        Vector3 desiredTheta = new Vector3(desiredAcceleration.z / gravity, 0.0f, -desiredAcceleration.x / gravity);
        desiredTheta.x = Mathf.Clamp(desiredTheta.x, -max_pitch, max_pitch);
        desiredTheta.z = Mathf.Clamp(desiredTheta.z, -max_roll, max_roll);

        Vector3 thetaError = state.Angles - desiredTheta;
        Vector3 desiredOmega = -thetaError / time_constant_omega_xy_rate;
        desiredOmega.y = desired_yaw;

        Vector3 omegaError = state.AngularVelocityVector - desiredOmega;
        Vector3 desiredAlpha = Vector3.Scale(omegaError, new Vector3(
            -1.0f / time_constant_alpha_xy_rate,
            -1.0f / time_constant_alpha_z_rate,
            -1.0f / time_constant_alpha_xy_rate));
        desiredAlpha = Vector3.Min(desiredAlpha, Vector3.one * max_alpha);
        desiredAlpha = Vector3.Max(desiredAlpha, Vector3.one * -max_alpha);

        float desiredThrust = (gravity + desiredAcceleration.y) / (Mathf.Cos(state.Angles.z) * Mathf.Cos(state.Angles.x));
        desiredThrust = Mathf.Clamp(desiredThrust, 0.0f, 2.0f * gravity);

        // Torque gains were tuned with inertia scaling in the original; kept as-is.
        Vector3 desiredTorque = Vector3.Scale(desiredAlpha, state.Inertia);
        rb.AddRelativeTorque(desiredTorque, ForceMode.Acceleration);
        rb.AddRelativeForce(new Vector3(0.0f, desiredThrust, 0.0f), ForceMode.Acceleration);

        float spin = Time.fixedDeltaTime * desiredThrust * speedScale;
        propFL.transform.Rotate(Vector3.forward * spin);
        propFR.transform.Rotate(Vector3.forward * spin);
        propRR.transform.Rotate(Vector3.forward * spin);
        propRL.transform.Rotate(Vector3.forward * spin);
    }

    public void Reset() {
        if (state == null) return; // Unity also calls Reset() when the component is added
        state.VelocityVector = Vector3.zero;
        state.AngularVelocityVector = Vector3.zero;
        desired_vx = 0.0f;
        desired_vy = 0.0f;
        desired_yaw = 0.0f;
        desired_height = initial_height;
        state.Reset();
        enabled = true;
    }
}

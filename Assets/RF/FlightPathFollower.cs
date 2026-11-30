using UnityEngine;
using UnityEngine.InputSystem;

// Flies the drone along the CSV flight path.
//   Replay mode: the drone is moved kinematically through the exact precomputed
//                sample positions, so RF lookups line up perfectly.
//   Fly mode:    the drone's own VelocityControl chases a moving target on the
//                path, so you see real flight dynamics (and small tracking error).
// Keys: P start/stop, R restart, T toggle Replay/Fly.
// Put this on DroneParent (the object with the Rigidbody and VelocityControl).
public class FlightPathFollower : MonoBehaviour {

    public enum Mode { Replay, Fly }

    [Header("Path (file lives in Assets/StreamingAssets/RF)")]
    public string waypointsFile = "flight_path.csv";
    public float speed = 5f;          // m/s along the path
    public float sampleDt = 0.5f;     // s between precomputed samples

    [Header("Behaviour")]
    public Mode mode = Mode.Replay;
    public bool playOnStart = false;
    public bool loop = false;

    [Header("References")]
    public VelocityControl vc;
    public InputControl keyboard;

    [Header("Fly-mode tuning")]
    public float positionGain = 0.8f;   // 1/s
    public float maxSpeed = 6f;         // m/s
    public float maxLag = 6f;           // m; target waits if the drone falls behind
    public float yawGain = 2f;          // 1/s
    public float maxYawRate = 1f;       // rad/s

    public FlightPathData Path { get; private set; }
    public bool IsFollowing { get; private set; }
    public int CurrentSampleIndex { get; private set; }

    private Rigidbody rb;
    private float t;
    private LineRenderer line;

    void Awake() {
        rb = GetComponent<Rigidbody>();
        if (vc == null) vc = GetComponent<VelocityControl>();
    }

    void Start() {
        Path = FlightPath.Load(waypointsFile, speed, sampleDt);
        if (Path == null) { enabled = false; return; }
        DrawPath();
        if (playOnStart) Begin();
    }

    void Update() {
        Keyboard k = Keyboard.current;
        if (k == null || k.shiftKey.isPressed) return;
        if (k.pKey.wasPressedThisFrame) { if (IsFollowing) Stop(); else Begin(); }
        if (k.rKey.wasPressedThisFrame) { Stop(); t = 0; Begin(); }
        if (k.tKey.wasPressedThisFrame) {
            bool was = IsFollowing;
            Stop();
            mode = mode == Mode.Replay ? Mode.Fly : Mode.Replay;
            if (was) Begin();
        }
    }

    public void Begin() {
        if (Path == null) return;
        if (t >= Path.Duration) t = 0;
        IsFollowing = true;
        if (keyboard) keyboard.enabled = false;
        if (mode == Mode.Replay) {
            vc.enabled = false;
            rb.isKinematic = true;
        } else {
            rb.isKinematic = false;
            vc.enabled = true;
            if (t == 0) {
                // Start the target where the drone is closest to the path.
                t = Path.NearestIndex(rb.position) * Path.dt;
            }
        }
    }

    public void Stop() {
        if (!IsFollowing) return;
        IsFollowing = false;
        rb.isKinematic = false;
        vc.enabled = true;
        vc.desired_vx = vc.desired_vy = vc.desired_yaw = 0;
        vc.desired_height = rb.position.y;
        if (keyboard) keyboard.enabled = true;  // holds the current height
    }

    void FixedUpdate() {
        if (!IsFollowing) return;
        Path.Evaluate(t, out Vector3 target, out Vector3 vel);

        if (mode == Mode.Replay) {
            rb.MovePosition(target);
            Vector3 flat = new Vector3(vel.x, 0, vel.z);
            if (flat.sqrMagnitude > 1e-4f) rb.MoveRotation(Quaternion.LookRotation(flat));
            CurrentSampleIndex = Path.IndexAtTime(t);
            t += Time.fixedDeltaTime;
        } else {
            Vector3 pos = rb.position;
            Vector3 err = target - pos;
            Vector3 errFlat = new Vector3(err.x, 0, err.z);

            // Velocity command in world frame: feed-forward + position correction.
            Vector3 cmd = new Vector3(vel.x, 0, vel.z) + positionGain * errFlat;
            cmd = Vector3.ClampMagnitude(cmd, maxSpeed);

            // VelocityControl wants forward/right in the drone's yaw frame.
            float yaw = transform.eulerAngles.y;
            Vector3 local = Quaternion.Euler(0, -yaw, 0) * cmd;
            vc.desired_vx = local.z;
            vc.desired_vy = local.x;
            vc.desired_height = target.y;

            // Face the direction of travel.
            Vector3 face = vel.sqrMagnitude > 0.01f ? vel : errFlat;
            if (new Vector2(face.x, face.z).sqrMagnitude > 0.01f) {
                float want = Mathf.Atan2(face.x, face.z) * Mathf.Rad2Deg;
                float yawErr = Mathf.DeltaAngle(yaw, want) * Mathf.Deg2Rad;
                vc.desired_yaw = Mathf.Clamp(yawGain * yawErr, -maxYawRate, maxYawRate);
            } else {
                vc.desired_yaw = 0;
            }

            if (errFlat.magnitude < maxLag) t += Time.fixedDeltaTime;
            CurrentSampleIndex = Path.NearestIndex(pos, Path.IndexAtTime(t));
        }

        if (t > Path.Duration) {
            if (loop) t = 0;
            else if (mode == Mode.Replay) Stop();
            else t = Path.Duration;  // hover at the last waypoint
        }
    }

    void DrawPath() {
        var go = new GameObject("FlightPathLine");
        line = go.AddComponent<LineRenderer>();
        line.material = new Material(Shader.Find("Sprites/Default"));
        line.startColor = line.endColor = new Color(1, 1, 1, 0.6f);
        line.widthMultiplier = 0.08f;
        line.positionCount = Path.Count;
        line.SetPositions(Path.positions);
    }

    void OnDrawGizmos() {
        if (Path == null) return;
        Gizmos.color = Color.white;
        for (int i = 1; i < Path.Count; i++) Gizmos.DrawLine(Path.positions[i - 1], Path.positions[i]);
    }
}

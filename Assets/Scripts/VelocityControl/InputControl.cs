using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;

// Keyboard flying with Unity 6's Input System package.
//   I / K  forward / back      J / L  left / right
//   A / D  turn left / right   W / S  climb / descend
// Keys are ignored while Shift is held, because Shift + keys move the antenna.
// FlightPathFollower disables this component while it is flying the path.
public class InputControl : MonoBehaviour {

    public VelocityControl vc;
    public float maxSpeed = 4f;      // m/s
    public float yawRate = 0.8f;     // rad/s
    public float climbRate = 2f;     // m/s
    public float minHeight = 0.5f;   // m

    private float targetHeight;

    void OnEnable() {
        // Hold whatever height the drone is at when the keyboard takes over.
        if (vc != null) targetHeight = vc.transform.position.y;
    }

    void FixedUpdate() {
        Keyboard k = Keyboard.current;
        if (k == null || vc == null) return;

        bool shift = k.leftShiftKey.isPressed || k.rightShiftKey.isPressed;
        float fwd = shift ? 0 : Axis(k.iKey, k.kKey);
        float side = shift ? 0 : Axis(k.lKey, k.jKey);
        float turn = shift ? 0 : Axis(k.dKey, k.aKey);
        float climb = shift ? 0 : Axis(k.wKey, k.sKey);

        vc.desired_vx = fwd * maxSpeed;
        vc.desired_vy = side * maxSpeed;
        vc.desired_yaw = turn * yawRate;
        targetHeight = Mathf.Max(minHeight, targetHeight + climb * climbRate * Time.fixedDeltaTime);
        vc.desired_height = targetHeight;
    }

    static float Axis(KeyControl positive, KeyControl negative) {
        return (positive.isPressed ? 1f : 0f) - (negative.isPressed ? 1f : 0f);
    }
}

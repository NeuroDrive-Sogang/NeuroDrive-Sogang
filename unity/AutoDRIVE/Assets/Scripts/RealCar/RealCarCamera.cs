using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/*
Puts the front camera of a vehicle where the real camera is and gives it the real lens.

Values come from StreamingAssets/real_car.json (keys camera_*), measured on the car:
clean_ws/docs/SIM_REAL_CALIBRATION.md. Used for every vehicle with "Real Car Model" on; its camera is
the one Socket.cs sends (FrontCameras).

The pose is given in the vehicle's floor frame: origin on the floor under the middle of the rear axle,
forward, left, up. That frame is measured from the four wheel contact points while the car stands still,
so the result does not depend on where the camera object hangs in the prefab or on how far the
suspension has settled. After that the camera moves with the car body as before.

In turns the real car body leans outwards and the camera with it (camera_lean_deg_per_mps2). The Unity car
leans much less, so the camera is tilted by the difference here; the vehicle itself is not touched.

camera_pose = false puts the camera back as the scene had it.
What was applied, and where floor points land in the image, is written to Logs/real_car_camera.txt.
*/
public static class RealCarCamera
{
    private class Original
    {
        public Vector3 localPosition;
        public Quaternion localRotation;
        public bool physical;
        public Vector2 sensorSize, lensShift;
        public float focalLength, fieldOfView, near;
        public Camera.GateFitMode gateFit;
    }

    private class Placed
    {
        public Camera cam;
        public VehicleController car;
        public Quaternion uprightLocalRotation; // as placed, without lean
        public float lean;                      // deg, + = right side of the car up
    }

    private static readonly Dictionary<Camera, Original> originals = new Dictionary<Camera, Original>();
    private static readonly Dictionary<Camera, Placed> placed = new Dictionary<Camera, Placed>();
    private static string applied = "";

    public static void Reset()
    {
        originals.Clear();
        placed.Clear();
        holdUntil = 0f;
        applied = "";
    }

    // Called every frame by RealCarConfig (LateUpdate): the camera leans with the lateral acceleration.
    public static void Lean(RealCarSettings s)
    {
        foreach (Placed p in placed.Values)
        {
            if (p.cam == null || p.car == null || p.car.VehicleRigidBody == null) continue;
            Rigidbody body = p.car.VehicleRigidBody;
            // acceleration towards the inside of the turn, along the car's right-hand side
            float towardsRight = Vector3.Dot(Vector3.Cross(body.angularVelocity, body.linearVelocity), body.transform.right);
            float target = Mathf.Clamp(s.camera_lean_deg_per_mps2*towardsRight, -8f, 8f); // turning right: left side down = right side up
            p.lean += (target - p.lean)*(1f - Mathf.Exp(-Time.deltaTime/Mathf.Max(s.camera_lean_tau_s, 0.001f)));
            Transform parent = p.cam.transform.parent;
            Vector3 axis = parent != null ? parent.InverseTransformDirection(body.transform.forward) : body.transform.forward;
            p.cam.transform.localRotation = Quaternion.AngleAxis(p.lean, axis)*p.uprightLocalRotation;
        }
    }

    // After the car was moved by hand (car_restart): leave the camera as it is for a moment. It moves with the car;
    // placing it needs wheel contact points, and those belong to the old spot until physics has run at the new one.
    private static float holdUntil = 0f;
    public static void Hold(float seconds) { holdUntil = Time.time + seconds; }

    // Called once per second by RealCarConfig. Does nothing until the settings change.
    public static void Apply(RealCarSettings s)
    {
        if (Time.time < holdUntil) return;
        string wanted = JsonUtility.ToJson(s);
        if (wanted == applied) return;
        Socket socket = Object.FindObjectOfType<Socket>();
        if (socket == null || socket.FrontCameras == null || socket.VehicleControllers == null) return;
        bool done = true;
        for (int i = 0; i < socket.FrontCameras.Length && i < socket.VehicleControllers.Length; i++)
        {
            Camera cam = socket.FrontCameras[i];
            VehicleController car = socket.VehicleControllers[i];
            if (cam == null || car == null || !car.RealCarModel) continue;
            Remember(cam);
            if (!s.camera_pose) Restore(cam);
            else if (!Place(cam, car, s)) done = false; // the car is still moving: try again next second
        }
        if (done) applied = wanted;
    }

    private static void Remember(Camera cam)
    {
        if (originals.ContainsKey(cam)) return;
        originals[cam] = new Original
        {
            localPosition = cam.transform.localPosition, localRotation = cam.transform.localRotation,
            physical = cam.usePhysicalProperties, sensorSize = cam.sensorSize, lensShift = cam.lensShift,
            focalLength = cam.focalLength, fieldOfView = cam.fieldOfView, near = cam.nearClipPlane, gateFit = cam.gateFit
        };
    }

    private static void Restore(Camera cam)
    {
        Original o = originals[cam];
        placed.Remove(cam);
        cam.transform.localPosition = o.localPosition;
        cam.transform.localRotation = o.localRotation;
        cam.usePhysicalProperties = o.physical;
        cam.gateFit = o.gateFit;
        cam.sensorSize = o.sensorSize;
        cam.lensShift = o.lensShift;
        cam.focalLength = o.focalLength;
        if (!o.physical) cam.fieldOfView = o.fieldOfView;
        cam.nearClipPlane = o.near;
    }

    private static bool Place(Camera cam, VehicleController car, RealCarSettings s)
    {
        Rigidbody body = car.VehicleRigidBody;
        // "standing" is taken loosely: in manual mode the strong brakes leave a little jitter in the body
        if (body == null || body.linearVelocity.magnitude > 0.1f || body.angularVelocity.magnitude > 0.2f) return false;
        WheelHit fl, fr, rl, rr;
        if (!car.FrontLeftWheelCollider.GetGroundHit(out fl) || !car.FrontRightWheelCollider.GetGroundHit(out fr) ||
            !car.RearLeftWheelCollider.GetGroundHit(out rl) || !car.RearRightWheelCollider.GetGroundHit(out rr)) return false;

        // floor frame of the vehicle: origin under the rear axle, forward / left / up
        Vector3 origin = 0.5f*(rl.point + rr.point);
        Vector3 up = (fl.normal + fr.normal + rl.normal + rr.normal).normalized;
        Vector3 forward = Vector3.ProjectOnPlane(0.5f*(fl.point + fr.point) - origin, up).normalized;
        Vector3 left = Vector3.Cross(forward, up);

        // camera axes written in that frame (x forward, y left, z up): yaw to the left, pitch down, then roll
        // about the viewing direction (+ = right side of the image tilted down)
        float pitch = s.camera_pitch_down_deg*Mathf.Deg2Rad, yaw = s.camera_yaw_left_deg*Mathf.Deg2Rad, roll = s.camera_roll_deg*Mathf.Deg2Rad;
        Vector3 view = new Vector3(Mathf.Cos(pitch)*Mathf.Cos(yaw), Mathf.Cos(pitch)*Mathf.Sin(yaw), -Mathf.Sin(pitch));
        Vector3 levelRight = new Vector3(Mathf.Sin(yaw), -Mathf.Cos(yaw), 0f);
        Vector3 levelDown = Vector3.Cross(view, levelRight);
        Vector3 down = -Mathf.Sin(roll)*levelRight + Mathf.Cos(roll)*levelDown;
        Vector3 viewWorld = forward*view.x + left*view.y + up*view.z;
        Vector3 upWorld = -(forward*down.x + left*down.y + up*down.z);
        cam.transform.SetPositionAndRotation(
            origin + forward*s.camera_forward_m + left*s.camera_left_m + up*s.camera_height_m,
            Quaternion.LookRotation(viewWorld, upWorld));
        placed[cam] = new Placed { cam = cam, car = car, uprightLocalRotation = cam.transform.localRotation, lean = 0f };

        // lens: focal lengths and principal point in pixels of a camera_ref_width x camera_ref_height image
        float width = cam.pixelWidth, height = cam.pixelHeight;
        float scaleX = width/Mathf.Max(s.camera_ref_width, 1f), scaleY = height/Mathf.Max(s.camera_ref_height, 1f);
        float fx = s.camera_fx*scaleX, fy = s.camera_fy*scaleY;
        Vector2 principal = new Vector2(s.camera_cx*scaleX, height - s.camera_cy*scaleY); // screen coordinates count from the bottom
        cam.usePhysicalProperties = true;
        cam.gateFit = Camera.GateFitMode.None;
        cam.focalLength = 10f;
        cam.sensorSize = new Vector2(10f*width/fx, 10f*height/fy);
        if (s.camera_near_m > 0f) cam.nearClipPlane = s.camera_near_m;
        // lens shift that puts the viewing direction on the principal point: found by trying two shifts
        Vector3 ahead = cam.transform.position + cam.transform.forward*10f;
        cam.lensShift = Vector2.zero;
        Vector3 at0 = cam.WorldToScreenPoint(ahead);
        cam.lensShift = new Vector2(0.1f, 0.1f);
        Vector3 at1 = cam.WorldToScreenPoint(ahead);
        float perShiftX = (at1.x - at0.x)/0.1f, perShiftY = (at1.y - at0.y)/0.1f;
        if (Mathf.Abs(perShiftX) > 1f && Mathf.Abs(perShiftY) > 1f)
            cam.lensShift = new Vector2((principal.x - at0.x)/perShiftX, (principal.y - at0.y)/perShiftY);
        else
            cam.lensShift = new Vector2((0.5f*width - principal.x)/width, (0.5f*height - principal.y)/height);

        Report(cam, car, s, origin, forward, left, up);
        return true;
    }

    private static string F(float value, string format) { return value.ToString(format, CultureInfo.InvariantCulture); }

    // What the camera really does now, measured through Unity's own projection.
    private static void Report(Camera cam, VehicleController car, RealCarSettings s, Vector3 origin, Vector3 forward, Vector3 left, Vector3 up)
    {
        float height = cam.pixelHeight;
        Transform t = cam.transform;
        Vector3 offset = t.position - origin;
        Vector3 centre = cam.WorldToScreenPoint(t.position + t.forward*10f);
        Vector3 toRight = cam.WorldToScreenPoint(t.position + t.forward*10f + t.right);
        Vector3 toUp = cam.WorldToScreenPoint(t.position + t.forward*10f + t.up);
        StringBuilder text = new StringBuilder();
        text.AppendLine("vehicle " + car.name + ", camera " + cam.name + ", image " + cam.pixelWidth + " x " + cam.pixelHeight);
        text.AppendLine("lens position in the floor frame: forward " + F(Vector3.Dot(offset, forward), "F4") + " m, left " + F(Vector3.Dot(offset, left), "F4") +
                        " m, height " + F(Vector3.Dot(offset, up), "F4") + " m");
        text.AppendLine("viewing direction: pitch down " + F(Mathf.Asin(-Vector3.Dot(t.forward, up))*Mathf.Rad2Deg, "F3") + " deg, yaw left " +
                        F(Mathf.Atan2(Vector3.Dot(t.forward, left), Vector3.Dot(t.forward, forward))*Mathf.Rad2Deg, "F3") + " deg, roll " +
                        F(Mathf.Atan2(-Vector3.Dot(t.right, up), Vector3.Dot(t.up, up))*Mathf.Rad2Deg, "F3") + " deg");
        text.AppendLine("lens: fx " + F((toRight.x - centre.x)*10f, "F2") + ", fy " + F((toUp.y - centre.y)*10f, "F2") + ", cx " + F(centre.x, "F2") + ", cy " +
                        F(height - centre.y, "F2") + " px; lens shift " + F(cam.lensShift.x, "F5") + " / " + F(cam.lensShift.y, "F5") + ", near " + F(cam.nearClipPlane, "F3") + " m");
        text.AppendLine("camera parent: " + (t.parent != null ? t.parent.name : "-") + ", local position " + t.localPosition.ToString("F4") + ", local euler " + t.localEulerAngles.ToString("F3"));
        text.AppendLine("floor points (forward m, left m from the point under the rear axle) -> pixel (u, v from the top):");
        foreach (float x in new float[] { 0.7f, 1.0f, 1.5f, 2.0f, 3.0f })
            foreach (float y in new float[] { -0.4f, 0f, 0.4f })
            {
                Vector3 p = cam.WorldToScreenPoint(origin + forward*x + left*y);
                text.AppendLine("  " + F(x, "F2") + " " + F(y, "F2") + " " + F(p.x, "F2") + " " + F(height - p.y, "F2"));
            }
        try
        {
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "real_car_camera.txt"), text.ToString());
        }
        catch (IOException) { }
    }
}

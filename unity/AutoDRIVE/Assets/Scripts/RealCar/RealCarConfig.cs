using System;
using System.IO;
using UnityEngine;

/*
Real-car settings from a file.

While the simulator plays, Assets/StreamingAssets/real_car.json is read (checked once per second) and
its values are written into every VehicleController that has "Real Car Model" switched on. The file
wins over the Inspector, and a change in the file is picked up without stopping Play.

No scene object is needed: this component creates itself when Play starts, and only if the file exists.
Remove or rename the file to go back to the Inspector values.

What each value means and where it was measured: clean_ws/docs/SIM_REAL_CALIBRATION.md
*/
[Serializable]
public class RealCarSettings
{
    // The field names are the keys of real_car.json. A key missing in the file keeps the value below.

    // speed response to the VESC duty
    public float duty_limit = 0.09f;          // duty that AutonomousThrottle = 1 stands for
    public float speed_per_duty = 16.5f;      // m/s per unit duty above start_duty
    public float start_duty = 0.0225f;        // the car does not move below this duty
    public float tau_speed_up_s = 0.52f;
    public float tau_slow_down_s = 0.45f;
    public float tau_duty_zero_s = 0.29f;
    public float throttle_delay_s = 0f;       // dead time before a new duty acts

    // steering
    public float steering_limit_deg = 26.2f;  // wheel angle at full servo travel
    public float steering_rate_deg_s = 200f;  // how fast the wheel angle can change
    public float steering_delay_s = 0f;       // dead time before a new servo value acts

    // simulator timing (0 or negative = leave what the project has)
    public float fixed_timestep_s = 0f;       // physics step
    public int target_frame_rate = 0;
    public int vsync_count = -1;

    // change this number (any other value) and every real-car vehicle is put back where it stood when Play started
    public int car_restart = 0;

    public string car_restart_pose = "";      // "" = where it stood at Play; "x z fx fz" = that place, looking along (fx, fz)

    // change this number (any other value) and Logs/sim_map.json is written again from the scene as it is now
    // (SimGroundTruth.cs): for cones and other things that were moved while playing
    public int map_write = 0;

    // ground truth for the teacher and for checking drives (SimGroundTruth.cs): 0 = no live stream
    public int truth_port = 0;
    // the view from above as ground truth (SimBevCamera.cs): 0 = no pictures
    public int bev_port = 0;
    public string bev_texture = "Vehicle 1 Rear Camera"; // the camera that draws into the render texture of this name
    // variety for teaching drives (negative = leave what the scene has)
    public float npc_speed_mps = -1f;         // speed of the other cars (WaypointFollower)
    public float light_red_s = -1f;           // how long the traffic light stays red once the car has triggered it

    // camera image in the telemetry
    public int camera_every_n = 1;            // send the image with every n-th telemetry message
    public bool camera_async = false;         // true: capture without stopping the frame (FrameGrabber)
    public float camera_fps = 30f;            // with camera_async: images per second
    public int camera_jpeg_quality = 75;

    // lane track as wide as the real one (RealCarTrack.cs)
    public float track_scale = 1f;            // enlarges the track roots in the floor plane, around the car's start
    public string track_roots = "";           // names of the root objects of the track, comma separated
    public string track_keep_size = "";       // names of objects that move with the track but keep their size ("X" also means "X (n)")

    // how the track looks to the camera (RealCarLook.cs)
    public float road_grey = -1f;             // negative = the road as the scene has it; 0-255 = the grey of the tiles' dark surface (lines stay white)
    public string road_color = "";            // "r g b" (0-255): the tiles' dark surface in this colour instead of a grey; "" = road_grey decides
    public float exposure_ev = 0f;            // the whole camera picture this many EV brighter (+) or darker (-); 0 = as the scene
    public float exposure_fixed_ev = -100f;   // above -99: no automatic exposure, every camera exposed for this EV100 (the tunnel stays dark)
    public float exposure_limit_min_ev = 1f;  // with min <= max: the automatic exposure may only move between these two EV100
    public float exposure_limit_max_ev = 0f;  //   (min above max = as the scene)

    // 2-D LiDAR as the real one delivers it (LIDAR.cs of the vehicle; Socket.cs sends it)
    public bool lidar_apply = false;          // false: the LIDAR component stays as the scene has it
    public float lidar_scan_rate_hz = 39.2f;
    public float lidar_min_angle_deg = -180f;
    public float lidar_max_angle_deg = 180f;
    public float lidar_resolution_deg = 0.2f;
    public float lidar_min_range_m = 0.05f;
    public float lidar_max_range_m = 40f;
    public bool lidar_see_invisible_triggers = false; // false: rays pass through trigger zones that cannot be seen

    // where the real camera is and how it looks (RealCarCamera.cs). Position: from the floor point under the
    // rear axle. Lens: focal lengths and principal point in pixels of a camera_ref_width x camera_ref_height image.
    public bool camera_pose = false;          // false: the camera stays as the scene has it
    public float camera_forward_m = 0.257f;
    public float camera_left_m = 0.001f;
    public float camera_height_m = 0.198f;
    public float camera_pitch_down_deg = 3.1f;
    public float camera_yaw_left_deg = -0.5f;
    public float camera_roll_deg = -1.4f;     // + = right side of the image tilted down
    public float camera_fx = 986.9f;
    public float camera_fy = 986.6f;
    public float camera_cx = 659.29f;
    public float camera_cy = 350.18f;
    public float camera_ref_width = 1280f;
    public float camera_ref_height = 720f;
    public float camera_near_m = 0f;          // 0 = leave the near clip plane
    public float camera_lean_deg_per_mps2 = 0f; // extra outward lean of the camera per m/s^2 of lateral acceleration
    public float camera_lean_tau_s = 0.1f;    // how quickly the lean follows
}

public class RealCarConfig : MonoBehaviour
{
    public static RealCarSettings Settings = new RealCarSettings();
    public static bool Active = false; // true once the file has been read

    public static string FilePath
    {
        get { return Path.Combine(Application.streamingAssetsPath, "real_car.json"); }
    }

    private static int telemetryCount = 0;
    private int restartSeen = 0;
    private bool restartKnown = false;
    private readonly System.Collections.Generic.Dictionary<Rigidbody, Pose> startPoses = new System.Collections.Generic.Dictionary<Rigidbody, Pose>();
    private DateTime readStamp = DateTime.MinValue;
    private float nextCheck = 0f;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void Install()
    {
        Settings = new RealCarSettings();
        Active = false;
        telemetryCount = 0;
        FrameGrabber.ResetAsyncCapture();
        RealCarCamera.Reset();
        RealCarTrack.Reset();
        RealCarLook.Reset();
        if (!File.Exists(FilePath)) return;
        GameObject host = new GameObject("RealCarConfig (real_car.json)");
        DontDestroyOnLoad(host);
        host.AddComponent<RealCarConfig>();
        host.AddComponent<SimDiagnostics>();
        host.AddComponent<SimGroundTruth>();
        host.AddComponent<SimBevCamera>();
    }

    // Socket.cs asks this once per telemetry message: does this one carry the camera image?
    public static bool NextTelemetryHasCamera()
    {
        telemetryCount++;
        if (!Active || Settings.camera_every_n <= 1) return true;
        return telemetryCount % Settings.camera_every_n == 0;
    }

    // The Reset button of the simulator loads the scene again (SceneReset.cs). This object stays, but the car, the
    // camera and the track are new objects: place the camera and scale the track again, forget the old start pose.
    void OnEnable() { UnityEngine.SceneManagement.SceneManager.sceneLoaded += OnSceneLoaded; }
    void OnDisable() { UnityEngine.SceneManagement.SceneManager.sceneLoaded -= OnSceneLoaded; }
    private void OnSceneLoaded(UnityEngine.SceneManagement.Scene scene, UnityEngine.SceneManagement.LoadSceneMode mode)
    {
        FrameGrabber.ResetAsyncCapture();
        RealCarCamera.Reset();
        RealCarTrack.Reset();
        RealCarLook.Reset();
        startPoses.Clear();
        Debug.Log("real_car.json: the scene was loaded again, camera and track are set up again");
    }

    void Update()
    {
        if (Time.unscaledTime < nextCheck) return;
        nextCheck = Time.unscaledTime + 1f;
        Read();
        if (Active) Apply();
    }

    // The LIDAR of each real-car vehicle gets the real layout, and Socket.cs is told to send it
    // (in the F1TENTH scene the "LIDAR Units" list of the Socket component is empty).
    private void ApplyLidar(RealCarSettings s)
    {
        Socket socket = FindObjectOfType<Socket>();
        if (socket == null || socket.VehicleControllers == null) return;
        LIDAR[] units = new LIDAR[socket.VehicleControllers.Length];
        for (int i = 0; i < units.Length; i++)
        {
            VehicleController car = socket.VehicleControllers[i];
            LIDAR lidar = car != null ? car.GetComponentInChildren<LIDAR>(true) : null;
            units[i] = lidar;
            if (lidar == null || !car.RealCarModel) continue;
            lidar.ScanRate = Mathf.Clamp(s.lidar_scan_rate_hz, 1f, 100f);
            lidar.MinimumAngularRange = s.lidar_min_angle_deg;
            lidar.MaximumAngularRange = s.lidar_max_angle_deg;
            lidar.Resolution = Mathf.Max(s.lidar_resolution_deg, 0.01f);
            lidar.MinimumLinearRange = s.lidar_min_range_m;
            lidar.MaximumLinearRange = s.lidar_max_range_m;
            lidar.SeeInvisibleTriggers = s.lidar_see_invisible_triggers;
        }
        if (socket.LIDARUnits == null || socket.LIDARUnits.Length == 0) socket.LIDARUnits = units;
    }

    void LateUpdate()
    {
        if (Active && Settings.camera_pose) RealCarCamera.Lean(Settings);
    }

    private void Read()
    {
        try
        {
            if (!File.Exists(FilePath)) return;
            DateTime stamp = File.GetLastWriteTimeUtc(FilePath);
            if (stamp == readStamp) return;
            RealCarSettings fresh = new RealCarSettings();
            JsonUtility.FromJsonOverwrite(File.ReadAllText(FilePath), fresh);
            readStamp = stamp;
            Settings = fresh;
            Active = true;
            Debug.Log("real_car.json read: these values now override the Inspector of every vehicle with Real Car Model on");
        }
        catch (Exception error)
        {
            Debug.LogWarning("real_car.json could not be read, keeping the previous values: " + error.Message);
        }
    }

    // Every body of the real-car vehicles back to its pose at Play start, standing still (parents come before children).
    private void RestartCars()
    {
        foreach (VehicleController car in FindObjectsOfType<VehicleController>())
        {
            if (!car.RealCarModel) continue;
            Pose mainStart;
            if (car.VehicleRigidBody == null || !startPoses.TryGetValue(car.VehicleRigidBody, out mainStart)) continue;
            // where to: the start pose, or car_restart_pose = "x z fx fz" (same height, turned about the vertical axis)
            Vector3 target = mainStart.position;
            Quaternion turn = Quaternion.identity;
            string[] parts = (Settings.car_restart_pose ?? "").Split(new char[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            float x, z, fx, fz;
            System.Globalization.CultureInfo inv = System.Globalization.CultureInfo.InvariantCulture;
            System.Globalization.NumberStyles any = System.Globalization.NumberStyles.Float;
            if (parts.Length == 4 && float.TryParse(parts[0], any, inv, out x) && float.TryParse(parts[1], any, inv, out z) &&
                float.TryParse(parts[2], any, inv, out fx) && float.TryParse(parts[3], any, inv, out fz) && fx*fx + fz*fz > 1e-6f)
            {
                target = new Vector3(x, mainStart.position.y, z);
                Vector3 was = Vector3.ProjectOnPlane(mainStart.rotation*Vector3.forward, Vector3.up).normalized;
                turn = Quaternion.FromToRotation(was, new Vector3(fx, 0f, fz).normalized);
                if (Vector3.Dot(was, new Vector3(fx, 0f, fz).normalized) < -0.9999f) turn = Quaternion.AngleAxis(180f, Vector3.up);
            }
            foreach (Rigidbody body in car.GetComponentsInChildren<Rigidbody>())
            {
                Pose start;
                if (!startPoses.TryGetValue(body, out start)) continue;
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
                body.transform.SetPositionAndRotation(target + turn*(start.position - mainStart.position), turn*start.rotation);
            }
        }
        Physics.SyncTransforms();
        RealCarCamera.Hold(1.5f); // the wheel contact points are those of the old spot until physics has run there
        SimGroundTruth.ResetScenario();
        Debug.Log("real_car.json: car_restart changed, the car and the scene are back at the start");
    }

    // Written every second, so a vehicle that appears or is switched to the real-car model later gets the values too.
    private void Apply()
    {
        RealCarSettings s = Settings;
        foreach (VehicleController car in FindObjectsOfType<VehicleController>())
        {
            if (!car.RealCarModel) continue;
            car.RealDutyLimit = s.duty_limit;
            car.RealSpeedPerDuty = s.speed_per_duty;
            car.RealStartDuty = s.start_duty;
            car.RealTauSpeedUp = s.tau_speed_up_s;
            car.RealTauSlowDown = s.tau_slow_down_s;
            car.RealTauDutyZero = s.tau_duty_zero_s;
            car.RealThrottleDelay = s.throttle_delay_s;
            car.SteeringLimit = s.steering_limit_deg;
            car.RealSteeringRate = s.steering_rate_deg_s;
            car.RealSteeringDelay = s.steering_delay_s;
            // start pose: where the car has come to rest on its wheels after Play began
            Rigidbody main = car.VehicleRigidBody;
            if (main != null && !startPoses.ContainsKey(main) && Time.timeSinceLevelLoad > 2f &&
                main.linearVelocity.magnitude < 0.05f && main.angularVelocity.magnitude < 0.1f)
                foreach (Rigidbody body in car.GetComponentsInChildren<Rigidbody>())
                    startPoses[body] = new Pose(body.transform.position, body.transform.rotation);
        }
        if (restartKnown && s.car_restart != restartSeen) RestartCars();
        restartSeen = s.car_restart;
        restartKnown = true;
        if (s.fixed_timestep_s > 0f) Time.fixedDeltaTime = s.fixed_timestep_s;
        if (s.target_frame_rate != 0) Application.targetFrameRate = s.target_frame_rate;
        if (s.vsync_count >= 0) QualitySettings.vSyncCount = s.vsync_count;
        if (s.lidar_apply) ApplyLidar(s);
        RealCarTrack.Apply(s);
        RealCarLook.Apply(s);
        RealCarCamera.Apply(s);
    }
}

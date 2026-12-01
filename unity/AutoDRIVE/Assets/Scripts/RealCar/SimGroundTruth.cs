using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Reflection;
using System.Text;
using UnityEngine;

/*
Ground truth of the simulation: what only the simulator knows. It is for the teacher that drives the car when
training data is made, and for checking a drive afterwards (did it stay in the lane, did it touch something,
where did it stop). A real car has none of this, so nothing that drives the real car may read it.

  Logs/sim_map.json   written 3 s after Play, after the scene is loaded again, and whenever map_write of
                      real_car.json gets another number (things moved while playing are in no file otherwise): where
                      the track tiles, the colliders (cones, tunnel walls, trigger zones ...), the cones, the other
                      cars with their waypoints and the traffic lights are, in Unity world metres (x, z), after the
                      track scaling. The car and the other cars are given where they stood at Play, also in a later write.
  ResetScenario()     called with car_restart: traffic lights green and armed again, other cars back at their start
  live stream         50 lines of JSON text per second to 127.0.0.1:<truth_port> (real_car.json; 0 = off): time,
                      pose and speed of the car, steering angle, collisions so far, whether the traffic light is red,
                      where the other cars are (1 = it can be seen: waiting, driving or arrived; 0 = not in the scene yet)

Created by RealCarConfig (only when StreamingAssets/real_car.json exists). It only reads the scene.
Directions are sent as the forward vector (fx, fz), so no angle convention has to be agreed on.
*/
[Serializable] public class TruthBox { public string name, path; public float x, y, z, fx, fz, size_x, size_y, size_z; public bool trigger, box; }
[Serializable] public class TruthPoint { public float x, z; }
[Serializable] public class TruthCar { public string name; public float x, z, fx, fz, speed, turn_speed; public bool loop, active; public List<TruthPoint> waypoints = new List<TruthPoint>(); }
[Serializable] public class TruthLight { public string name, path; public float red_seconds, rearm_seconds, x, z; }
[Serializable]
public class TruthMap
{
    public float written_at_s, track_scale;
    public float car_x, car_z, car_fx, car_fz, rear_axle_x, rear_axle_z, wheelbase_m, track_width_m;
    public List<TruthBox> tiles = new List<TruthBox>();      // track tiles: position = centre, size = edge lengths
    public List<TruthBox> colliders = new List<TruthBox>();  // everything a ray or the car can meet, except floor and own car
    public List<TruthBox> cones = new List<TruthBox>();      // every drawn object with "cone" in its name or its parents' names
    public List<TruthCar> cars = new List<TruthCar>();       // other vehicles (WaypointFollower)
    public List<TruthLight> lights = new List<TruthLight>(); // trigger zones that switch something (TrafficSignalTrigger)
}

public class SimCollisionCounter : MonoBehaviour
{
    public int count = 0;
    public string last = "";
    void OnCollisionEnter(Collision other) { count++; last = other.collider != null ? other.collider.name : ""; }
}

public class SimGroundTruth : MonoBehaviour
{
    private const float StreamPeriod = 0.02f;
    private static readonly FieldInfo RedObject = typeof(TrafficSignalTrigger).GetField("redLight", BindingFlags.NonPublic | BindingFlags.Instance);
    private static readonly FieldInfo RedSeconds = typeof(TrafficSignalTrigger).GetField("redDuration", BindingFlags.NonPublic | BindingFlags.Instance);
    private static readonly FieldInfo RearmSeconds = typeof(TrafficSignalTrigger).GetField("rearmDelay", BindingFlags.NonPublic | BindingFlags.Instance);
    private static readonly FieldInfo Triggered = typeof(TrafficSignalTrigger).GetField("isTriggered", BindingFlags.NonPublic | BindingFlags.Instance);
    private static readonly MethodInfo SetSignal = typeof(TrafficSignalTrigger).GetMethod("SetSignal", BindingFlags.NonPublic | BindingFlags.Instance);
    private static readonly FieldInfo NextWaypoint = typeof(WaypointFollower).GetField("currentWaypoint", BindingFlags.NonPublic | BindingFlags.Instance);
    private static SimGroundTruth instance;
    private readonly Dictionary<WaypointFollower, Pose> otherStart = new Dictionary<WaypointFollower, Pose>();
    private readonly Dictionary<WaypointFollower, float> otherSpeed = new Dictionary<WaypointFollower, float>();
    private readonly Dictionary<TrafficSignalTrigger, float> redScene = new Dictionary<TrafficSignalTrigger, float>();
    private float nextKnobs = 0f;

    // Everything that reacts to the car goes back to how it was at Play: lights green and armed, other cars at their start.
    public static void ResetScenario()
    {
        if (instance == null || !instance.FindCar()) return;
        foreach (TrafficSignalTrigger light in instance.lights)
        {
            if (light == null) continue;
            light.StopAllCoroutines();
            if (Triggered != null) Triggered.SetValue(light, false);
            Collider zone = light.GetComponent<Collider>();
            if (zone != null) zone.enabled = true;
            if (SetSignal != null) SetSignal.Invoke(light, new object[] { true, false });
        }
        foreach (WaypointFollower other in instance.others)
        {
            Pose start;
            if (other == null || !instance.otherStart.TryGetValue(other, out start)) continue;
            Rigidbody body = other.GetComponent<Rigidbody>();
            if (body != null && !body.isKinematic) { body.linearVelocity = Vector3.zero; body.angularVelocity = Vector3.zero; }
            other.transform.SetPositionAndRotation(start.position, start.rotation);
            if (NextWaypoint != null) NextWaypoint.SetValue(other, 0);
            // Only a follower that has waypoints is switched on again. One without them switches itself off in its Start();
            // switched on here it threw IndexOutOfRangeException in every physics step (500 per second), and Unity wrote
            // them all to Editor.log: about 1 GB per session, and Unity stood still more and more often (found 2026-12-01).
            other.enabled = other.waypoints != null && other.waypoints.Length > 0;
        }
        Physics.SyncTransforms();
    }

    // npc_speed_mps and light_red_s of real_car.json (negative = what the scene has), looked at once per second
    private void ApplyKnobs()
    {
        RealCarSettings s = RealCarConfig.Settings;
        foreach (WaypointFollower other in others)
            if (other != null && otherSpeed.ContainsKey(other)) other.speed = s.npc_speed_mps >= 0f ? s.npc_speed_mps : otherSpeed[other];
        foreach (TrafficSignalTrigger light in lights)
            if (light != null && RedSeconds != null && redScene.ContainsKey(light) && light.GetComponentInParent<TLController>() != null)
                RedSeconds.SetValue(light, s.light_red_s >= 0f ? s.light_red_s : redScene[light]);
    }

    private bool mapWritten = false;
    private int mapAskSeen = 0;
    private bool mapAskKnown = false, carStartKnown = false;
    private Vector3 carStartBody, carStartForward, carStartRear;   // the car when the first map was written
    private VehicleController car;
    private SimCollisionCounter collisions;
    private TrafficSignalTrigger[] lights = new TrafficSignalTrigger[0];
    private WaypointFollower[] others = new WaypointFollower[0];
    private TcpClient client;
    private volatile bool connecting = false;
    private float nextConnect = 0f, sinceLine = 0f;
    private readonly StringBuilder line = new StringBuilder(512);

    void OnEnable() { instance = this; UnityEngine.SceneManagement.SceneManager.sceneLoaded += OnSceneLoaded; }
    void OnDisable() { UnityEngine.SceneManagement.SceneManager.sceneLoaded -= OnSceneLoaded; Disconnect(); }
    private void OnSceneLoaded(UnityEngine.SceneManagement.Scene scene, UnityEngine.SceneManagement.LoadSceneMode mode) { mapWritten = false; carStartKnown = false; car = null; }

    void Update()
    {
        if (RealCarConfig.Active)
        {
            int asked = RealCarConfig.Settings.map_write;   // another number than last time: write the map again
            if (mapAskKnown && asked != mapAskSeen) mapWritten = false;
            mapAskSeen = asked;
            mapAskKnown = true;
        }
        if (!mapWritten && RealCarConfig.Active && Time.timeSinceLevelLoad > 3f) WriteMap();
        if (RealCarConfig.Active && car != null && Time.unscaledTime >= nextKnobs) { nextKnobs = Time.unscaledTime + 1f; ApplyKnobs(); }
        int port = RealCarConfig.Active ? RealCarConfig.Settings.truth_port : 0;
        if (port <= 0) { Disconnect(); return; }
        if ((client == null || !client.Connected) && !connecting && Time.unscaledTime >= nextConnect)
        {
            nextConnect = Time.unscaledTime + 2f;
            Disconnect();
            connecting = true;
            TcpClient fresh = new TcpClient();
            fresh.NoDelay = true;
            client = fresh;
            try
            {
                fresh.BeginConnect("127.0.0.1", port, result =>
                {
                    try { fresh.EndConnect(result); fresh.Client.Blocking = false; } catch (Exception) { }
                    connecting = false;
                }, null);
            }
            catch (Exception) { connecting = false; }
        }
    }

    private void Disconnect()
    {
        if (client != null) { try { client.Close(); } catch (Exception) { } }
        client = null;
    }

    private bool FindCar()
    {
        if (car != null) return true;
        foreach (VehicleController candidate in FindObjectsOfType<VehicleController>())
            if (candidate.RealCarModel && candidate.VehicleRigidBody != null) { car = candidate; break; }
        if (car == null) return false;
        collisions = car.VehicleRigidBody.GetComponent<SimCollisionCounter>();
        if (collisions == null) collisions = car.VehicleRigidBody.gameObject.AddComponent<SimCollisionCounter>();
        lights = FindObjectsOfType<TrafficSignalTrigger>();
        others = FindObjectsOfType<WaypointFollower>(true);
        otherStart.Clear(); otherSpeed.Clear(); redScene.Clear();
        foreach (WaypointFollower other in others)
        {
            otherStart[other] = new Pose(other.transform.position, other.transform.rotation);
            otherSpeed[other] = other.speed;
        }
        foreach (TrafficSignalTrigger light in lights)
            if (RedSeconds != null) redScene[light] = (float)RedSeconds.GetValue(light);
        return true;
    }

    // ---------------------------------------------------------------- live stream
    void FixedUpdate()
    {
        sinceLine += Time.fixedDeltaTime;
        if (sinceLine < StreamPeriod - 1e-4f) return;
        sinceLine = 0f;
        if (client == null || connecting || !client.Connected || !FindCar()) return;
        Rigidbody body = car.VehicleRigidBody;
        Vector3 forward = body.transform.forward, rear = RearAxle();
        line.Length = 0;
        line.Append("{\"t\":").Append(N(Time.time, "F3"));
        line.Append(",\"x\":").Append(N(body.position.x)).Append(",\"z\":").Append(N(body.position.z));
        line.Append(",\"rx\":").Append(N(rear.x)).Append(",\"rz\":").Append(N(rear.z));
        line.Append(",\"fx\":").Append(N(forward.x)).Append(",\"fz\":").Append(N(forward.z));
        line.Append(",\"vx\":").Append(N(body.linearVelocity.x)).Append(",\"vz\":").Append(N(body.linearVelocity.z));
        // CurrentSteeringAngle is in radians, left positive; the stream gives degrees, right positive (until 2026-12-01 it
        // sent the radians as they were: /sim/truth steering_deg was radians with the wrong sign; nothing read it)
        line.Append(",\"wy\":").Append(N(body.angularVelocity.y)).Append(",\"steer_deg\":").Append(N(-car.CurrentSteeringAngle*Mathf.Rad2Deg, "F2"));
        line.Append(",\"collisions\":").Append(collisions != null ? collisions.count : 0);
        bool redLight = false;   // a real traffic light (it has a TLController above it; the zone that starts the other car has none)
        foreach (TrafficSignalTrigger light in lights)
        {
            if (light == null || RedObject == null || light.GetComponentInParent<TLController>() == null) continue;
            GameObject red = RedObject.GetValue(light) as GameObject;
            if (red != null && red.activeInHierarchy) redLight = true;
        }
        line.Append(",\"red\":").Append(redLight ? "1" : "0").Append(",\"cars\":[");
        for (int i = 0; i < others.Length; i++)
        {
            WaypointFollower other = others[i];
            if (other == null) { line.Append(i > 0 ? ",null" : "null"); continue; }
            Vector3 p = other.transform.position, f = other.transform.forward;
            line.Append(i > 0 ? "," : "").Append('[').Append(N(p.x)).Append(',').Append(N(p.z)).Append(',').Append(N(f.x)).Append(',').Append(N(f.z))
                .Append(',').Append(other.gameObject.activeInHierarchy ? "1" : "0").Append(']');   // 1 = it can be seen (also after it has arrived)
        }
        line.Append("]}\n");
        try { client.Client.Send(Encoding.ASCII.GetBytes(line.ToString())); }
        catch (SocketException error) { if (error.SocketErrorCode != SocketError.WouldBlock) Disconnect(); } // receiver busy: this line is dropped
        catch (Exception) { Disconnect(); }
    }

    private Vector3 RearAxle() { return RearAxleOf(car); }

    // the middle of the rear axle: the point every position of the car is given for (also used by SimBevCamera)
    public static Vector3 RearAxleOf(VehicleController vehicle)
    {
        return 0.5f*(vehicle.RearLeftWheelCollider.transform.position + vehicle.RearRightWheelCollider.transform.position);
    }

    private static string N(float value, string format = "F4") { return value.ToString(format, CultureInfo.InvariantCulture); }

    // ---------------------------------------------------------------- map file
    private static string PathOf(Transform t)
    {
        string path = t.name;
        for (Transform p = t.parent; p != null; p = p.parent) path = p.name + "/" + path;
        return path;
    }

    private static TruthBox BoxOf(Transform t, Vector3 centre, Vector3 size, bool trigger, bool box)
    {
        Vector3 f = Vector3.ProjectOnPlane(t.forward, Vector3.up);
        f = f.sqrMagnitude > 1e-6f ? f.normalized : Vector3.forward;
        return new TruthBox { name = t.name, path = PathOf(t), x = centre.x, y = centre.y, z = centre.z, fx = f.x, fz = f.z,
                              size_x = Mathf.Abs(size.x), size_y = Mathf.Abs(size.y), size_z = Mathf.Abs(size.z), trigger = trigger, box = box };
    }

    private void WriteMap()
    {
        if (!FindCar()) return;
        mapWritten = true;
        RealCarSettings s = RealCarConfig.Settings;
        Rigidbody body = car.VehicleRigidBody;
        Vector3 rear = RearAxle(), front = 0.5f*(car.FrontLeftWheelCollider.transform.position + car.FrontRightWheelCollider.transform.position);
        if (!carStartKnown) { carStartBody = body.position; carStartForward = body.transform.forward; carStartRear = rear; carStartKnown = true; }
        TruthMap map = new TruthMap
        {
            written_at_s = Time.time, track_scale = s.track_scale, car_x = carStartBody.x, car_z = carStartBody.z,
            car_fx = carStartForward.x, car_fz = carStartForward.z, rear_axle_x = carStartRear.x, rear_axle_z = carStartRear.z,
            wheelbase_m = Vector3.Distance(front, rear),
            track_width_m = Vector3.Distance(car.RearLeftWheelCollider.transform.position, car.RearRightWheelCollider.transform.position)
        };
        foreach (string part in (s.track_roots ?? "").Split(','))
        {
            GameObject root = part.Trim().Length > 0 ? GameObject.Find(part.Trim()) : null;
            if (root == null) continue;
            // The tiles of the track: straight below the root, or inside a group below it (2026-12-01: "Line").
            // Not the ones below an object with "cone" in its name: those are practice lanes (they are in `cones`).
            foreach (Transform tile in root.GetComponentsInChildren<Transform>(false))
            {
                if (tile == root.transform) continue;
                string lower = tile.name.ToLowerInvariant();
                if (!(lower.StartsWith("straight") || lower.StartsWith("curve") || lower.StartsWith("stopline"))) continue;
                if (PathOf(tile.parent).ToLowerInvariant().Contains("cone")) continue;
                map.tiles.Add(BoxOf(tile, tile.position, tile.lossyScale, false, true));
            }
        }
        foreach (Collider c in FindObjectsOfType<Collider>())
        {
            if (c.transform.IsChildOf(car.transform) || c.transform.root == car.transform.root || c.name == "Floor" || c is WheelCollider) continue;
            BoxCollider box = c as BoxCollider;
            if (box != null) map.colliders.Add(BoxOf(c.transform, c.transform.TransformPoint(box.center), Vector3.Scale(box.size, c.transform.lossyScale), c.isTrigger, true));
            else map.colliders.Add(BoxOf(c.transform, c.bounds.center, c.bounds.size, c.isTrigger, false));
        }
        foreach (Renderer r in FindObjectsOfType<Renderer>())
        {
            if (!r.enabled || r.transform.IsChildOf(car.transform)) continue;
            if (PathOf(r.transform).ToLowerInvariant().Contains("cone")) map.cones.Add(BoxOf(r.transform, r.bounds.center, r.bounds.size, false, false));
        }
        foreach (WaypointFollower other in others)
        {
            if (other == null) continue;
            Pose start;                                      // where it stood at Play (it may be somewhere along its way now)
            if (!otherStart.TryGetValue(other, out start)) start = new Pose(other.transform.position, other.transform.rotation);
            Vector3 forward = start.rotation*Vector3.forward;
            TruthCar entry = new TruthCar { name = PathOf(other.transform), x = start.position.x, z = start.position.z,
                                            fx = forward.x, fz = forward.z, speed = other.speed,
                                            turn_speed = other.turnSpeed, loop = other.loop, active = other.isActiveAndEnabled };
            if (other.waypoints != null)
                foreach (Transform w in other.waypoints)
                    if (w != null) entry.waypoints.Add(new TruthPoint { x = w.position.x, z = w.position.z });
            map.cars.Add(entry);
        }
        foreach (TrafficSignalTrigger light in lights)
        {
            if (light == null) continue;
            GameObject red = RedObject != null ? RedObject.GetValue(light) as GameObject : null;
            map.lights.Add(new TruthLight { name = light.name, path = PathOf(light.transform),
                                            red_seconds = RedSeconds != null ? (float)RedSeconds.GetValue(light) : 0f,
                                            rearm_seconds = RearmSeconds != null ? (float)RearmSeconds.GetValue(light) : 0f,
                                            x = red != null ? red.transform.position.x : light.transform.position.x,
                                            z = red != null ? red.transform.position.z : light.transform.position.z });
        }
        try
        {
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "sim_map.json"), JsonUtility.ToJson(map, true));
        }
        catch (IOException) { }
    }
}

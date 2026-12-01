using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.Rendering;

/*
Says what the simulator is doing, in two files in the project's Logs folder (next to Assets):

  real_car_diag.csv   one line per second: frame rate, physics steps per frame and their cost,
                      telemetry messages per second and their cost, camera capture cost
  real_car_info.txt   written once, 2 s after Play: graphics device, quality level, physics step,
                      every enabled camera with its image size, every vehicle with its settings

Created by RealCarConfig (only when StreamingAssets/real_car.json exists). It only measures.
*/
public class SimDiagnostics : MonoBehaviour
{
    private static long captureTicks = 0, telemetryTicks = 0;
    private static int captures = 0, telemetries = 0;

    // FrameGrabber and Socket call these with the Stopwatch timestamp taken before their work.
    public static void AddCapture(long startTimestamp) { captureTicks += Stopwatch.GetTimestamp() - startTimestamp; captures++; }
    public static void AddTelemetry(long startTimestamp) { telemetryTicks += Stopwatch.GetTimestamp() - startTimestamp; telemetries++; }

    private string folder;
    private int frames = 0, fixedSteps = 0;
    private float frameTimeMax = 0f, windowStart = 0f;
    private long fixedLoopTicks = 0, fixedLoopStart = 0;
    private bool fixedRanThisFrame = false, infoWritten = false;

    void Start()
    {
        folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
        try
        {
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "real_car_diag.csv"),
                "time_s,sim_time_s,fps,frame_ms_mean,frame_ms_max,fixed_steps_per_frame,fixed_dt_ms,fixed_loop_ms_per_frame," +
                "telemetry_per_s,telemetry_ms_each,captures_per_s,capture_ms_each,time_scale,focused\n");
        }
        catch (IOException) { }
        captureTicks = telemetryTicks = 0;
        captures = telemetries = 0;
        windowStart = Time.unscaledTime;
    }

    void FixedUpdate()
    {
        if (!fixedRanThisFrame)
        {
            fixedRanThisFrame = true;
            fixedLoopStart = Stopwatch.GetTimestamp();
        }
        fixedSteps++;
    }

    void Update()
    {
        if (fixedRanThisFrame) fixedLoopTicks += Stopwatch.GetTimestamp() - fixedLoopStart; // physics + all FixedUpdate scripts of this frame
        fixedRanThisFrame = false;
        frames++;
        frameTimeMax = Mathf.Max(frameTimeMax, Time.unscaledDeltaTime);
        float elapsed = Time.unscaledTime - windowStart;
        if (!infoWritten && Time.unscaledTime > 2f) WriteInfo();
        if (elapsed < 1f) return;

        double msPerTick = 1000.0 / Stopwatch.Frequency;
        string line = string.Join(",",
            F(Time.unscaledTime, "F1"), F(Time.time, "F1"), F(frames / elapsed, "F1"), F(1000f * elapsed / frames, "F1"),
            F(1000f * frameTimeMax, "F1"), F((float)fixedSteps / frames, "F1"), F(1000f * Time.fixedDeltaTime, "F2"),
            F((float)(fixedLoopTicks * msPerTick / frames), "F2"), F(telemetries / elapsed, "F1"),
            F(telemetries > 0 ? (float)(telemetryTicks * msPerTick / telemetries) : 0f, "F2"), F(captures / elapsed, "F1"),
            F(captures > 0 ? (float)(captureTicks * msPerTick / captures) : 0f, "F2"), F(Time.timeScale, "F2"),
            Application.isFocused ? "1" : "0");
        try { File.AppendAllText(Path.Combine(folder, "real_car_diag.csv"), line + "\n"); } catch (IOException) { }

        frames = fixedSteps = captures = telemetries = 0;
        frameTimeMax = 0f;
        fixedLoopTicks = captureTicks = telemetryTicks = 0;
        windowStart = Time.unscaledTime;
    }

    private static string F(float value, string format) { return value.ToString(format, CultureInfo.InvariantCulture); }

    private void WriteInfo()
    {
        infoWritten = true;
        StringBuilder text = new StringBuilder();
        text.AppendLine("Unity " + Application.unityVersion + (Application.isEditor ? " (Editor)" : " (player)"));
        text.AppendLine("graphics: " + SystemInfo.graphicsDeviceName + ", " + SystemInfo.graphicsDeviceType);
        text.AppendLine("processor: " + SystemInfo.processorType + ", " + SystemInfo.processorCount + " threads");
        RenderPipelineAsset pipeline = GraphicsSettings.currentRenderPipeline;
        text.AppendLine("render pipeline: " + (pipeline != null ? pipeline.name : "built-in"));
        text.AppendLine("quality level: " + QualitySettings.names[QualitySettings.GetQualityLevel()] + ", vSyncCount " + QualitySettings.vSyncCount +
                        ", targetFrameRate " + Application.targetFrameRate);
        text.AppendLine("screen (Game view): " + Screen.width + " x " + Screen.height);
        text.AppendLine("physics step " + F(1000f * Time.fixedDeltaTime, "F2") + " ms, at most " + F(1000f * Time.maximumDeltaTime, "F0") + " ms of physics per frame");
        text.AppendLine("real_car.json: " + (RealCarConfig.Active ? "applied" : "not applied") + "  " + RealCarConfig.FilePath);
        if (RealCarConfig.Active) text.AppendLine(JsonUtility.ToJson(RealCarConfig.Settings, true));
        text.AppendLine();
        text.AppendLine("enabled cameras (each one is rendered every frame):");
        foreach (Camera cam in Camera.allCameras)
        {
            RenderTexture target = cam.targetTexture;
            text.AppendLine("  " + cam.name + ": " + cam.pixelWidth + " x " + cam.pixelHeight +
                            (target != null ? "  -> render texture '" + target.name + "' (" + target.graphicsFormat + ")" : "  -> screen") +
                            ", depth " + F(cam.depth, "F0"));
        }
        text.AppendLine();
        text.AppendLine("vehicles:");
        foreach (VehicleController car in FindObjectsOfType<VehicleController>())
        {
            text.AppendLine("  " + car.name + ": DrivingMode " + car.DrivingMode + ", RealCarModel " + car.RealCarModel +
                            ", SteeringLimit " + F(car.SteeringLimit, "F2") + " deg, SteeringRate " + F(car.SteeringRate, "F1") +
                            " deg/s, RealSteeringRate " + F(car.RealSteeringRate, "F1") + " deg/s, RealSteeringDelay " + F(car.RealSteeringDelay, "F3") +
                            " s, RealThrottleDelay " + F(car.RealThrottleDelay, "F3") + " s, MotorTorque " + F(car.MotorTorque, "F2") +
                            ", mass " + F(car.VehicleRigidBody != null ? car.VehicleRigidBody.mass : 0f, "F2") + " kg");
        }
        try { File.WriteAllText(Path.Combine(folder, "real_car_info.txt"), text.ToString()); } catch (IOException) { }
    }
}

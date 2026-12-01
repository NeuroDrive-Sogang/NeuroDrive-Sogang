using System;
using System.IO;
using System.Net.Sockets;
using UnityEngine;

/*
The view from above (BEV) as ground truth: the pictures of the camera that draws into the render texture named
real_car.json "bev_texture". In the F1TENTH scene that is the car's "Rearcam": it is called a rear camera, but it
sits above the car and looks straight down (texture "Vehicle 1 Rear Camera"). Like SimGroundTruth this is only for
making and checking training data: a real car has no such picture.

  live stream          to 127.0.0.1:<bev_port> (real_car.json; 0 = off). For every picture: 4 bytes = its length
                       (big-endian), then the JPG. camera_fps pictures per second, made the same way as the front
                       camera's (FrameGrabber, so only with camera_async).
  Logs/sim_bev.json    written when the camera is found: picture size, how many metres it shows, where the camera
                       is over the car and which way the picture is turned.

Created by RealCarConfig (only when StreamingAssets/real_car.json exists). It only reads the scene.
*/
[Serializable]
public class BevInfo
{
    public string camera, texture;
    public int width, height;                       // pixels
    public bool orthographic;
    public float metres_wide, metres_high;          // floor that the picture shows (orthographic camera), else 0
    public float field_of_view_deg;                 // vertical, for a camera that is not orthographic, else 0
    public float forward_m, left_m, above_axle_m;   // the camera from the middle of the rear axle, in car directions
    public float up_forward, up_left;               // the picture's "up", as car forward / car left parts (1 0 = forward is up)
    public float right_forward, right_left;         // the picture's "right" in the same way (0 -1 = the car's right is right)
}

public class SimBevCamera : MonoBehaviour
{
    private Camera view;
    private TcpClient client;
    private bool connecting = false;
    private float nextConnect = 0f, nextSearch = 0f;
    private byte[] packet = new byte[1 << 18];

    void Update()
    {
        RealCarSettings s = RealCarConfig.Settings;
        if (!RealCarConfig.Active || s.bev_port <= 0 || !s.camera_async) { Disconnect(); return; }
        if (view == null || !view.isActiveAndEnabled) Search(s.bev_texture);
        if (view == null) return;
        Connect(s.bev_port);
        if (client == null || connecting || !client.Connected) return;
        byte[] jpg = FrameGrabber.CaptureFrame(view); // null = no new picture yet
        if (jpg == null) return;
        int length = jpg.Length;
        if (packet.Length < 4 + length) packet = new byte[4 + length + (1 << 16)];
        packet[0] = (byte)(length >> 24); packet[1] = (byte)(length >> 16); packet[2] = (byte)(length >> 8); packet[3] = (byte)length;
        Buffer.BlockCopy(jpg, 0, packet, 4, length);
        try { client.Client.Send(packet, 0, 4 + length, SocketFlags.None); }
        catch (Exception) { Disconnect(); } // the receiver does not take it (it may hold half a picture now): start again
    }

    void OnDestroy() { Disconnect(); }

    private void Search(string textureName)
    {
        view = null;
        if (Time.unscaledTime < nextSearch) return;
        nextSearch = Time.unscaledTime + 1f;
        foreach (Camera candidate in FindObjectsOfType<Camera>())
            if (candidate.targetTexture != null && candidate.targetTexture.name == textureName) { view = candidate; break; }
        if (view != null) WriteInfo(textureName);
    }

    private void Connect(int port)
    {
        if ((client != null && client.Connected) || connecting || Time.unscaledTime < nextConnect) return;
        nextConnect = Time.unscaledTime + 2f;
        Disconnect();
        connecting = true;
        TcpClient fresh = new TcpClient();
        fresh.NoDelay = true;
        fresh.SendBufferSize = 1 << 20; // several pictures: sending does not wait while the receiver reads
        fresh.SendTimeout = 50;         // [ms] a receiver that has stopped reading must not stop the simulator
        client = fresh;
        try
        {
            fresh.BeginConnect("127.0.0.1", port, result =>
            {
                try { fresh.EndConnect(result); } catch (Exception) { }
                connecting = false;
            }, null);
        }
        catch (Exception) { connecting = false; }
    }

    private void Disconnect()
    {
        if (client != null) { try { client.Close(); } catch (Exception) { } }
        client = null;
    }

    private void WriteInfo(string textureName)
    {
        RenderTexture texture = view.targetTexture;
        BevInfo info = new BevInfo { camera = view.name, texture = textureName, width = texture.width, height = texture.height, orthographic = view.orthographic };
        if (view.orthographic)
        {
            info.metres_high = 2f*view.orthographicSize;
            info.metres_wide = info.metres_high*texture.width/texture.height;
        }
        else info.field_of_view_deg = view.fieldOfView;
        VehicleController car = view.GetComponentInParent<VehicleController>();
        if (car == null) car = view.transform.root.GetComponentInChildren<VehicleController>();
        if (car != null && car.VehicleRigidBody != null)
        {
            Transform body = car.VehicleRigidBody.transform;
            Vector3 forward = body.forward, left = -body.right, from = view.transform.position - SimGroundTruth.RearAxleOf(car);
            info.forward_m = Vector3.Dot(from, forward); info.left_m = Vector3.Dot(from, left); info.above_axle_m = from.y;
            info.up_forward = Vector3.Dot(view.transform.up, forward); info.up_left = Vector3.Dot(view.transform.up, left);
            info.right_forward = Vector3.Dot(view.transform.right, forward); info.right_left = Vector3.Dot(view.transform.right, left);
        }
        try
        {
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "sim_bev.json"), JsonUtility.ToJson(info, true));
        }
        catch (IOException) { }
        Debug.Log("real_car.json: BEV pictures come from camera '" + view.name + "' (" + texture.width + " x " + texture.height + ")");
    }
}

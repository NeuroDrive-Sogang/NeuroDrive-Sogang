using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

public static class FrameGrabber
{
    /*
    This script grabs camera frames from its respective `RenderTexture` objects
    and encodes them into JPG format.

    Two ways (StreamingAssets/real_car.json, camera_async):
      false  the original way: the frame waits until the GPU has handed over the image and the JPG is made.
      true   the GPU copies the image in the background and a worker thread makes the JPG; the frame does
             not wait. A finished image is returned once; null means "no new image yet".
             camera_fps images per second are made (the real camera gives 30).
    */
    public static byte[] CaptureFrame(Camera camera)
    {
        bool configured = RealCarConfig.Active;
        int quality = configured ? Mathf.Clamp(RealCarConfig.Settings.camera_jpeg_quality, 1, 100) : 75;
        if (configured && RealCarConfig.Settings.camera_async) return CaptureFrameAsync(camera, quality);

        long start = System.Diagnostics.Stopwatch.GetTimestamp();
        RenderTexture targetTexture = camera.targetTexture;
        RenderTexture.active = targetTexture;
        Texture2D texture2D = new Texture2D(targetTexture.width, targetTexture.height, TextureFormat.RGB24, false);
        texture2D.ReadPixels(new Rect(0, 0, targetTexture.width, targetTexture.height), 0, 0);
        texture2D.Apply();
        byte[] image = texture2D.EncodeToJPG(quality);
        Object.DestroyImmediate(texture2D); // Required to prevent memory leak
        SimDiagnostics.AddCapture(start);
        return image;
    }

    private const int MaxCapturesInFlight = 4;

    private class AsyncSlot
    {
        public readonly object gate = new object();
        public byte[] ready;        // newest finished JPG, taken once
        public int readyNumber;     // which capture `ready` is
        public int started;         // captures started so far
        public int inFlight;        // captures on their way (GPU copy or JPG encoding)
        public float nextStart;     // unscaled time of the next capture (camera_fps)
        public readonly System.Collections.Concurrent.ConcurrentBag<byte[]> buffers = new System.Collections.Concurrent.ConcurrentBag<byte[]>();
    }

    private static readonly Dictionary<Camera, AsyncSlot> asyncSlots = new Dictionary<Camera, AsyncSlot>();

    public static void ResetAsyncCapture()
    {
        asyncSlots.Clear();
    }

    // A capture takes several frames (GPU copy, then JPG encoding on a worker thread), so captures overlap:
    // a new one starts every 1/camera_fps seconds while earlier ones are still on their way.
    private static byte[] CaptureFrameAsync(Camera camera, int quality)
    {
        long start = System.Diagnostics.Stopwatch.GetTimestamp();
        RenderTexture source = camera.targetTexture;
        Camera id = camera;   // the camera itself is the key (GetInstanceID is gone in Unity 6.6)
        AsyncSlot slot;
        if (!asyncSlots.TryGetValue(id, out slot))
        {
            slot = new AsyncSlot();
            asyncSlots[id] = slot;
        }
        float now = Time.unscaledTime;
        if (slot.inFlight < MaxCapturesInFlight && now >= slot.nextStart)
        {
            float period = 1f/Mathf.Max(RealCarConfig.Settings.camera_fps, 1f);
            slot.nextStart = Mathf.Max(slot.nextStart + period, now - period); // steady rate, no burst after a pause
            int number = ++slot.started;
            Interlocked.Increment(ref slot.inFlight);
            uint width = (uint)source.width, height = (uint)source.height;
            AsyncGPUReadback.Request(source, 0, TextureFormat.RGBA32, request =>
            {
                if (request.hasError)
                {
                    Interlocked.Decrement(ref slot.inFlight);
                    return;
                }
                Unity.Collections.NativeArray<byte> gpuPixels = request.GetData<byte>(); // only valid inside this callback
                byte[] pixels;
                if (!slot.buffers.TryTake(out pixels) || pixels.Length != gpuPixels.Length) pixels = new byte[gpuPixels.Length];
                gpuPixels.CopyTo(pixels);
                Task.Run(() =>
                {
                    try
                    {
                        byte[] jpg = ImageConversion.EncodeArrayToJPG(pixels, GraphicsFormat.R8G8B8A8_UNorm, width, height, 0, quality);
                        lock (slot.gate)
                        {
                            if (number > slot.readyNumber) // never hand out an older image after a newer one
                            {
                                slot.ready = jpg;
                                slot.readyNumber = number;
                            }
                        }
                    }
                    catch (System.Exception) { }
                    finally
                    {
                        slot.buffers.Add(pixels);
                        Interlocked.Decrement(ref slot.inFlight);
                    }
                });
            });
        }
        byte[] image;
        lock (slot.gate)
        {
            image = slot.ready;
            slot.ready = null;
        }
        if (image != null) SimDiagnostics.AddCapture(start);
        return image;
    }
}

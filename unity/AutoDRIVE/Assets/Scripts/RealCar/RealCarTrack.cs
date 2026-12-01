using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

/*
Makes the lane track as wide as the real one.

The track of the F1TENTH scene is laid from square tiles whose pattern carries the two lane lines, so the lane
width follows the size of the tiles. real_car.json: track_scale enlarges the named root objects (track_roots)
in the floor plane (X and Z, heights stay) around the place where the car stood when Play started, so the
car is still in the middle of its lane. Objects whose size must not change (cones, traffic light, ...) are
listed in track_keep_size: they move with the track but keep their own size.

track_scale = 1 puts everything back. What was changed is written to Logs/real_car_track.txt.
Values: clean_ws/docs/SIM_REAL_CALIBRATION.md
*/
public static class RealCarTrack
{
    private class Saved
    {
        public Transform transform;
        public Vector3 position, scale;
    }

    private static readonly List<Saved> roots = new List<Saved>();
    private static readonly List<Saved> kept = new List<Saved>();
    private static Vector3 pivot;
    private static bool collected = false;
    private static string applied = "";

    public static void Reset()
    {
        roots.Clear();
        kept.Clear();
        collected = false;
        applied = "";
    }

    // Called once per second by RealCarConfig. Does nothing until the settings change.
    public static void Apply(RealCarSettings s)
    {
        string wanted = s.track_scale.ToString("R", CultureInfo.InvariantCulture) + "|" + s.track_roots + "|" + s.track_keep_size;
        if (wanted == applied) return;
        if (!collected && !Collect(s)) return; // no vehicle yet: try again next second
        float factor = Mathf.Clamp(s.track_scale, 0.2f, 5f);
        foreach (Saved root in roots)
        {
            Vector3 offset = root.position - pivot;
            root.transform.position = pivot + new Vector3(offset.x*factor, offset.y, offset.z*factor);
            root.transform.localScale = new Vector3(root.scale.x*factor, root.scale.y, root.scale.z*factor);
        }
        foreach (Saved item in kept)
            item.transform.localScale = new Vector3(item.scale.x/factor, item.scale.y, item.scale.z/factor);
        Physics.SyncTransforms();
        applied = wanted;
        Report(s, factor);
    }

    // Remember the scene as it was: the roots, the objects that keep their size, and where the car stands.
    private static bool Collect(RealCarSettings s)
    {
        VehicleController car = null;
        foreach (VehicleController candidate in Object.FindObjectsOfType<VehicleController>())
            if (candidate.RealCarModel) { car = candidate; break; }
        if (car == null) return false;
        pivot = car.transform.position;
        string[] prefixes = Split(s.track_keep_size);
        foreach (string name in Split(s.track_roots))
        {
            GameObject found = GameObject.Find(name);
            if (found == null) continue;
            Transform root = found.transform;
            roots.Add(new Saved { transform = root, position = root.position, scale = root.localScale });
            CollectKept(root, prefixes);
        }
        collected = true;
        return true;
    }

    private static void CollectKept(Transform parent, string[] prefixes)
    {
        foreach (Transform child in parent)
        {
            bool keep = false;
            foreach (string prefix in prefixes)   // "Group 1" matches "Group 1" and Unity's copies "Group 1 (2)", nothing else
                if (child.name == prefix || child.name.StartsWith(prefix + " (")) { keep = true; break; }
            if (keep) kept.Add(new Saved { transform = child, position = child.position, scale = child.localScale });
            else CollectKept(child, prefixes); // an object that keeps its size is not searched further
        }
    }

    private static string[] Split(string list)
    {
        List<string> names = new List<string>();
        foreach (string part in (list ?? "").Split(','))
            if (part.Trim().Length > 0) names.Add(part.Trim());
        return names.ToArray();
    }

    private static string F(float value) { return value.ToString("F3", CultureInfo.InvariantCulture); }
    private static string V(Vector3 v) { return "(" + F(v.x) + ", " + F(v.y) + ", " + F(v.z) + ")"; }

    private static void Report(RealCarSettings s, float factor)
    {
        StringBuilder text = new StringBuilder();
        text.AppendLine("track_scale " + F(factor) + " around " + V(pivot) + " (where the car stood at Play)");
        foreach (Saved root in roots)
        {
            text.AppendLine("root '" + root.transform.name + "': position " + V(root.position) + " -> " + V(root.transform.position) +
                            ", scale " + V(root.scale) + " -> " + V(root.transform.localScale) + ", " + root.transform.childCount + " children");
            Dictionary<string, int> kinds = new Dictionary<string, int>();
            foreach (Transform child in root.transform)
            {
                string kind = child.name.Split('(')[0].Trim();
                int n; kinds.TryGetValue(kind, out n); kinds[kind] = n + 1;
            }
            foreach (KeyValuePair<string, int> kind in kinds) text.AppendLine("    " + kind.Value + " x " + kind.Key);
        }
        if (roots.Count == 0) text.AppendLine("no root found for track_roots = '" + s.track_roots + "'");
        text.AppendLine(kept.Count + " objects keep their size (track_keep_size = '" + s.track_keep_size + "'):");
        foreach (Saved item in kept)
            text.AppendLine("    " + item.transform.name + " at " + V(item.transform.position) + ", size " + V(item.transform.lossyScale));
        // Things near the car that are NOT part of the scaled roots: they did not move with the track.
        text.AppendLine("objects with a collider within 12 m of the car that are outside the scaled roots:");
        HashSet<Transform> seen = new HashSet<Transform>();
        foreach (Collider collider in Physics.OverlapSphere(pivot, 12f, ~0, QueryTriggerInteraction.Collide))
        {
            Transform top = collider.transform.root;
            bool scaled = false;
            foreach (Saved root in roots) if (collider.transform.IsChildOf(root.transform)) scaled = true;
            if (scaled || !seen.Add(top)) continue;
            text.AppendLine("    " + top.name + " (collider on '" + collider.name + "' at " + V(collider.bounds.center) + ", size " + V(collider.bounds.size) + ")");
        }
        try
        {
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "real_car_track.txt"), text.ToString());
        }
        catch (IOException) { }
    }
}

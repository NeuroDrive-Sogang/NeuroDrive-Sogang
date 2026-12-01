using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.HighDefinition;

/*
How the track looks to the camera: the grey of the road and the brightness of the picture.

Why: the road of the F1TENTH scene is nearly black in the camera picture (7 of 255, lane lines 183), the mats of the real
track are grey (118-145, lines 250). Models taught on the black road lose their steering on a grey one
(clean_ws/docs/JETSON_PORTING.md, section 15).

real_car.json:
  road_grey     negative = the road as the scene has it. 0-255 = the grey that the dark surface of the track tiles gets
                in their picture (texture); the lane lines stay white. The tiles' pictures have the surface at about 44,
                so 44 changes nothing.
  road_color    "r g b" (0-255 each) = the dark surface gets this colour instead of a grey (road_grey is then not
                looked at). "" = road_grey decides. For floors that are not a neutral grey (bluish, brownish mats).
  exposure_ev   the whole camera picture this many EV brighter (+) or darker (-). 0 = as the scene.
                (It takes the place of the exposure compensation of the scene's volumes, which is 0 in this scene.)
                With the scene's automatic exposure this also brightens dark places: on 2026-12-01 the floor inside the
                tunnel came out at 208 of 255 with +3 EV, brighter than the lane outside, the lines gone.
  exposure_fixed_ev      above -99 = no automatic exposure: every camera is exposed for this EV100 (a higher number is a
                darker picture). What is in the shade (the tunnel) then stays dark. -100 = as the scene.
  exposure_limit_min_ev, exposure_limit_max_ev   with min <= max: the automatic exposure stays, but only between these
                two EV100 (min = how far it may brighten a dark view). min above max = as the scene.

Which objects: the tiles of the track roots (track_roots), i.e. their children named Straight..., curve..., StopLine...
(the same rule as the map of SimGroundTruth.cs). Nothing of the project is changed: the tiles get copies of their
materials with a changed copy of the picture while it plays, and get their own materials back with road_grey < 0.
What the camera then shows depends on the scene's light and its automatic exposure: measure it
(clean_ws/tools/teach/look_measure.py). What was done is written to Logs/real_car_look.txt.
*/
public static class RealCarLook
{
    private static readonly Dictionary<Renderer, Material[]> scene = new Dictionary<Renderer, Material[]>(); // the tiles' own materials
    private static readonly Dictionary<Material, Material> copies = new Dictionary<Material, Material>();   // scene material -> its copy
    private static readonly Dictionary<Texture, Color32[]> sources = new Dictionary<Texture, Color32[]>();  // picture of a tile as it is
    private static readonly Dictionary<Texture, Vector2Int> sizes = new Dictionary<Texture, Vector2Int>();
    private static readonly Dictionary<Texture, int> darks = new Dictionary<Texture, int>();                // grey of its road surface
    private static readonly Dictionary<Texture, Texture2D> changed = new Dictionary<Texture, Texture2D>();  // picture with the lifted road
    private static readonly Dictionary<Material, Color> plain = new Dictionary<Material, Color>();          // copy of a tile material without a picture -> its own colour
    private static readonly List<string> notes = new List<string>();
    private static Volume volume;
    private static VolumeProfile profile;
    private static Exposure exposure;
    private static bool collected = false;
    private static string applied = "";

    // The scene was loaded again (or Play started): the tiles are new objects, what was made for the old ones goes.
    public static void Reset()
    {
        foreach (Material copy in copies.Values) if (copy != null) Object.Destroy(copy);
        foreach (Texture2D picture in changed.Values) if (picture != null) Object.Destroy(picture);
        if (volume != null) Object.Destroy(volume.gameObject);
        if (profile != null) Object.Destroy(profile);
        scene.Clear(); copies.Clear(); sources.Clear(); sizes.Clear(); darks.Clear(); changed.Clear(); plain.Clear(); notes.Clear();
        volume = null; profile = null; exposure = null;
        collected = false;
        applied = "";
    }

    // Called once per second by RealCarConfig. Does nothing until the settings change.
    public static void Apply(RealCarSettings s)
    {
        CultureInfo inv = CultureInfo.InvariantCulture;
        string wanted = s.road_grey.ToString("R", inv) + "|" + (s.road_color ?? "") + "|" + s.exposure_ev.ToString("R", inv) + "|" +
                        s.exposure_fixed_ev.ToString("R", inv) + "|" + s.exposure_limit_min_ev.ToString("R", inv) + "|" +
                        s.exposure_limit_max_ev.ToString("R", inv) + "|" + s.track_roots;
        if (wanted == applied) return;
        Color32 colour;
        bool road = RoadColour(s, out colour);
        // nothing asked for and nothing of ours in place: touch nothing. (An exposure volume left from the settings before
        // must be switched off below: until 2026-12-01 a fixed exposure stayed until Play was restarted.)
        if (!road && !collected && !ExposureAsked(s) && volume == null) { applied = wanted; return; }
        if (road && !collected && !Collect(s)) return; // the track is not there yet: try again next second
        if (collected) Road(road, colour, !string.IsNullOrWhiteSpace(s.road_color));
        Brightness(s);
        applied = wanted;
        Report(s);
    }

    // The colour the dark surface of the tiles is to get: road_color "r g b" if it can be read, else the grey road_grey.
    private static bool RoadColour(RealCarSettings s, out Color32 colour)
    {
        colour = new Color32(0, 0, 0, 255);
        string[] parts = (s.road_color ?? "").Split(new char[] { ' ', ',' }, System.StringSplitOptions.RemoveEmptyEntries);
        float r, g, b;
        if (parts.Length == 3 && float.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out r) &&
            float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out g) &&
            float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out b))
        {
            colour = new Color32((byte)Mathf.Clamp(Mathf.RoundToInt(r), 0, 255), (byte)Mathf.Clamp(Mathf.RoundToInt(g), 0, 255), (byte)Mathf.Clamp(Mathf.RoundToInt(b), 0, 255), 255);
            return true;
        }
        if (s.road_grey < 0f) return false;
        byte grey = (byte)Mathf.Clamp(Mathf.RoundToInt(s.road_grey), 0, 255);
        colour = new Color32(grey, grey, grey, 255);
        return true;
    }

    private static bool ExposureAsked(RealCarSettings s)
    {
        return !Mathf.Approximately(s.exposure_ev, 0f) || s.exposure_fixed_ev > -99f || s.exposure_limit_min_ev <= s.exposure_limit_max_ev;
    }

    // The tiles of the track and the materials the scene gave them.
    private static bool Collect(RealCarSettings s)
    {
        bool anyName = false, anyRoot = false;
        foreach (string part in (s.track_roots ?? "").Split(','))
        {
            if (part.Trim().Length == 0) continue;
            anyName = true;
            GameObject root = GameObject.Find(part.Trim());
            if (root == null) continue;
            anyRoot = true;
            // every lane tile below the root, at any depth: the track's own (straight below the root, or in a group
            // like "Line") and the practice lanes that stand among the cones
            foreach (Transform tile in root.GetComponentsInChildren<Transform>(true))
            {
                if (tile == root.transform) continue;
                string lower = tile.name.ToLowerInvariant();
                if (!(lower.StartsWith("straight") || lower.StartsWith("curve") || lower.StartsWith("stopline"))) continue;
                foreach (MeshRenderer renderer in tile.GetComponentsInChildren<MeshRenderer>(true))
                    if (!scene.ContainsKey(renderer)) scene[renderer] = renderer.sharedMaterials;
            }
        }
        if (anyName && !anyRoot) return false; // named but not found (yet)
        collected = true;                      // no track named: there are no tiles, only the brightness can be set
        return true;
    }

    // on = false: every tile gets the material of the scene back. Otherwise: copies whose picture has the road in that colour.
    // exact: the colour was given as road_color (a plain tile then gets exactly it; with a grey it keeps its own tint).
    private static void Road(bool on, Color32 colour, bool exact)
    {
        notes.Clear();
        foreach (KeyValuePair<Renderer, Material[]> tile in scene)
        {
            if (tile.Key == null) continue;
            if (!on) { tile.Key.sharedMaterials = tile.Value; continue; }
            Material[] now = new Material[tile.Value.Length];
            for (int i = 0; i < now.Length; i++) now[i] = Copy(tile.Value[i]);
            tile.Key.sharedMaterials = now;
        }
        if (!on) return;
        string name = colour.r + " " + colour.g + " " + colour.b;
        foreach (KeyValuePair<Material, Color> surface in plain)
        {
            if (surface.Key == null) continue;
            float most = Mathf.Max(surface.Value.r, surface.Value.g, surface.Value.b);
            Color now;
            if (exact || most <= 0.001f) now = new Color(colour.r/255f, colour.g/255f, colour.b/255f, surface.Value.a);
            else
            {
                // its brightest colour part becomes the grey, the others keep their share of it (the tint stays)
                float factor = (colour.g/255f)/most;
                now = new Color(Mathf.Min(surface.Value.r*factor, 1f), Mathf.Min(surface.Value.g*factor, 1f), Mathf.Min(surface.Value.b*factor, 1f), surface.Value.a);
            }
            if (surface.Key.HasProperty("_BaseColor")) surface.Key.SetColor("_BaseColor", now);
            if (surface.Key.HasProperty("_Color")) surface.Key.SetColor("_Color", now);
            notes.Add("plain surface '" + surface.Key.name + "': colour " + Mathf.RoundToInt(most*255f) + " -> " + name);
        }
        foreach (KeyValuePair<Texture, Color32[]> source in sources)
        {
            int dark = darks[source.Key];
            Color32[] from = source.Value;
            Color32[] to = new Color32[from.Length];
            // dark -> the colour, 255 -> 255, straight in between; darker than the road counts as the road
            byte[] red = new byte[256], green = new byte[256], blue = new byte[256];
            for (int v = 0; v < 256; v++)
            {
                float share = (Mathf.Max(v, dark) - dark)/(255f - dark);
                red[v] = (byte)Mathf.Clamp(Mathf.RoundToInt(colour.r + share*(255f - colour.r)), 0, 255);
                green[v] = (byte)Mathf.Clamp(Mathf.RoundToInt(colour.g + share*(255f - colour.g)), 0, 255);
                blue[v] = (byte)Mathf.Clamp(Mathf.RoundToInt(colour.b + share*(255f - colour.b)), 0, 255);
            }
            for (int i = 0; i < from.Length; i++)
                to[i] = new Color32(red[from[i].r], green[from[i].g], blue[from[i].b], from[i].a);
            Texture2D picture = changed[source.Key];
            picture.SetPixels32(to);
            picture.Apply(true, false);
            notes.Add("picture '" + source.Key.name + "' " + sizes[source.Key].x + "x" + sizes[source.Key].y + ": road surface " + dark + " -> " + name);
        }
    }

    // The copy of a scene material that carries the changed picture (made once; a material without a picture stays itself).
    private static Material Copy(Material material)
    {
        if (material == null) return null;
        Material copy;
        if (copies.TryGetValue(material, out copy)) return copy != null ? copy : material;
        string property = material.HasProperty("_BaseColorMap") ? "_BaseColorMap" : (material.HasProperty("_MainTex") ? "_MainTex" : null);
        Texture source = property != null ? material.GetTexture(property) : null;
        if (source == null)
        {
            // a tile without a picture: a plain surface in the colour of the road (lines of its own it has none)
            string colour = material.HasProperty("_BaseColor") ? "_BaseColor" : (material.HasProperty("_Color") ? "_Color" : null);
            Color own = colour != null ? material.GetColor(colour) : Color.white;
            if (colour == null || Mathf.Max(own.r, own.g, own.b) > 200f/255f) { copies[material] = null; return material; }
            copy = new Material(material);
            copy.name = material.name + " (road_grey)";
            plain[copy] = own;
            copies[material] = copy;
            return copy;
        }
        if (!Read(source)) { copies[material] = null; return material; }
        copy = new Material(material);
        copy.name = material.name + " (road_grey)";
        copy.SetTexture(property, changed[source]);
        if (property != "_MainTex" && copy.HasProperty("_MainTex")) copy.SetTexture("_MainTex", changed[source]);
        copies[material] = copy;
        return copy;
    }

    // The pixels of a tile's picture, the grey of its road surface (the most frequent one), and an empty picture to write into.
    private static bool Read(Texture source)
    {
        if (sources.ContainsKey(source)) return true;
        Texture2D readable = null;
#if UNITY_EDITOR
        // the file itself: exactly its colours, whatever the import made of them
        string path = UnityEditor.AssetDatabase.GetAssetPath(source);
        string extension = string.IsNullOrEmpty(path) ? "" : Path.GetExtension(path).ToLowerInvariant();
        if ((extension == ".png" || extension == ".jpg" || extension == ".jpeg") && File.Exists(Path.GetFullPath(path)))
        {
            readable = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            if (!readable.LoadImage(File.ReadAllBytes(Path.GetFullPath(path)))) { Object.Destroy(readable); readable = null; }
        }
#endif
        if (readable == null)
        {
            // through the graphics card (a built player, or a picture that is no PNG/JPG)
            RenderTexture target = RenderTexture.GetTemporary(source.width, source.height, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            RenderTexture before = RenderTexture.active;
            Graphics.Blit(source, target);
            RenderTexture.active = target;
            readable = new Texture2D(source.width, source.height, TextureFormat.RGBA32, false);
            readable.ReadPixels(new Rect(0, 0, source.width, source.height), 0, 0);
            readable.Apply(false, false);
            RenderTexture.active = before;
            RenderTexture.ReleaseTemporary(target);
        }
        Color32[] pixels = readable.GetPixels32();
        Vector2Int size = new Vector2Int(readable.width, readable.height);
        Object.Destroy(readable);
        if (pixels == null || pixels.Length == 0) return false;
        int[] count = new int[256];
        for (int i = 0; i < pixels.Length; i += 7) count[pixels[i].g]++;
        int dark = 0;
        for (int v = 1; v < 256; v++) if (count[v] > count[dark]) dark = v;
        if (dark > 200) return false; // mostly white: not a road with lines on it
        Texture2D picture = new Texture2D(size.x, size.y, TextureFormat.RGBA32, true);
        picture.name = source.name + " (road_grey)";
        picture.wrapMode = source.wrapMode;
        picture.filterMode = source.filterMode;
        picture.anisoLevel = source.anisoLevel;
        sources[source] = pixels;
        sizes[source] = size;
        darks[source] = dark;
        changed[source] = picture;
        return true;
    }

    // A global volume above the scene's that sets only what was asked of the exposure: the compensation, a fixed
    // exposure in place of the automatic one, or the range the automatic one may move in.
    private static void Brightness(RealCarSettings s)
    {
        if (!ExposureAsked(s))
        {
            if (volume != null) volume.enabled = false;
            return;
        }
        if (volume == null)
        {
            GameObject host = new GameObject("RealCarLook exposure (real_car.json)");
            volume = host.AddComponent<Volume>();
            volume.isGlobal = true;
            volume.priority = 1000f;
            profile = ScriptableObject.CreateInstance<VolumeProfile>();
            exposure = profile.Add<Exposure>(false);
            volume.sharedProfile = profile;
        }
        exposure.active = true;
        bool compensate = !Mathf.Approximately(s.exposure_ev, 0f);
        exposure.compensation.overrideState = compensate;
        exposure.compensation.value = compensate ? Mathf.Clamp(s.exposure_ev, -8f, 8f) : 0f;
        bool fix = s.exposure_fixed_ev > -99f;
        exposure.mode.overrideState = fix;
        if (fix) exposure.mode.value = ExposureMode.Fixed;
        exposure.fixedExposure.overrideState = fix;
        if (fix) exposure.fixedExposure.value = Mathf.Clamp(s.exposure_fixed_ev, -20f, 30f);
        bool limit = s.exposure_limit_min_ev <= s.exposure_limit_max_ev;
        exposure.limitMin.overrideState = limit;
        exposure.limitMax.overrideState = limit;
        if (limit)
        {
            exposure.limitMin.value = s.exposure_limit_min_ev;
            exposure.limitMax.value = s.exposure_limit_max_ev;
        }
        volume.enabled = true;
    }

    private static void Report(RealCarSettings s)
    {
        StringBuilder text = new StringBuilder();
        Color32 colour;
        bool road = RoadColour(s, out colour);
        text.AppendLine("road_grey " + s.road_grey.ToString("R", CultureInfo.InvariantCulture) + ", road_color '" + (s.road_color ?? "") + "'" +
                        (road ? " -> the road surface is " + colour.r + " " + colour.g + " " + colour.b : " (the road as the scene has it)"));
        text.AppendLine("exposure_ev " + s.exposure_ev.ToString("R", CultureInfo.InvariantCulture) +
                        ", exposure_fixed_ev " + s.exposure_fixed_ev.ToString("R", CultureInfo.InvariantCulture) + (s.exposure_fixed_ev > -99f ? " (fixed, no automatic exposure)" : " (not fixed)") +
                        ", exposure_limit_min_ev / max " + s.exposure_limit_min_ev.ToString("R", CultureInfo.InvariantCulture) + " / " + s.exposure_limit_max_ev.ToString("R", CultureInfo.InvariantCulture) +
                        (s.exposure_limit_min_ev <= s.exposure_limit_max_ev ? " (the automatic exposure stays between them)" : " (no limits set)"));
        text.AppendLine(scene.Count + " tile renderers under track_roots = '" + s.track_roots + "'");
        Dictionary<string, int> used = new Dictionary<string, int>();
        foreach (KeyValuePair<Renderer, Material[]> tile in scene)
            foreach (Material material in tile.Value)
            {
                string name = material == null ? "(none)" : material.name;
                int n; used.TryGetValue(name, out n); used[name] = n + 1;
            }
        foreach (KeyValuePair<string, int> material in used) text.AppendLine("    " + material.Value + " x material " + material.Key);
        foreach (string note in notes) text.AppendLine(note);
        foreach (KeyValuePair<Material, Material> copy in copies)
            if (copy.Value == null && copy.Key != null) text.AppendLine("material '" + copy.Key.name + "' was left as it is (neither a picture of a road nor a dark colour)");
        try
        {
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Logs"));
            Directory.CreateDirectory(folder);
            File.WriteAllText(Path.Combine(folder, "real_car_look.txt"), text.ToString());
        }
        catch (IOException) { }
        Debug.Log("real_car.json: road_grey " + s.road_grey + ", road_color '" + (s.road_color ?? "") + "', exposure_ev " + s.exposure_ev +
                  ", exposure_fixed_ev " + s.exposure_fixed_ev + " applied (Logs/real_car_look.txt)");
    }
}

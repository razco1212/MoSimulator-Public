#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.LowLevel;
using UnityEngine.Rendering;

/// <summary>Editor-only helper for recording the Cypher reveal reel. Not part of the mod.</summary>
public static class ReelRunner
{
    public static readonly HashSet<Key> Keys = new HashSet<Key>();
    public static Camera Cam;
    public static int Frame;          // frames since Begin (warmup included)
    public static int Warmup;
    public static int Frames;
    public static bool Running;
    public static string Status = "idle";
    public static int Fps = 60;

    static Action<int> _perFrame;
    static Action<int, Camera> _camFn;
    static RenderTexture _rt;
    static Texture2D _tex;
    static FileStream _out;
    static int _written;
    static string _shot;

    public static void Begin(string shot, int warmup, int frames, Action<int> perFrame, Action<int, Camera> camFn,
        int width = 1080, int height = 1920)
    {
        Stop();
        _shot = shot; Warmup = warmup; Frames = frames; _perFrame = perFrame; _camFn = camFn;
        Frame = 0; _written = 0; Keys.Clear();

        InputSystem.settings.editorInputBehaviorInPlayMode = InputSettings.EditorInputBehaviorInPlayMode.AllDeviceInputAlwaysGoesToGameView;
        InputSystem.settings.backgroundBehavior = InputSettings.BackgroundBehavior.IgnoreFocus;
        Application.runInBackground = true;

        var main = Camera.main;
        var go = new GameObject("ReelCam");
        Cam = go.AddComponent<Camera>();
        if (main != null)
        {
            Cam.CopyFrom(main);
            var srcData = main.GetComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>();
            var data = go.GetComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>() ??
                       go.AddComponent<UnityEngine.Rendering.Universal.UniversalAdditionalCameraData>();
            if (srcData != null)
            {
                data.renderPostProcessing = true;
                data.antialiasing = UnityEngine.Rendering.Universal.AntialiasingMode.SubpixelMorphologicalAntiAliasing;
                data.antialiasingQuality = UnityEngine.Rendering.Universal.AntialiasingQuality.High;
                data.volumeLayerMask = srcData.volumeLayerMask;
                data.volumeTrigger = go.transform;
            }
        }
        Cam.depth = -50;
        _rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32) { antiAliasing = 4 };
        Cam.targetTexture = _rt;
        Cam.aspect = (float)width / height;
        _tex = new Texture2D(width, height, TextureFormat.RGB24, false);

        var dir = System.IO.Path.Combine(System.IO.Path.GetDirectoryName(Application.dataPath), "..", "reel");
        Directory.CreateDirectory(dir);
        _out = new FileStream(System.IO.Path.Combine(dir, shot + ".frames"), FileMode.Create);

        Time.captureFramerate = Fps;
        InputSystem.onBeforeUpdate += OnBeforeInput;
        RenderPipelineManager.beginCameraRendering += OnBeginCam;
        RenderPipelineManager.endCameraRendering += OnEndCam;
        Running = true;
        Status = "running " + shot;
    }

    static void OnBeforeInput()
    {
        if (!Running || InputState.currentUpdateType != InputUpdateType.Dynamic) return;
        try { _perFrame?.Invoke(Frame); } catch (Exception e) { Debug.LogException(e); }
        var kb = Keyboard.current;
        if (kb != null)
        {
            var arr = new Key[Keys.Count]; Keys.CopyTo(arr);
            InputSystem.QueueStateEvent(kb, new KeyboardState(arr));
        }
    }

    static void OnBeginCam(ScriptableRenderContext ctx, Camera cam)
    {
        if (!Running || cam != Cam) return;
        try { _camFn?.Invoke(Frame, Cam); } catch (Exception e) { Debug.LogException(e); }
    }

    static void OnEndCam(ScriptableRenderContext ctx, Camera cam)
    {
        if (!Running || cam != Cam) return;
        int f = Frame;
        Frame++;
        if (f < Warmup) return;
        var prev = RenderTexture.active;
        RenderTexture.active = _rt;
        _tex.ReadPixels(new Rect(0, 0, _rt.width, _rt.height), 0, 0, false);
        RenderTexture.active = prev;
        var jpg = _tex.EncodeToJPG(92);
        var len = BitConverter.GetBytes(jpg.Length);
        _out.Write(len, 0, 4);
        _out.Write(jpg, 0, jpg.Length);
        _written++;
        if (_written >= Frames) EditorApplication.delayCall += Stop;
    }

    public static void Stop()
    {
        if (!Running && Cam == null) return;
        Running = false;
        InputSystem.onBeforeUpdate -= OnBeforeInput;
        RenderPipelineManager.beginCameraRendering -= OnBeginCam;
        RenderPipelineManager.endCameraRendering -= OnEndCam;
        Keys.Clear();
        var kb = Keyboard.current;
        if (kb != null && Application.isPlaying) InputSystem.QueueStateEvent(kb, new KeyboardState());
        Time.captureFramerate = 0;
        if (_out != null) { _out.Flush(); _out.Dispose(); _out = null; }
        if (Cam != null) { Cam.targetTexture = null; UnityEngine.Object.Destroy(Cam.gameObject); Cam = null; }
        if (_rt != null) { _rt.Release(); UnityEngine.Object.Destroy(_rt); _rt = null; }
        Status = "done " + _shot + " frames=" + _written;
        Debug.Log("REEL " + Status);
    }

    /// <summary>Puts the robot at a field pose (yaw in degrees) and stops it.</summary>
    public static void Teleport(GameObject robot, Vector3 pos, float yaw)
    {
        var rb = robot.GetComponent<Rigidbody>();
        var rot = Quaternion.Euler(0f, yaw, 0f);
        robot.transform.SetPositionAndRotation(pos, rot);
        if (rb != null)
        {
            rb.position = pos; rb.rotation = rot;
            rb.velocity = Vector3.zero; rb.angularVelocity = Vector3.zero;
        }
        Physics.SyncTransforms();
    }

    static Vector3 CR(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3, float t)
    {
        float t2 = t * t, t3 = t2 * t;
        return 0.5f * ((2f * p1) + (-p0 + p2) * t + (2f * p0 - 5f * p1 + 4f * p2 - p3) * t2 + (-p0 + 3f * p1 - 3f * p2 + p3) * t3);
    }

    /// <summary>Smooth Catmull-Rom point along keys at u in [0,1] (keys evenly spaced).</summary>
    public static Vector3 Path(Vector3[] k, float u)
    {
        if (k.Length == 1) return k[0];
        u = Mathf.Clamp01(u) * (k.Length - 1);
        int i = Mathf.Min(Mathf.FloorToInt(u), k.Length - 2);
        float t = u - i;
        var p0 = k[Mathf.Max(i - 1, 0)]; var p1 = k[i]; var p2 = k[i + 1]; var p3 = k[Mathf.Min(i + 2, k.Length - 1)];
        return CR(p0, p1, p2, p3, t);
    }

    public static float Lerp(float[] k, float u)
    {
        if (k.Length == 1) return k[0];
        u = Mathf.Clamp01(u) * (k.Length - 1);
        int i = Mathf.Min(Mathf.FloorToInt(u), k.Length - 2);
        return Mathf.Lerp(k[i], k[i + 1], Smooth(u - i));
    }

    /// <summary>Places the camera on a path (positions + look points), with field of view and roll keys.</summary>
    public static void PathCam(Camera cam, float u, Vector3[] pos, Vector3[] look, float[] fov, float[] roll)
    {
        var p = Path(pos, u);
        var l = Path(look, u);
        var dir = l - p;
        if (dir.sqrMagnitude < 1e-6f) dir = cam.transform.forward;
        cam.transform.position = p;
        cam.transform.rotation = Quaternion.LookRotation(dir, Vector3.up) * Quaternion.Euler(0f, 0f, roll != null ? Lerp(roll, u) : 0f);
        cam.fieldOfView = fov != null ? Lerp(fov, u) : 60f;
    }

    public static float Smooth(float t) { t = Mathf.Clamp01(t); return t * t * (3f - 2f * t); }
}
#endif

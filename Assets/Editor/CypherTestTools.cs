using UnityEditor;
using UnityEngine;

/// <summary>Editor-only testing helpers for the cypher2025 mod. Not part of the mod build.</summary>
public static class CypherTestTools
{
    [MenuItem("Tools/Cypher/Clear Reef Algae %#k")]
    private static void ClearReefAlgae()
    {
        if (!EditorApplication.isPlaying)
        {
            Debug.Log("Clear Reef Algae: start a match (Play) first.");
            return;
        }

        int removed = 0;
        foreach (var reefName in new[] { "BlueReef", "RedReef" })
        {
            var reef = GameObject.Find(reefName);
            if (reef == null) continue;
            var center = reef.transform.position;
            foreach (var rb in Object.FindObjectsByType<Rigidbody>(FindObjectsSortMode.None))
            {
                if (!rb.name.StartsWith("Algae")) continue;
                var p = rb.position;
                if (p.y > 0.5f && new Vector2(p.x - center.x, p.z - center.z).magnitude < 1.3f)
                {
                    rb.gameObject.SetActive(false);
                    removed++;
                }
            }
        }

        Debug.Log($"Clear Reef Algae: removed {removed} algae from the reefs.");
    }

    [MenuItem("Tools/Cypher/Play as Blue")]
    private static void PlayBlue() => SetAlliance(MoSimCore.Enums.Alliance.Blue);

    [MenuItem("Tools/Cypher/Play as Red")]
    private static void PlayRed() => SetAlliance(MoSimCore.Enums.Alliance.Red);

    private const string RestartKey = "Cypher.RestartPlay";

    // The game only fills the coral stations of the alliance that is playing when the match starts,
    // so switching alliance restarts the match instead of respawning in place.
    private static void SetAlliance(MoSimCore.Enums.Alliance alliance)
    {
        if (!EditorApplication.isPlaying || GameSystems.Settings.MatchManager.Instance == null)
        {
            Debug.Log("Play as Blue/Red: press Play first, then pick the alliance.");
            return;
        }

        var manager = GameSystems.Settings.MatchManager.Instance;
        manager.GetOrCreatePlayerSettings(0).alliance = alliance;
        manager.SaveSettings();

        Debug.Log($"Restarting the match with Cypher on the {alliance} alliance...");
        SessionState.SetBool(RestartKey, true);
        EditorApplication.isPlaying = false;
    }

    [MenuItem("Tools/Cypher/Toggle Vanity Bumpers")]
    private static void ToggleVanity()
    {
        if (!EditorApplication.isPlaying || GameSystems.Settings.MatchManager.Instance == null)
        {
            Debug.Log("Toggle Vanity Bumpers: press Play first.");
            return;
        }

        var manager = GameSystems.Settings.MatchManager.Instance;
        var settings = manager.GetOrCreatePlayerSettings(0);
        settings.useVanity = !settings.useVanity;
        manager.SaveSettings();

        Debug.Log($"Vanity bumpers {(settings.useVanity ? "ON" : "OFF")} - restarting the match...");
        SessionState.SetBool(RestartKey, true);
        EditorApplication.isPlaying = false;
    }

    [InitializeOnLoadMethod]
    private static void HookRestart()
    {
        EditorApplication.playModeStateChanged -= OnPlayModeChanged;
        EditorApplication.playModeStateChanged += OnPlayModeChanged;
    }

    private static void OnPlayModeChanged(PlayModeStateChange change)
    {
        if (change != PlayModeStateChange.EnteredEditMode || !SessionState.GetBool(RestartKey, false)) return;
        SessionState.SetBool(RestartKey, false);
        EditorApplication.delayCall += () => EditorApplication.isPlaying = true;
    }
}

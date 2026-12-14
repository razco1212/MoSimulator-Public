using Games.Reefscape.Components;
using Games.Reefscape.Enums;
using Games.Reefscape.FieldScripts;
using Games.Reefscape.GamePieceSystem;
using Games.Reefscape.Robots;
using MoSimLib;
using RobotFramework.Components;
using RobotFramework.Controllers.GamePieceSystem;
using RobotFramework.Controllers.PidSystems;
using RobotFramework.Enums;
using RobotFramework.GamePieceSystem;
using System.Collections;
using UnityEngine;

/// <summary>
/// 4661 Cypher (2025): swerve, a pivoting arm with a coral end effector (funnel + compliant wheels)
/// fed from the coral station, and an over-the-bumper algae intake that holds algae and scores in
/// the processor. Arm and intake angles live in the CypherSetpoint assets.
/// </summary>
public class Cypher : ReefscapeCommandRobotBase
{
    [Header("Joints")]
    [SerializeField] private GenericJoint arm;
    [SerializeField] private GenericJoint algaeIntakePivot;

    [Tooltip("The arm never passes through this angle (degrees), so it swings up and over the top instead of through the robot. -120 points down inside the frame.")]
    [SerializeField] private float armNoWrapAngle = -120f;

    [Header("PIDs")]
    [SerializeField] private PidConstants armPid;
    [SerializeField] private PidConstants algaeIntakePid;

    [Header("Coral Setpoints")]
    [SerializeField] private CypherSetpoint stow;
    [SerializeField] private CypherSetpoint intake;
    [SerializeField] private CypherSetpoint l1;
    [SerializeField] private CypherSetpoint l1Place;
    [SerializeField] private CypherSetpoint l2;
    [SerializeField] private CypherSetpoint l3;
    [SerializeField] private CypherSetpoint l4;
    [SerializeField] private CypherSetpoint l4Place;

    [Header("Algae Setpoints")]
    [SerializeField] private CypherSetpoint lowAlgae;
    [SerializeField] private CypherSetpoint highAlgae;
    [SerializeField] private CypherSetpoint bargePrep;
    [SerializeField] private CypherSetpoint bargePlace;

    [Tooltip("Intake angle while picking algae off the floor (algae mode, intake held).")]
    [SerializeField] private float algaeIntakeDeployedAngle = 20f;

    [Header("Rollers (spin only while intaking or scoring)")]
    [SerializeField] private InteractionRoller algaeRoller;
    [SerializeField] private InteractionRoller[] coralRollers;
    [Tooltip("Spin direction per coral roller. The two wheels squeeze the coral from opposite sides, so they turn opposite ways.")]
    [SerializeField] private float[] coralRollerDirections = { -1f, 1f };
    [SerializeField] private float algaeIntakeRpm = 800f;
    [SerializeField] private float algaeOuttakeRpm = -800f;
    [SerializeField] private float coralIntakeRpm = 800f;
    [SerializeField] private float coralOuttakeRpm = 800f;

    [Header("Intakes")]
    [SerializeField] private ReefscapeGamePieceIntake coralIntake;
    [SerializeField] private ReefscapeGamePieceIntake algaeIntake;

    [Header("Game Piece States")]
    [SerializeField] private GamePieceState coralStowState;
    [SerializeField] private GamePieceState algaeStowState;

    [Header("Release forces (in the hold target's axes)")]
    [SerializeField] private Vector3 coralReleaseForce = new Vector3(2.3f, -4.4f, 0f);
    [SerializeField] private Vector3 coralL1ReleaseForce = new Vector3(1.2f, -2.2f, 0f);
    [SerializeField] private Vector3 algaeProcessorForce = new Vector3(0f, 0f, -2f);

    [Header("Auto align (Cypher scores out its side)")]
    [Tooltip("Heading offset in degrees. -90 turns the robot so its scoring side, where the arm reaches, faces the reef.")]
    [SerializeField] private float autoAlignHeadingOffset = -90f;
    [Tooltip("Sideways shift in meters so the end effector, not the robot center, lines up with the pipe.")]
    [SerializeField] private float autoAlignEndEffectorShift = 0.094f;

    private ReefscapeAutoAlign _autoAlign;
    private bool _preloadCaptured;
    private float _stationDropDistance = -1f;
    private Transform[] _myCoralStations;

    [Tooltip("Coral intake only works within this distance (meters) of one of your alliance's coral stations, so it never grabs coral off the reef.")]
    [SerializeField] private float coralStationIntakeRange = 2f;

    [Tooltip("Seconds a just-released piece passes through the robot, so swinging the arm away doesn't drag a scored coral off the reef.")]
    [SerializeField] private float releasedPieceIgnoreTime = 1f;
    private float _armTargetAngle;
    private float _algaeIntakeTargetAngle;
    private bool _placeAlgaeThisPress;

    private RobotGamePieceController<ReefscapeGamePiece, ReefscapeGamePieceData>.GamePieceControllerNode _coralController;
    private RobotGamePieceController<ReefscapeGamePiece, ReefscapeGamePieceData>.GamePieceControllerNode _algaeController;

    protected override void Init()
    {
        base.Init();
        arm.SetPid(armPid);
        algaeIntakePivot.SetPid(algaeIntakePid);

        SetupGamePieceController();
        SetStartupValues();
        SetupStates();

        _autoAlign = GetComponent<ReefscapeAutoAlign>();
        if (_autoAlign != null)
        {
            _autoAlign.enableForwardAlign = true;
            _autoAlign.enableBackwardsAlign = false;
        }

        Scheduler.AddProtectedSystem(UpdateJoints, UpdateAutoAlign, UpdateStationFeed);
        Scheduler.AddLateRecursive(UpdatePids);
    }

    private void SetupGamePieceController()
    {
        var coralGraph = new GamePieceGraph().AddNode(coralStowState, isPreload: true);
        var algaeGraph = new GamePieceGraph().AddNode(algaeStowState);

        _coralController = RobotGamePieceController.GetPieceByName(ReefscapeGamePieceType.Coral.ToString());
        _coralController.gamePieceStates = coralGraph.GetStates();
        _coralController.intakes.Add(coralIntake);

        _algaeController = RobotGamePieceController.GetPieceByName(ReefscapeGamePieceType.Algae.ToString());
        _algaeController.gamePieceStates = algaeGraph.GetStates();
        _algaeController.intakes.Add(algaeIntake);

        RobotGamePieceController.SetPreload(coralStowState);

        CoralPathController.SetGraph(coralGraph, coralStowState);
        AlgaePathController.SetGraph(algaeGraph, algaeStowState);
    }

    private void SetStartupValues()
    {
        _armTargetAngle = 0;
        _algaeIntakeTargetAngle = 0;
        SetAlgaeRoller(0f);
        SetCoralRollers(0f);
        SetSetpoint(stow);
    }

    private void SetSetpoint(CypherSetpoint setpoint)
    {
        if (setpoint == null) return;
        _armTargetAngle = setpoint.armAngle;
        _algaeIntakeTargetAngle = setpoint.algaeIntakeAngle;
    }

    private void UpdatePids()
    {
        arm.UpdatePid(armPid);
        algaeIntakePivot.UpdatePid(algaeIntakePid);
    }

    /// <summary>
    /// MoSim spawns the preload at its hold target but only takes control of a piece when it is moved
    /// there. Cypher's end effector is open at the bottom (that is the coral's exit), so an uncontrolled
    /// preload slides out. Clearing wasMovingTo makes the controller move it to the stow state once.
    /// </summary>
    private void CapturePreload()
    {
        if (_preloadCaptured || _coralController == null) return;
        if (_coralController.currentStateNum == 0 || _coralController.controller == null) return;
        _coralController.movingTo = coralStowState.name.Trim().ToLower();
        _coralController.wasMovingTo = string.Empty;
        _coralController.atTarget = true;
        _preloadCaptured = true;
    }

    /// <summary>
    /// The coral station feeds any robot in the intake state, so holding Shift with a coral already
    /// inside would keep it dropping more. Close the drop range while a piece is held or in algae mode.
    /// </summary>
    private bool NearCoralStation()
    {
        if (_myCoralStations == null)
        {
            var list = new System.Collections.Generic.List<Transform>();
            foreach (var station in FindObjectsByType<CoralStation>(FindObjectsSortMode.None))
                if (station.CommandRobots != null && station.CommandRobots.Contains(this))
                    list.Add(station.transform);
            _myCoralStations = list.ToArray();
        }

        var here = new Vector2(transform.position.x, transform.position.z);
        foreach (var station in _myCoralStations)
        {
            if (station == null) continue;
            var there = new Vector2(station.position.x, station.position.z);
            if (Vector2.Distance(here, there) <= coralStationIntakeRange) return true;
        }
        return false;
    }

    private void UpdateStationFeed()
    {
        var mode = CurrentCoralStationMode;
        if (mode == null || _coralController == null || _algaeController == null) return;
        if (_stationDropDistance < 0f) _stationDropDistance = mode.DropDistance;

        // The coral intake only exists near our coral station, so it can never pull a scored coral off the reef.
        if (coralIntake != null)
            coralIntake.enabled = NearCoralStation() || _coralController.HasPiece();

        mode.DropDistance = WantsCoral() ? _stationDropDistance : 0f;
    }

    // Cypher carries one of each: with an algae stored it still takes a coral from the station,
    // with no need to switch modes (MoSim keeps the robot in algae mode while an algae is held).
    private bool WantsCoral()
    {
        if (_coralController.HasPiece()) return false;
        return CurrentRobotMode == ReefscapeRobotMode.Coral || _algaeController.HasPiece();
    }

    private void UpdateAutoAlign()
    {
        if (_autoAlign == null) return;
        // Placement relative to the pipe lives in the auto-align component's Legacy Offset (pipe-centred,
        // not mirrored between pipes), so every pipe gets the same physical placement. Only the heading is set here.
        _autoAlign.UseLegacyOffsets = true;
        _autoAlign.SetOffset(0f, 0f, autoAlignHeadingOffset);
    }

    private void UpdateJoints()
    {
        CapturePreload();
        arm.SetTargetAngle(_armTargetAngle).withAxis(JointAxis.X).noWrap(armNoWrapAngle);
        algaeIntakePivot.SetTargetAngle(_algaeIntakeTargetAngle).withAxis(JointAxis.X);
    }

    private void SetAlgaeRoller(float rpm)
    {
        if (algaeRoller != null) algaeRoller.SetRpm(rpm);
    }

    private void SetCoralRollers(float rpm)
    {
        if (coralRollers == null) return;
        for (int i = 0; i < coralRollers.Length; i++)
        {
            if (coralRollers[i] == null) continue;
            float dir = coralRollerDirections != null && i < coralRollerDirections.Length ? coralRollerDirections[i] : 1f;
            coralRollers[i].SetRpm(rpm * dir);
        }
    }

    private void StowPieces(bool requestIntake = false)
    {
        AlgaePathController.SendTo(algaeStowState);
        CoralPathController.SendTo(coralStowState);

        bool empty = !_algaeController.HasPiece() && !_coralController.HasPiece();
        // Coral can be taken while an algae is held (one of each), in either mode.
        bool coralFree = WantsCoral();
        bool intakingAlgae = requestIntake && CurrentRobotMode == ReefscapeRobotMode.Algae && empty;
        bool intakingCoral = requestIntake && coralFree && NearCoralStation();
        SetAlgaeRoller(intakingAlgae ? algaeIntakeRpm : 0f);
        SetCoralRollers(intakingCoral ? coralIntakeRpm : 0f);

        if (requestIntake)
        {
            _algaeController.RequestIntake(algaeIntake, CurrentRobotMode == ReefscapeRobotMode.Algae && empty);
            _coralController.RequestIntake(coralIntake, coralFree);
        }
        else
        {
            _algaeController.RequestIntake(algaeIntake, false);
            _coralController.RequestIntake(coralIntake, false);
        }
    }

    private void ReleaseClear(Component piece)
    {
        if (piece != null && releasedPieceIgnoreTime > 0f)
            StartCoroutine(IgnoreRobotCollisions(piece.gameObject, releasedPieceIgnoreTime));
    }

    private IEnumerator IgnoreRobotCollisions(GameObject piece, float seconds)
    {
        var pieceColliders = piece.GetComponentsInChildren<Collider>(true);
        var robotColliders = GetComponentsInChildren<Collider>(true);
        foreach (var a in pieceColliders)
            foreach (var b in robotColliders)
                if (a != null && b != null && !b.isTrigger) Physics.IgnoreCollision(a, b, true);

        yield return new WaitForSeconds(seconds);

        foreach (var a in pieceColliders)
            foreach (var b in robotColliders)
                if (a != null && b != null && !b.isTrigger) Physics.IgnoreCollision(a, b, false);
    }

    // ── Climb button: "we can't climb" ──────────────────────────────
    // Cypher has no climber, so the climb button shows off instead: rainbow bumpers, and "WE CAN'T CLIMB"
    // scrolling all the way around the top of the bumper (the 4661 numbers stay on the sides).
    // The text is a picture drawn in the bumper-number font, wrapped around the bumper as a ribbon.
    // Purely visual - no effect on driving or scoring.
    [Header("Climb button effect")]
    [SerializeField] private float climbFxDuration = 4f;
    [SerializeField] private float rainbowCyclesPerSecond = 0.8f;
    [Tooltip("Material holding the WE CAN'T CLIMB picture (repeats around the bumper).")]
    [SerializeField] private Material tickerMaterial;
    [SerializeField] private Color tickerColor = Color.black;
    [Tooltip("Height of the letters on top of the bumper, in metres.")]
    [SerializeField] private float tickerTextHeight = 0.07f;
    [Tooltip("How fast the text runs around the bumper, in metres per second.")]
    [SerializeField] private float tickerSpeed = 0.35f;

    // Middle of the bumper's top (matches the bumper mesh): a rounded square 0.4175 m from the centre.
    private const float BumperTopHalf = 0.4175f;
    private const float BumperTopCornerRadius = 0.0725f;
    private const float BumperTopY = 0.146f;

    private float _climbFxEnd;
    private bool _climbFxRunning;

    private void StartClimbFx()
    {
        _climbFxEnd = Time.time + climbFxDuration;   // pressing again keeps the show going
        if (!_climbFxRunning) StartCoroutine(ClimbFx());
    }

    // Points along the bumper top (bumper-local), ordered in the direction text reads from outside.
    private static void BuildBumperPath(System.Collections.Generic.List<Vector3> pts,
        System.Collections.Generic.List<Vector3> normals, System.Collections.Generic.List<float> dist)
    {
        float c = BumperTopHalf - BumperTopCornerRadius;
        Vector2[] centres = { new Vector2(c, c), new Vector2(-c, c), new Vector2(-c, -c), new Vector2(c, -c) };
        float[] startDeg = { 0f, 90f, 180f, 270f };
        for (int k = 0; k < 4; k++)
            for (int i = 0; i <= 12; i++)
            {
                float a = (startDeg[k] + 90f * i / 12f) * Mathf.Deg2Rad;
                var n = new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a));
                pts.Add(new Vector3(centres[k].x, BumperTopY, centres[k].y) + n * BumperTopCornerRadius);
                normals.Add(n);
            }

        // Reading direction for someone outside is cross(up, -normal); flip the loop if it runs the other way.
        Vector3 tangent = pts[1] - pts[0];
        Vector3 reading = Vector3.Cross(Vector3.up, -normals[0]);
        if (Vector3.Dot(tangent, reading) < 0f) { pts.Reverse(); normals.Reverse(); }

        pts.Add(pts[0]); normals.Add(normals[0]);
        dist.Clear(); dist.Add(0f);
        for (int i = 1; i < pts.Count; i++) dist.Add(dist[i - 1] + Vector3.Distance(pts[i - 1], pts[i]));
    }

    // A flat ribbon on top of the bumper. U runs along the bumper (a whole number of text copies per lap,
    // so the loop is seamless); V runs across it with the tops of the letters pointing in towards the robot.
    private Mesh BuildTickerRibbon(float textAspect)
    {
        var pts = new System.Collections.Generic.List<Vector3>();
        var normals = new System.Collections.Generic.List<Vector3>();
        var dist = new System.Collections.Generic.List<float>();
        BuildBumperPath(pts, normals, dist);
        float loop = dist[dist.Count - 1];
        float copyLength = Mathf.Max(0.05f, tickerTextHeight * textAspect);
        int copies = Mathf.Max(1, Mathf.RoundToInt(loop / copyLength));

        var verts = new Vector3[pts.Count * 2];
        var uvs = new Vector2[pts.Count * 2];
        for (int i = 0; i < pts.Count; i++)
        {
            float u = dist[i] / loop * copies;
            verts[i * 2] = pts[i] + normals[i] * (tickerTextHeight * 0.5f);      // outer edge = bottom of letters
            verts[i * 2 + 1] = pts[i] - normals[i] * (tickerTextHeight * 0.5f);  // inner edge = top of letters
            uvs[i * 2] = new Vector2(u, 0f);
            uvs[i * 2 + 1] = new Vector2(u, 1f);
        }
        var tris = new System.Collections.Generic.List<int>();
        for (int i = 0; i < pts.Count - 1; i++)
        {
            int o0 = i * 2, i0 = i * 2 + 1, o1 = i * 2 + 2, i1 = i * 2 + 3;
            // Face up.
            if (Vector3.Cross(verts[o1] - verts[o0], verts[i0] - verts[o0]).y > 0f)
            { tris.Add(o0); tris.Add(o1); tris.Add(i0); tris.Add(i0); tris.Add(o1); tris.Add(i1); }
            else
            { tris.Add(o0); tris.Add(i0); tris.Add(o1); tris.Add(i0); tris.Add(i1); tris.Add(o1); }
        }
        var mesh = new Mesh { name = "WeCantClimbRibbon" };
        mesh.vertices = verts;
        mesh.uv = uvs;
        mesh.SetTriangles(tris, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        return mesh;
    }

    private IEnumerator ClimbFx()
    {
        _climbFxRunning = true;

        var bumperTf = transform.Find("Bumpers");
        var bumper = bumperTf != null ? bumperTf.GetComponent<MeshRenderer>() : null;

        // Rainbow bumpers: an instance of the current bumper material, recoloured every frame.
        Material original = bumper != null ? bumper.sharedMaterial : null;
        Material rainbow = original != null ? new Material(original) : null;
        if (rainbow != null) bumper.sharedMaterial = rainbow;

        // The scrolling text ribbon.
        GameObject ribbon = null;
        Material ribbonMat = null;
        Mesh ribbonMesh = null;
        if (tickerMaterial != null)
        {
            ribbonMat = new Material(tickerMaterial);
            var tex = ribbonMat.HasProperty("_BaseMap") ? ribbonMat.GetTexture("_BaseMap") : ribbonMat.mainTexture;
            float aspect = tex != null && tex.height > 0 ? (float)tex.width / tex.height : 10f;
            ribbonMesh = BuildTickerRibbon(aspect);
            ribbon = new GameObject("WeCantClimbTicker");
            ribbon.transform.SetParent(bumperTf != null ? bumperTf : transform, false);
            ribbon.layer = gameObject.layer;
            ribbon.AddComponent<MeshFilter>().sharedMesh = ribbonMesh;
            var mr = ribbon.AddComponent<MeshRenderer>();
            mr.sharedMaterial = ribbonMat;
            mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            if (ribbonMat.HasProperty("_BaseColor")) ribbonMat.SetColor("_BaseColor", tickerColor);
            ribbonMat.color = tickerColor;
        }
        float copyLength = Mathf.Max(0.05f, tickerTextHeight *
            (ribbonMat != null && ribbonMat.mainTexture != null && ribbonMat.mainTexture.height > 0
                ? (float)ribbonMat.mainTexture.width / ribbonMat.mainTexture.height : 10f));

        float start = Time.time;
        while (Time.time < _climbFxEnd)
        {
            float t = Time.time - start;
            Color c = Color.HSVToRGB(Mathf.Repeat(t * rainbowCyclesPerSecond, 1f), 1f, 1f);
            if (rainbow != null)
            {
                rainbow.color = c;
                if (rainbow.HasProperty("_BaseColor")) rainbow.SetColor("_BaseColor", c);
            }

            // Slide the picture along the ribbon so the text scrolls around the bumper like a ticker.
            if (ribbonMat != null)
            {
                var offset = new Vector2(Mathf.Repeat(t * tickerSpeed / copyLength, 1f), 0f);
                if (ribbonMat.HasProperty("_BaseMap")) ribbonMat.SetTextureOffset("_BaseMap", offset);
                else ribbonMat.mainTextureOffset = offset;
            }
            yield return null;
        }

        if (ribbon != null) Destroy(ribbon);
        if (ribbonMesh != null) Destroy(ribbonMesh);
        if (ribbonMat != null) Destroy(ribbonMat);
        if (bumper != null && original != null) bumper.sharedMaterial = original;
        if (rainbow != null) Destroy(rainbow);
        _climbFxRunning = false;
    }

    private void PlacePiece()
    {
        Component releasing = null;
        // One press releases one piece: the choice is made once when the press starts (see PlaceState OnEnter),
        // so after the coral leaves, the algae stays until the next press.
        if (_placeAlgaeThisPress)
        {
            // Processor: push the algae out the front of the intake.
            SetAlgaeRoller(algaeOuttakeRpm);
            releasing = _algaeController.controller;
            if (_algaeController.ReleaseGamePieceWithForce(algaeProcessorForce)) ReleaseClear(releasing);
        }
        else if (WasLastState<L1State>())
        {
            SetCoralRollers(coralOuttakeRpm);
            releasing = _coralController.controller;
            if (_coralController.ReleaseGamePieceWithForce(coralL1ReleaseForce)) ReleaseClear(releasing);
        }
        else
        {
            SetCoralRollers(coralOuttakeRpm);
            releasing = _coralController.controller;
            if (_coralController.ReleaseGamePieceWithForce(coralReleaseForce)) ReleaseClear(releasing);
        }
    }

    private void SetupStates()
    {
        InState<StowState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces());

        InState<IntakeState>()
            .OnMechanisms(() =>
            {
                SetSetpoint(intake);
                // Coral comes from the coral station into the funnel; only algae needs the intake down.
                if (CurrentRobotMode == ReefscapeRobotMode.Algae && !_algaeController.HasPiece())
                    _algaeIntakeTargetAngle = algaeIntakeDeployedAngle;
            })
            .OnGamePiece(() => StowPieces(IntakeAction));

        InState<PlaceState>()
            .OnEnter(() =>
            {
                // With both held: the coral goes first (unless this press came from the barge/Processor button),
                // and the algae waits for the next press.
                bool hasAlgae = _algaeController.HasPiece();
                bool hasCoral = _coralController.HasPiece();
                _placeAlgaeThisPress = hasAlgae && (!hasCoral || WasLastState<BargeState>());
            })
            .OnMechanisms(() =>
            {
                if (WasLastState<BargeState>()) SetSetpoint(bargePlace);
                else if (WasLastState<L1State>()) SetSetpoint(l1Place);
            })
            .OnGamePiece(PlacePiece);

        InState<L1State>()
            .OnMechanisms(() => SetSetpoint(l1))
            .OnGamePiece(() => StowPieces());

        // Cypher scores L1 and L3 only; L2 (like L4) just stays stowed.
        InState<L2State>()
            .OnCheckTransition(() => new StowState(this));

        InState<L3State>()
            .OnMechanisms(() => SetSetpoint(l3))
            .OnGamePiece(() => StowPieces());

        // Cypher scores L1-L3 only: the L4 button just goes back to stow.
        // The barge button counts as L4 while a coral is held; if an algae is stored too,
        // treat it as the Processor (barge) action so the algae can still be scored.
        InState<L4State>()
            .OnCheckTransition(() => _algaeController.HasPiece()
                ? (RobotFramework.IRobotState)new BargeState(this)
                : new StowState(this));

        // Cypher does not take algae off the reef or shoot the barge; these just hold position.
        InState<LowAlgaeState>()
            .OnMechanisms(() => SetSetpoint(lowAlgae))
            .OnGamePiece(() => StowPieces());

        InState<HighAlgaeState>()
            .OnMechanisms(() => SetSetpoint(highAlgae))
            .OnGamePiece(() => StowPieces());

        // MoSim sends L1 to the Processor state whenever an algae is held. If Cypher also holds a coral,
        // L1 should score that coral, so hand over to L1; otherwise just stay stowed.
        InState<ProcessorState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces())
            .OnCheckTransition(() => _coralController.HasPiece()
                ? (RobotFramework.IRobotState)new L1State(this)
                : new StowState(this));

        InState<StackState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces());

        InState<BargeState>()
            .OnMechanisms(() => SetSetpoint(bargePrep))
            .OnGamePiece(() => StowPieces());

        InState<RobotSpecialState>()
            .OnCheckTransition(() => new StowState(this));

        // No climber on Cypher: the climb button shows "we can't climb" with rainbow bumpers.
        InState<ClimbState>()
            .OnEnter(StartClimbFx)
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces())
            .OnCheckTransition(() => new StowState(this));

        InState<ClimbedState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces());
    }
}

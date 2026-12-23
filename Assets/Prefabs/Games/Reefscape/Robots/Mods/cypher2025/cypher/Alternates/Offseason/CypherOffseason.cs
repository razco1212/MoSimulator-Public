using Games.Reefscape.Enums;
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
/// 4661 Shmebulock (2025 offseason): swerve, a single-stage elevator with a pivoting arm on top.
/// Coral comes from the coral station through the funnel into the end effector.
/// L3 and L4 push the coral back out the side it came in; L1 and L2 push it out the other side.
/// The algae buttons sweep the arm up under the algae to knock it off the reef, no algae intake.
/// Deep climb with the arm on the left side. All heights and angles live in the Setpoint assets.
/// </summary>
public class CypherOffseason : ReefscapeCommandRobotBase
{
    [Header("Joints")]
    [SerializeField] private GenericElevator elevator;
    [SerializeField] private GenericJoint arm;
    [SerializeField] private GenericJoint climber;

    [Tooltip("Turn off to let the arm take the shortest way (it will then cross the blocked gap).")]
    [SerializeField] private bool useArmNoWrap = true;
    [Tooltip("Lowest arm angle (degrees). The arm moves from here up to the max without ever crossing the gap between them.")]
    [SerializeField] private float armMinAngle = -20f;
    [Tooltip("Highest arm angle (degrees).")]
    [SerializeField] private float armMaxAngle = 300f;
    [Tooltip("Flips which way positive arm angles turn.")]
    [SerializeField] private bool flipArmDirection = true;

    [Header("PIDs")]
    [SerializeField] private PidConstants armPid;
    [SerializeField] private PidConstants climberPid;

    [Header("Coral Setpoints")]
    [SerializeField] private CypherOffseasonSetpoint stow;
    [SerializeField] private CypherOffseasonSetpoint intake;
    [SerializeField] private CypherOffseasonSetpoint l1;
    [SerializeField] private CypherOffseasonSetpoint l1Place;
    [SerializeField] private CypherOffseasonSetpoint l2;
    [SerializeField] private CypherOffseasonSetpoint l3;
    [SerializeField] private CypherOffseasonSetpoint l4;
    [SerializeField] private CypherOffseasonSetpoint l4Place;

    [Header("Algae Setpoints (height + angle only)")]
    [SerializeField] private CypherOffseasonSetpoint lowAlgae;
    [SerializeField] private CypherOffseasonSetpoint highAlgae;
    [SerializeField] private CypherOffseasonSetpoint bargePrep;
    [SerializeField] private CypherOffseasonSetpoint bargePlace;

    [Header("Climb (degrees)")]
    [SerializeField] private float climberStowAngle = 0f;
    [SerializeField] private float climberDeployAngle = -90f;
    [SerializeField] private float climberClimbedAngle = 10f;

    [Header("Climb cage detection (screen text and wheel hold only, it never attaches anything)")]
    [Tooltip("Area just outside the left bumper where a cage can be.")]
    [SerializeField] private BoxCollider climbGrabTrigger;

    private OverlapBoxBounds _grabBounds;

    [Header("Intakes")]
    [SerializeField] private ReefscapeGamePieceIntake coralIntake;
    [SerializeField] private ReefscapeGamePieceIntake algaeIntake;

    [Header("Game Piece States")]
    [SerializeField] private GamePieceState coralStowState;
    [SerializeField] private GamePieceState algaeStowState;

    [Header("Coral release (in the coral target's axes; +Z = out the far side of the end effector)")]
    [Tooltip("L1 and L2: out the side opposite the funnel.")]
    [SerializeField] private Vector3 coralLowReleaseForce = new Vector3(0f, 0f, 4f);
    [Tooltip("L3 and L4: back out the side the coral came in.")]
    [SerializeField] private Vector3 coralHighReleaseForce = new Vector3(0f, 0f, -5f);

    [Tooltip("Seconds a just-released coral passes through the robot so moving away doesn't drag it off the reef.")]
    [SerializeField] private float releasedPieceIgnoreTime = 1f;

    [Header("Centre of mass (each mechanism has its own; physics combines them)")]
    [Tooltip("Centre of mass of the frame/drivetrain alone (m, robot space). The elevator, arm and climber are separate bodies with their own mass, so the whole robot's balance shifts as they move.")]
    [SerializeField] private Vector3 frameCenterOfMass = new Vector3(0f, 0.08f, 0f);

    [Header("Intake timing")]
    [Tooltip("The intake (and the station drop) only starts once the elevator is within this many inches of the intake height.")]
    [SerializeField] private float intakeElevatorTolerance = 1.0f;
    [Tooltip("...and the arm is within this many degrees of the intake angle.")]
    [SerializeField] private float intakeArmTolerance = 6f;

    private float _stationDropDistance = -1f;
    private float _armRestAngle;
    private Transform _armPivot, _endEffector;

    private Rigidbody _body;
    private Transform _elevatorStage;
    private float _elevatorTarget;
    private float _armTarget;
    private float _climberTarget;
    private bool _lastWasHigh;

    private RobotGamePieceController<ReefscapeGamePiece, ReefscapeGamePieceData>.GamePieceControllerNode _coralController;
    private RobotGamePieceController<ReefscapeGamePiece, ReefscapeGamePieceData>.GamePieceControllerNode _algaeController;

    protected override void Init()
    {
        base.Init();
        IgnoreSelfCollisions();
        _body = GetComponent<Rigidbody>();
        // A jammed game piece must not be able to launch or flip the robot.
        foreach (var rb in GetComponentsInChildren<Rigidbody>(true)) rb.maxDepenetrationVelocity = 0.3f;
        StartCoroutine(LockMassProperties());
        if (disableTilt && _body != null)
            _body.constraints |= RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
        _elevatorStage = transform.Find("Elevator/Stage1");
        if (climbGrabTrigger != null) _grabBounds = new OverlapBoxBounds(climbGrabTrigger);
        _armPivot = transform.Find("Elevator/Stage1/ArmPivotOffset");
        _endEffector = transform.Find("Elevator/Stage1/ArmPivotOffset/Arm/EndEffector");
        _armRestAngle = RawArmAngle();
        if (CurrentCoralStationMode != null) _stationDropDistance = CurrentCoralStationMode.DropDistance;
        if (arm != null) arm.SetPid(armPid);
        if (climber != null) climber.SetPid(climberPid);

        SetupGamePieceController();
        SetStartupValues();
        SetupStates();

        Scheduler.AddProtectedSystem(UpdateJoints);
        Scheduler.AddLateRecursive(UpdatePids);
        Scheduler.AddLateRecursive(MuteIdleDriveAudio);
    }

    /// <summary>
    /// The elevator stage, arm and climber are separate bodies sitting right against the frame,
    /// so their colliders would push on each other. Parts of the same robot never collide.
    /// </summary>
    private void IgnoreSelfCollisions()
    {
        var cols = GetComponentsInChildren<Collider>(true);
        for (int i = 0; i < cols.Length; i++)
        {
            var a = cols[i];
            if (a == null || a.isTrigger || a is WheelCollider) continue;
            for (int j = i + 1; j < cols.Length; j++)
            {
                var b = cols[j];
                if (b == null || b.isTrigger || b is WheelCollider) continue;
                if (a.attachedRigidbody == b.attachedRigidbody) continue;
                Physics.IgnoreCollision(a, b, true);
            }
        }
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
        _elevatorTarget = 0f;
        _armTarget = 0f;
        _climberTarget = climberStowAngle;
        SetSetpoint(stow);
    }

    private void SetSetpoint(CypherOffseasonSetpoint setpoint)
    {
        if (setpoint == null) return;
        _elevatorTarget = setpoint.elevatorHeight;
        _armTarget = setpoint.armAngle;
    }

    private void UpdatePids()
    {
        if (arm != null) arm.UpdatePid(armPid);
        if (climber != null) climber.UpdatePid(climberPid);
    }

    private void UpdateJoints()
    {
        float height = _elevatorTarget, angle = _armTarget;
        AlignOnAlgae();
        HoldArmClearOfReef(ref height, ref angle);
        if (elevator != null) elevator.SetTarget(height);
        if (arm != null)
        {
            // Keep the target inside the arm's travel; the blocked gap is the rest of the circle.
            float target = Mathf.Clamp(angle, armMinAngle, armMaxAngle);
            float gapMiddle = armMaxAngle + (360f - (armMaxAngle - armMinAngle)) * 0.5f;
            var pid = arm.SetTargetAngle(target).withAxis(JointAxis.X);
            if (flipArmDirection) pid = pid.flipDirection();
            if (useArmNoWrap) pid.noWrap(gapMiddle);
        }
        UpdateUnwind();
        if (climber != null && !_winchOn) climber.SetTargetAngle(_climberTarget).withAxis(JointAxis.X);
        UpdateCenterOfMass();
        UpdateStationDrop();
        PassThroughCoralInsideRobot();
    }

    [Header("Reef protection")]
    [Tooltip("With the arm up over the reef, it won't come back down until the robot is this far (m) from the middle of the reef. Otherwise it would sweep through the branches, knock the coral off and tip the robot.")]
    [SerializeField] private float armLowerReefDistance = 1.75f;
    private Transform[] _reefs;
    private bool _armHeld;
    private float _heldHeight, _heldAngle;

    private void HoldArmClearOfReef(ref float height, ref float angle)
    {
        bool comingDown = ArmAngle() > 70f && angle < 70f;
        if (!comingDown || !FacingCloseReef(armLowerReefDistance)) { _armHeld = false; return; }
        if (!_armHeld)
        {
            _armHeld = true;
            _heldAngle = ArmAngle();
            _heldHeight = elevator != null ? elevator.GetElevatorHeight().Value : height;
        }
        height = Mathf.Max(height, _heldHeight);
        angle = _heldAngle;
    }

    [Header("Knocking algae off (x = elevator inches, y = arm degrees)")]
    [SerializeField] private Vector2 lowAlgaeUnder = new Vector2(0f, 60f);
    [SerializeField] private Vector2 lowAlgaeOver = new Vector2(20f, 95f);
    [SerializeField] private Vector2 highAlgaeUnder = new Vector2(0f, 75f);
    [SerializeField] private Vector2 highAlgaeOver = new Vector2(24f, 95f);
    [Tooltip("The sweep starts once the robot is this close (m) to the middle of the reef.")]
    [SerializeField] private float algaeSweepDistance = 1.5f;
    [Tooltip("Seconds the low algae lift takes. Slower rocks the robot less.")]
    [SerializeField] private float lowAlgaeSweepTime = 0.7f;
    [Tooltip("The high algae sits tighter in the branches and needs a quick flick.")]
    [SerializeField] private float highAlgaeSweepTime = 0.05f;
    private bool _algaeSweeping;
    private float _sweepStart;

    /// <summary>Pressing straight on the algae only pushes it deeper into the reef, so the arm waits
    /// under it and sweeps up once the robot is against the reef. Backing away gets it ready again.</summary>
    private void KnockAlgae(Vector2 under, Vector2 over, float seconds)
    {
        _centerOnAlgae = true;
        if (!_algaeSweeping)
        {
            bool ready = Mathf.Abs(ArmAngle() - under.y) < 6f &&
                         (elevator == null || Mathf.Abs(elevator.GetElevatorHeight().Value - under.x) < 1.5f);
            _algaeSweeping = ready && FacingCloseReef(algaeSweepDistance);
            _sweepStart = Time.time;
        }
        else if (!FacingCloseReef(armLowerReefDistance)) _algaeSweeping = false;
        var pose = _algaeSweeping ? Vector2.Lerp(under, over, (Time.time - _sweepStart) / Mathf.Max(seconds, 0.01f)) : under;
        _elevatorTarget = pose.x;
        _armTarget = pose.y;
    }

    private bool _centerOnAlgae;
    private Games.Reefscape.Components.ReefscapeAutoAlign _autoAlign;
    private Games.Reefscape.FieldScripts.AlignNode[] _reefFaces;

    /// <summary>Auto align goes to a branch, but the algae sits between the two branches. While an algae
    /// button is active, shift the target over so either auto align button lines up on the algae.</summary>
    private void AlignOnAlgae()
    {
        if (_autoAlign == null) _autoAlign = GetComponent<Games.Reefscape.Components.ReefscapeAutoAlign>();
        if (_autoAlign == null) return;
        if (!_centerOnAlgae) { _autoAlign.ResetOffset(); return; }
        _centerOnAlgae = false;
        if (_reefFaces == null) _reefFaces = FindObjectsOfType<Games.Reefscape.FieldScripts.AlignNode>();
        Games.Reefscape.FieldScripts.AlignNode face = null; float best = float.MaxValue;
        foreach (var f in _reefFaces)
        {
            if (f == null || f.LeftNode == null || f.RightNode == null) continue;
            float d = (f.transform.position - transform.position).sqrMagnitude;
            if (d < best) { best = d; face = f; }
        }
        if (face == null) return;
        var node = (_autoAlign.IsRightFace() ? face.RightNode : face.LeftNode).transform;
        var middle = (face.LeftNode.transform.position + face.RightNode.transform.position) * 0.5f;
        _autoAlign.SetOffset(0f, (Quaternion.Inverse(node.rotation) * (middle - node.position)).x, 0f);
    }

    private bool FacingCloseReef(float distance)
    {
        if (_reefs == null)
        {
            var blue = GameObject.Find("BlueReef"); var red = GameObject.Find("RedReef");
            _reefs = new[] { blue != null ? blue.transform : null, red != null ? red.transform : null };
        }
        foreach (var reef in _reefs)
        {
            if (reef == null) continue;
            var to = reef.position - transform.position; to.y = 0f;
            if (to.magnitude < distance && Vector3.Angle(transform.forward, to) < 75f) return true;
        }
        return false;
    }

    /// <summary>Direction of the end effector from the arm pivot, in degrees (0 = straight down).</summary>
    private float RawArmAngle()
    {
        if (_armPivot == null || _endEffector == null) return 0f;
        var d = transform.InverseTransformPoint(_endEffector.position) - transform.InverseTransformPoint(_armPivot.position);
        return Mathf.Atan2(d.z, -d.y) * Mathf.Rad2Deg;
    }

    /// <summary>The arm's real angle in setpoint units.</summary>
    private float ArmAngle()
    {
        float a = Mathf.DeltaAngle(_armRestAngle, RawArmAngle());
        return flipArmDirection ? a : -a;
    }

    /// <summary>True once the elevator and the arm have actually reached the intake pose.</summary>
    private bool IntakeReady()
    {
        if (intake == null) return true;
        bool elevatorOk = true;
        if (elevator != null)
        {
            var h = elevator.GetElevatorHeight();
            elevatorOk = Mathf.Abs(h.Value - intake.elevatorHeight) <= intakeElevatorTolerance;
        }
        bool armOk = Mathf.Abs(Mathf.DeltaAngle(ArmAngle(), intake.armAngle)) <= intakeArmTolerance;
        return elevatorOk && armOk;
    }

    [Tooltip("The station only drops coral when the funnel side points at it within this angle (degrees).")]
    [SerializeField] private float funnelFacingAngle = 60f;
    [Tooltip("Which way the funnel opening points, in robot space (-Z = back of the robot).")]
    [SerializeField] private Vector3 funnelDirection = new Vector3(0f, 0f, -1f);
    private Transform[] _stations;

    /// <summary>True when the funnel side of the robot is pointed at the nearest coral station.</summary>
    private bool FunnelFacesStation()
    {
        if (_stations == null || _stations.Length == 0)
        {
            var found = new System.Collections.Generic.List<Transform>();
            foreach (var mb in FindObjectsOfType<MonoBehaviour>())
                if (mb != null && mb.GetType().Name == "CoralStation") found.Add(mb.transform);
            _stations = found.ToArray();
            if (_stations.Length == 0) return true;
        }
        Transform nearest = null; float best = float.MaxValue;
        foreach (var s in _stations)
        {
            if (s == null) continue;
            float d = (s.position - transform.position).sqrMagnitude;
            if (d < best) { best = d; nearest = s; }
        }
        if (nearest == null) return true;
        var toStation = nearest.position - transform.position; toStation.y = 0f;
        var funnel = transform.TransformDirection(funnelDirection); funnel.y = 0f;
        return Vector3.Angle(funnel, toStation) <= funnelFacingAngle;
    }

    /// <summary>
    /// The station drops coral whenever we're in intake near it. Only let it drop when we have no coral
    /// and the mechanisms are in place; otherwise it would keep throwing coral at us.
    /// </summary>
    [Header("Tilt")]
    [Tooltip("Locks the robot flat (no pitch/roll). Turn off to bring back real tipping physics.")]
    [SerializeField] private bool disableTilt = true;

    private void UpdateStationDrop()
    {
        if (CurrentCoralStationMode == null || _stationDropDistance < 0f) return;
        bool wantCoral = Intaking() && !_coralController.HasPiece() && IntakeReady() && FunnelFacesStation();
        CurrentCoralStationMode.DropDistance = wantCoral ? _stationDropDistance : 0f;
    }

    /// <summary>The cage collider inside the grab trigger, if any.</summary>
    private Collider FindCageInReach()
    {
        if (_grabBounds == null) return null;
        foreach (var c in _grabBounds.OverlapBox())
            if (c != null && c.CompareTag("Cage")) return c;
        return null;
    }

    [Header("Climb check (on screen)")]
    [Tooltip("Shows a small box in the game view: is the robot off the ground, is the cage hooked, and would the climb score 12 right now.")]
    [SerializeField] private bool showClimbStatus = true;

    private Component _driveCtl, _climbScorer;
    private System.Reflection.PropertyInfo _touchingProp, _scoringProp;
    private GUIStyle _climbStyle;

    private void OnGUI()
    {
        if (!showClimbStatus || !Application.isPlaying || !(Climb() || Climbed() || _unwinding)) return;
        if (_driveCtl == null)
            foreach (var c in GetComponents<Component>())
            {
                if (c == null) continue;
                var n = c.GetType().Name;
                if (n == "DriveController") { _driveCtl = c; _touchingProp = c.GetType().GetProperty("IsTouchingGround"); }
                else if (n == "ClimbScorer") { _climbScorer = c; _scoringProp = c.GetType().GetProperty("ScoringTriggered"); }
            }
        bool onGround = _touchingProp != null && (bool)_touchingProp.GetValue(_driveCtl);
        bool cageIn = _scoringProp != null && (bool)_scoringProp.GetValue(_climbScorer);
        bool inHead = CageInHead() != null;
        if (_climbStyle == null)
            _climbStyle = new GUIStyle(GUI.skin.box) { fontSize = 18, alignment = TextAnchor.UpperLeft, richText = true };
        string Line(bool ok, string yes, string no) => ok ? "<color=#4CFF4C>" + yes + "</color>" : "<color=#FF5A5A>" + no + "</color>";
        string text = "Shmebulock climb\n" +
                      (Climbed()
                          ? Line(inHead, "Holding the cage", "Missed the cage")
                          : Line(inHead, "LOCKED IN THE CAGE: press climb to close", "Not locked: push the cage in until the rod catches it")) + "\n" +
                      Line(!onGround, "OFF THE GROUND (floating)", "Touching the ground") + "\n" +
                      (cageIn && !onGround ? "<b><color=#4CFF4C>= 12 pts if it ends like this</color></b>" : "<color=#FFD24C>= park (2 pts) if in barge zone</color>");
        GUI.Box(new Rect(12, 12, 400, 100), text, _climbStyle);
    }

    // ---- The climb: contact only ----
    // Like the real robot: the arm swings out flat beside the left bumper, the driver pushes the arrow
    // between the cage posts (110 mm arrow, 119 mm gap), and the climb button closes the arm. The arrow
    // turns inside the cage until it jams on the posts, tips the cage over the robot, and the chain then
    // carries the robot. Nothing is attached by code: miss the cage and the arm just closes on air.
    private Transform _climberTf, _head;
    private Rigidbody _cageBody;
    private ConfigurableJoint _climberJoint;
    private JointDrive _climberDriveBefore;
    private bool _winchOn;
    private float _winchAngle;

    [Header("Climb motor")]
    [SerializeField] private float winchStiffness = 60000f;
    [SerializeField] private float winchDamping = 2500f;
    [Tooltip("Most torque (Nm) the climb gearbox can give.")]
    [SerializeField] private float winchMaxTorque = 2500f;
    [Tooltip("Degrees per second the climb motor turns the arm while closing.")]
    [SerializeField] private float winchSpeed = 45f;

    /// <summary>The cage the arrow is really inside of (pushed all the way in, with the rod up behind the post), or null.</summary>
    private Rigidbody CageInHead()
    {
        if (_head == null) _head = transform.Find("ClimbPivotOffset/Climber/ClimbCollider_Head");
        var cage = _cageBody;
        if (cage == null)
        {
            var post = FindCageInReach();
            cage = post != null ? post.GetComponentInParent<Rigidbody>() : null;
        }
        if (cage == null || _head == null) return null;
        var down = -cage.transform.up;
        float along = Vector3.Dot(_head.position - cage.position, down);
        if (along < 0.14f || along > 0.74f) return null; // above the top plate or below the bottom plate
        var toCage = cage.position + down * along - _head.position;
        float depth = Vector3.Dot(toCage, _head.forward), side = Vector3.Dot(toCage, _head.up);
        return Mathf.Abs(side) < 0.045f && depth > -0.08f && (_cageBody != null ? depth < 0.03f : depth < -0.005f && RodUp()) ? cage : null;
    }

    private float ClimberAngle()
    {
        if (_climberTf == null) _climberTf = transform.Find("ClimbPivotOffset/Climber");
        var f = _climberTf.localRotation * Vector3.forward;
        return Mathf.Atan2(-f.y, f.z) * Mathf.Rad2Deg;
    }

    /// <summary>Closes the arm with the climb motor. Whatever the arrow is touching decides what happens.</summary>
    private void WinchUp()
    {
        if (!_winchOn)
        {
            _climberTf = transform.Find("ClimbPivotOffset/Climber");
            _climberJoint = _climberTf != null ? _climberTf.GetComponent<ConfigurableJoint>() : null;
            if (_climberJoint == null) return;
            _climberDriveBefore = _climberJoint.angularXDrive;
            _climberJoint.rotationDriveMode = RotationDriveMode.XYAndZ;
            _winchAngle = ClimberAngle();
            _winchOn = true;
            StartCoroutine(Ratchet());
        }
        if (_cageBody == null)
        {
            _cageBody = CageInHead();
            if (_cageBody != null) StiffenChain(true);
        }
        if (_cageBody != null) CoastWheels();
        TurnWinch(climberClimbedAngle);
    }

    private void TurnWinch(float to)
    {
        // The motor can't run far ahead of the arm: if something blocks it, it stalls at its torque limit.
        float real = ClimberAngle();
        _winchAngle = Mathf.MoveTowards(_winchAngle, to, winchSpeed * Time.deltaTime);
        _winchAngle = Mathf.Clamp(_winchAngle, real - 8f, real + 8f);
        HoldWinch();
    }

    // The locking rod (part 25o-11-19): the real robot's one-way catch. It hangs on the bolt between the two
    // yellow spacers, on a real hinge with a spring. The cage post next to the robot pushes it down on the way
    // in, then the spring lifts it behind the post, and the stop bolt keeps it from swinging past, so the cage
    // can't slide off the arrow. It is only pulled down again to let the cage go after the robot is back down.
    private HingeJoint _rod;
    private bool _rodPulled;

    private Quaternion _rodRest;

    /// <summary>Degrees the rod has swung up from its drawn position. HingeJoint.angle is wrong on a moving arm.</summary>
    private float RodAngle()
    {
        if (_rod == null) return 0f;
        var f = Quaternion.Inverse(_rodRest) * (_rod.transform.localRotation * Vector3.forward);
        return Mathf.Atan2(-f.y, f.z) * Mathf.Rad2Deg;
    }

    private bool RodUp() => _rod != null && RodAngle() > _rod.limits.max - 12f;

    private void UpdateRod()
    {
        if (_rod == null)
        {
            var t = transform.Find("ClimbPivotOffset/Climber/ClimbRod");
            if (t != null) _rod = t.GetComponent<HingeJoint>();
            if (_rod == null) return;
            _rodRest = _head != null ? _head.localRotation : t.parent.Find("ClimbCollider_Head").localRotation;
        }
        bool pull = _climberParked || (_unwinding && ClimberAngle() > 115f);
        if (pull == _rodPulled) return;
        _rodPulled = pull;
        var spring = _rod.spring;
        spring.targetPosition = pull ? _rod.limits.min : _rod.limits.max;
        _rod.spring = spring;
    }

    /// <summary>The ratchet: MoSim weakens every motor when the robot is disabled at the end of the match, but
    /// a real climber is held up by a ratchet, so this keeps the arm where it is until the driver opens it.</summary>
    private IEnumerator Ratchet()
    {
        var step = new WaitForFixedUpdate();
        while (_winchOn) { HoldWinch(); yield return step; }
    }

    private void HoldWinch()
    {
        if (!_winchOn || _climberJoint == null) return;
        _climberJoint.targetAngularVelocity = Vector3.zero;
        _climberJoint.angularXDrive = new JointDrive
        {
            positionSpring = winchStiffness,
            positionDamper = winchDamping,
            maximumForce = winchMaxTorque
        };
        // ConfigurableJoint target: inverse of the wanted local rotation (joint built at 0).
        _climberJoint.targetRotation = Quaternion.Inverse(Quaternion.Euler(_winchAngle, 0f, 0f));
    }

    // While the climber pulls, the wheels are in coast: they point at the cage and roll with the robot, so
    // the chain can pull it in underneath instead of fighting braked wheels.
    private Component _drive;
    private System.Reflection.MethodInfo _overrideInput;
    private object _robotPerspective;
    private float _angularDragBefore = -1f;

    private void CoastWheels()
    {
        if (_drive == null)
            foreach (var c in GetComponents<Component>())
                if (c != null && c.GetType().Name == "DriveController")
                {
                    _drive = c;
                    _overrideInput = c.GetType().GetMethod("OverrideInput");
                    if (_overrideInput != null)
                    {
                        var enumType = _overrideInput.GetParameters()[3].ParameterType;
                        _robotPerspective = System.Enum.GetValues(enumType).GetValue(0);
                    }
                }
        if (_overrideInput != null && _body != null)
        {
            var v = Vector3.ClampMagnitude(transform.InverseTransformDirection(_body.velocity) * 0.7f, 0.5f);
            float side = _unwinding ? v.x : Mathf.Min(v.x, -coastCreep);
            _overrideInput.Invoke(_drive, new object[] { v.z, side, _body.angularVelocity.y * Mathf.Rad2Deg * 0.7f, _robotPerspective });
        }
        // The chain lets the robot twist like a real hanging robot; a bit of air/chain friction settles it.
        if (_body != null)
        {
            if (_angularDragBefore < 0f) _angularDragBefore = _body.angularDrag;
            _body.angularDrag = hangingAngularDrag;
        }
    }

    [Tooltip("The wheels creep towards the cage this fast (m/s) while closing, which also points them the right way.")]
    [SerializeField] private float coastCreep = 0.05f;
    [Tooltip("Angular drag on the robot while it hangs, so twisting on the chain settles instead of spinning.")]
    [SerializeField] private float hangingAngularDrag = 4f;

    [Tooltip("Physics solver passes while the chain carries the robot. Too few and the chain stretches like rubber.")]
    [SerializeField] private int chainSolverPasses = 200;

    /// <summary>The field chain is a string of light links; with a 97 kg robot on it PhysX lets the
    /// links pull apart. Joint projection keeps the chain at its real length while we hang.</summary>
    private void StiffenChain(bool on)
    {
        if (_cageBody == null || _cageBody.transform.parent == null) return;
        foreach (var j in _cageBody.transform.parent.GetComponentsInChildren<CharacterJoint>(true))
        {
            j.enableProjection = on;
            j.projectionDistance = 0.005f;
            j.projectionAngle = 5f;
            // The field limits the cage's carabiner to 45 degrees of swing, so a tipped cage jams against it
            // and pries the robot over. A real carabiner swivels freely on the eyebolt.
            if (on && (j.connectedBody == _cageBody || j.gameObject == _cageBody.gameObject))
            {
                var free = j.swing1Limit; free.limit = 175f; j.swing1Limit = free;
                free = j.swing2Limit; free.limit = 175f; j.swing2Limit = free;
            }
        }
        // More solver passes for the chain and the robot while they carry the whole weight.
        foreach (var rb in _cageBody.transform.parent.GetComponentsInChildren<Rigidbody>(true))
            rb.solverIterations = on ? chainSolverPasses : Physics.defaultSolverIterations;
        foreach (var rb in GetComponentsInChildren<Rigidbody>(true))
            rb.solverIterations = on ? chainSolverPasses : Physics.defaultSolverIterations;
    }

    // ---- Getting down (pressing climb a third time) ----
    // The motor turns the arm back out, which lowers the robot onto the carpet. The arrow is then still
    // between the posts, so the driver has to back out of the cage. The arm folds once the cage is out of reach.
    private bool _unwinding, _climberParked;

    private void StartUnwind()
    {
        if (!_winchOn) return;
        // Closed on air: nothing to lower, just fold back in.
        if (_cageBody == null) { ReleaseCage(); _climberTarget = climberStowAngle; return; }
        _unwinding = true;
    }

    private void UpdateUnwind()
    {
        // Climb pressed a third time: still hooked, but no longer in the climbed state.
        if (_winchOn && !_unwinding && !Climbed()) StartUnwind();
        if (_unwinding)
        {
            _climberTarget = climberDeployAngle;
            if (!_winchOn || _climberJoint == null) { _unwinding = false; _climberParked = true; return; }
            if (_cageBody != null) CoastWheels();
            TurnWinch(climberDeployAngle);
            bool atDeploy = Mathf.Abs(Mathf.DeltaAngle(ClimberAngle(), climberDeployAngle)) < 8f;
            if (Mathf.Abs(_winchAngle - climberDeployAngle) < 0.5f && atDeploy)
            {
                ReleaseCage();
                _unwinding = false;
                _climberParked = true;
            }
            return;
        }
        if (_climberParked)
        {
            _climberTarget = climberDeployAngle;
            if (FindCageInReach() == null)
            {
                // Drove clear of the cage: fold the climber away.
                _climberParked = false;
                _climberTarget = climberStowAngle;
            }
        }
    }

    private void ReleaseCage()
    {
        if (_body != null && _angularDragBefore >= 0f) { _body.angularDrag = _angularDragBefore; _angularDragBefore = -1f; }
        if (_winchOn && _climberJoint != null)
        {
            _climberJoint.angularXDrive = _climberDriveBefore;
            _climberJoint.targetRotation = Quaternion.identity;
        }
        _winchOn = false;
        if (_cageBody != null) StiffenChain(false);
        _cageBody = null;
    }

    [Header("Drive sound")]
    [Tooltip("Below this speed (m/s) the swerve is treated as stopped and stays silent.")]
    [SerializeField] private float driveSoundMinSpeed = 0.08f;
    [Tooltip("Below this turn rate (rad/s) the swerve is treated as stopped and stays silent.")]
    [SerializeField] private float driveSoundMinTurn = 0.15f;
    private AudioSource[] _driveAudio;

    /// <summary>
    /// The drive sound plays whenever speed is above exactly zero, so the tiny settling motion every
    /// resting robot has made it tick on and off. Keep it silent until the robot is really moving.
    /// </summary>
    private void MuteIdleDriveAudio()
    {
        PassThroughCoralInsideRobot();
        UpdateRod();
        HoldWinch();
        if (_body == null) return;
        if (_driveAudio == null || _driveAudio.Length == 0) _driveAudio = GetComponents<AudioSource>();
        bool idle = _body.velocity.magnitude < driveSoundMinSpeed && _body.angularVelocity.magnitude < driveSoundMinTurn;
        if (!idle) return;
        foreach (var source in _driveAudio)
            if (source != null) source.volume = 0f;
    }

    private void UpdateCenterOfMass()
    {
        if (_body == null) return;
        _body.centerOfMass = frameCenterOfMass;
    }

    private Collider[] _robotSolids;
    private readonly System.Collections.Generic.HashSet<GameObject> _passThroughPieces = new System.Collections.Generic.HashSet<GameObject>();

    /// <summary>A coral being pulled in or held passes through the robot's own parts, so it can't kick the robot.</summary>
    private readonly System.Collections.Generic.HashSet<GameObject> _fullPassPieces = new System.Collections.Generic.HashSet<GameObject>();

    /// <summary>A coral that reached the end effector (or is held) ignores every robot collider,
    /// including the funnel and bumpers, so it can never shove the robot.</summary>
    /// <summary>The clear funnel rides on its own kinematic body. Coral still slides down it, but a
    /// coral slamming into it can't kick the 97 kg robot (kinematic bodies take no hits).</summary>
    private void IsolateFunnel()
    {
        var funnel = transform.Find("FunnelColliders");
        if (funnel == null) return;
        var rb = funnel.GetComponent<Rigidbody>();
        if (rb == null) rb = funnel.gameObject.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;
        rb.interpolation = RigidbodyInterpolation.None;
        var funnelCols = funnel.GetComponentsInChildren<Collider>(true);
        foreach (var c in GetComponentsInChildren<Collider>(true))
        {
            if (c == null || c.transform.IsChildOf(funnel)) continue;
            foreach (var f in funnelCols) if (f != null) Physics.IgnoreCollision(c, f, true);
        }
    }

    /// <summary>When a coral is grabbed, MoSim moves its ~40 colliders onto the arm. With automatic mass
    /// properties Unity then recomputes the arm's centre of mass and inertia as if the coral were huge,
    /// and the arm jolts the whole robot. Freeze each body's mass properties once they're computed.</summary>
    private IEnumerator LockMassProperties()
    {
        yield return new WaitForFixedUpdate();
        foreach (var rb in GetComponentsInChildren<Rigidbody>(true))
        {
            if (rb == null || rb.isKinematic) continue;
            var com = rb.centerOfMass;
            var inertia = rb.inertiaTensor;
            var inertiaRot = rb.inertiaTensorRotation;
            rb.automaticCenterOfMass = false;
            rb.automaticInertiaTensor = false;
            rb.centerOfMass = com;
            rb.inertiaTensor = inertia;
            rb.inertiaTensorRotation = inertiaRot;
        }
    }

    [Header("Coral inside the robot")]
    [Tooltip("Robot-space box above the bumpers. A coral whose centre is in here (e.g. the human player's\n" +
             "coral spawning inside our tall elevator) passes through the upper robot instead of shoving it.")]
    [SerializeField] private Vector3 upperVolumeCenter = new Vector3(0f, 0.98f, 0f);
    [SerializeField] private Vector3 upperVolumeSize = new Vector3(0.86f, 1.64f, 0.86f);

    private readonly Collider[] _insideHits = new Collider[64];

    private void PassThroughCoralInsideRobot()
    {
        var center = transform.TransformPoint(upperVolumeCenter);
        int n = Physics.OverlapBoxNonAlloc(center, upperVolumeSize * 0.5f, _insideHits, transform.rotation, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var rb = _insideHits[i].attachedRigidbody;
            if (rb == null || rb.isKinematic || !rb.name.StartsWith("Coral") || rb.transform.IsChildOf(transform)) continue;
            if (_passThroughPieces.Contains(rb.gameObject)) continue;
            if (rb.velocity.sqrMagnitude < 0.25f) continue; // only coral flying in, not coral resting on top
            var lp = transform.InverseTransformPoint(rb.worldCenterOfMass);
            var half = upperVolumeSize * 0.5f;
            var d = lp - upperVolumeCenter;
            if (Mathf.Abs(d.x) > half.x || Mathf.Abs(d.y) > half.y || Mathf.Abs(d.z) > half.z) continue;
            PassThroughRobot(rb.gameObject);
        }
    }

    /// <summary>True while a coral is inside the intake zone but not yet in the end effector. A scoring
    /// button pressed in that moment waits at the intake pose (and keeps pulling) until it's in.</summary>
    private bool CoralStillComingIn()
    {
        if (_comingInFrame == Time.frameCount) return _comingIn;
        if (_coralController.HasPiece())
        {
            // Grabbed, but MoSim still slides the coral into place for a moment. Don't lift until it is
            // actually seated in the end effector, or it floats up after the arm.
            _comingInFrame = Time.frameCount;
            _comingIn = false;
            if (_coralTarget == null && _endEffector != null) _coralTarget = _endEffector.Find("CoralTarget");
            var held = _coralController.controller;
            if (held != null && _coralTarget != null)
                _comingIn = (held.transform.position - _coralTarget.position).sqrMagnitude > seatedDistance * seatedDistance;
            return _comingIn;
        }
        if (coralIntake == null) return false;
        _comingInFrame = Time.frameCount;
        _comingIn = false;
        var box = coralIntake.GetComponent<BoxCollider>();
        if (box == null) return false;
        int n = Physics.OverlapBoxNonAlloc(box.bounds.center, box.bounds.extents, _insideHits, box.transform.rotation, ~0, QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var rb = _insideHits[i].attachedRigidbody;
            if (rb != null && rb.name.StartsWith("Coral") && !rb.transform.IsChildOf(transform)) { _comingIn = true; break; }
        }
        return _comingIn;
    }

    private int _comingInFrame = -1;
    private Transform _coralTarget;
    [Tooltip("How close (m) the grabbed coral must be to its spot in the end effector before L1-L4 may lift.")]
    [SerializeField] private float seatedDistance = 0.015f;
    private bool _comingIn;

    private void PassThroughWholeRobot(GameObject piece)
    {
        if (piece == null) return;
        if (_allRobotSolids == null)
        {
            var list = new System.Collections.Generic.List<Collider>();
            foreach (var c in GetComponentsInChildren<Collider>(true))
                if (c != null && !c.isTrigger && !(c is WheelCollider)) list.Add(c);
            _allRobotSolids = list.ToArray();
        }
        // Re-applied every frame while held: grabbing re-parents the coral onto the arm, and Unity can
        // drop ignore pairs when that happens. One frame of the coral inside the funnel = backflip.
        foreach (var a in piece.GetComponentsInChildren<Collider>(true))
            foreach (var b in _allRobotSolids)
                if (a != null && b != null) Physics.IgnoreCollision(a, b, true);
        SoftenPiece(piece);
        _fullPassPieces.Add(piece);
        _passThroughPieces.Add(piece);
    }

    private Collider[] _allRobotSolids;

    /// <summary>A coral stuck inside a robot collider may only push itself out slowly.</summary>
    private static void SoftenPiece(GameObject piece)
    {
        var rb = piece.GetComponent<Rigidbody>();
        if (rb != null) rb.maxDepenetrationVelocity = 0.5f;
    }

    private void PassThroughRobot(GameObject piece)
    {
        if (piece == null || _passThroughPieces.Contains(piece)) return;
        if (_robotSolids == null)
        {
            var list = new System.Collections.Generic.List<Collider>();
            foreach (var c in GetComponentsInChildren<Collider>(true))
                if (c != null && !c.isTrigger && !(c is WheelCollider)) list.Add(c);
            _robotSolids = list.ToArray();
        }
        foreach (var a in piece.GetComponentsInChildren<Collider>(true))
            foreach (var b in _robotSolids)
                if (a != null && b != null && !IsLowCollider(b)) Physics.IgnoreCollision(a, b, true);
        _passThroughPieces.Add(piece);
    }

    /// <summary>Bumpers and the low frame always keep hitting coral, so the robot can't drive onto it.</summary>
    private bool IsLowCollider(Collider c)
    {
        if (c.transform.IsChildOf(transform.Find("Bumpers"))) return true;
        // Only parts that sit entirely low (frame rails) stay solid. A tall part that merely starts
        // low would otherwise swallow a passing coral and shove the robot to get it out.
        return transform.InverseTransformPoint(c.bounds.max).y < 0.16f && !c.transform.IsChildOf(transform.Find("Elevator"));
    }

    private void PassThroughIncomingCoral(bool intaking)
    {
        if (_coralController.HasPiece() && _coralController.controller != null)
            PassThroughRobot(_coralController.controller.gameObject);
        if (!intaking || coralIntake == null) return;
        var box = coralIntake.GetComponent<BoxCollider>();
        if (box == null) return;
        var hits = Physics.OverlapBox(box.bounds.center, box.bounds.extents + Vector3.one * 0.15f, box.transform.rotation, ~0, QueryTriggerInteraction.Collide);
        foreach (var h in hits)
        {
            var rb = h.attachedRigidbody;
            if (rb != null && rb.name.StartsWith("Coral") && !rb.transform.IsChildOf(transform))
                PassThroughRobot(rb.gameObject); // funnel + bumpers stay solid until it's actually held
        }

        // The human player's coral is fast and can hit the light arm/elevator in one physics step,
        // before it ever reaches the intake box. Coral flying at us while intaking passes through early.
        var near = Physics.OverlapSphere(box.bounds.center, 1.6f, ~0, QueryTriggerInteraction.Ignore);
        foreach (var h in near)
        {
            var rb = h.attachedRigidbody;
            if (rb == null || rb.isKinematic || !rb.name.StartsWith("Coral") || rb.transform.IsChildOf(transform)) continue;
            if (rb.velocity.sqrMagnitude < 1f) continue;
            PassThroughRobot(rb.gameObject);
        }
    }

    private void StowPieces(bool requestIntake = false)
    {
        PassThroughIncomingCoral(requestIntake);
        AlgaePathController.SendTo(algaeStowState);
        CoralPathController.SendTo(coralStowState);

        // Shmebulock never holds algae; it only takes coral from the station.
        _algaeController.RequestIntake(algaeIntake, false);
        _coralController.RequestIntake(coralIntake, requestIntake && !_coralController.HasPiece());
    }

    [Header("End effector rollers (visual)")]
    [SerializeField] private float rollerSpinSpeed = 1800f; // degrees per second

    private Transform[] _rollerUpper, _rollerLower;
    private float _ejectUntil = -1f, _ejectDirection = 1f;

    /// <summary>Spins the green compliant wheels: inward while intaking, outward while scoring.</summary>
    private void UpdateRollers()
    {
        if (_rollerUpper == null)
        {
            var up = new System.Collections.Generic.List<Transform>();
            var low = new System.Collections.Generic.List<Transform>();
            foreach (var t in GetComponentsInChildren<Transform>(true))
            {
                if (t.name == "RollerSpinUpper") up.Add(t);
                else if (t.name == "RollerSpinLower") low.Add(t);
            }
            _rollerUpper = up.ToArray();
            _rollerLower = low.ToArray();
        }

        float dir = 0f;
        if (Time.time < _ejectUntil) dir = _ejectDirection;
        else if (Intaking() && !_coralController.HasPiece() && IntakeReady()) dir = 1f;
        if (dir == 0f) return;

        float step = dir * rollerSpinSpeed * Time.deltaTime;
        foreach (var t in _rollerUpper) if (t != null) t.localRotation *= Quaternion.Euler(step, 0f, 0f);
        foreach (var t in _rollerLower) if (t != null) t.localRotation *= Quaternion.Euler(-step, 0f, 0f);
    }

    private void PlacePiece()
    {
        Component releasing = _coralController.controller;
        var force = _lastWasHigh ? coralHighReleaseForce : coralLowReleaseForce;
        if (_coralController.ReleaseGamePieceWithForce(force))
        {
            ReleaseClear(releasing);
            _ejectUntil = Time.time + 0.5f;
            _ejectDirection = _lastWasHigh ? -1f : 1f;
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
        _passThroughPieces.Remove(piece);
        _fullPassPieces.Remove(piece);

        foreach (var a in pieceColliders)
            foreach (var b in robotColliders)
                if (a != null && b != null && !b.isTrigger) Physics.IgnoreCollision(a, b, false);
    }

    private void SetupStates()
    {
        InState<StowState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces());

        InState<IntakeState>()
            .OnMechanisms(() => SetSetpoint(intake))
            // Only grab once the elevator and arm are actually at the intake pose.
            .OnGamePiece(() => StowPieces(IntakeAction && IntakeReady()));

        InState<PlaceState>()
            .OnEnter(() => _lastWasHigh = WasLastState<L3State>() || WasLastState<L4State>())
            .OnMechanisms(() =>
            {
                if (WasLastState<L4State>()) SetSetpoint(l4Place);
                else if (WasLastState<L1State>()) SetSetpoint(l1Place);
            })
            .OnGamePiece(PlacePiece);

        InState<L1State>()
            .OnMechanisms(() => SetSetpoint(CoralStillComingIn() ? intake : l1))
            .OnGamePiece(() => StowPieces(CoralStillComingIn() && IntakeReady()));

        InState<L2State>()
            .OnMechanisms(() => SetSetpoint(CoralStillComingIn() ? intake : l2))
            .OnGamePiece(() => StowPieces(CoralStillComingIn() && IntakeReady()));

        InState<L3State>()
            .OnMechanisms(() => SetSetpoint(CoralStillComingIn() ? intake : l3))
            .OnGamePiece(() => StowPieces(CoralStillComingIn() && IntakeReady()));

        InState<L4State>()
            .OnMechanisms(() => SetSetpoint(CoralStillComingIn() ? intake : l4))
            .OnGamePiece(() => StowPieces(CoralStillComingIn() && IntakeReady()));

        // Algae buttons: wait under the algae, then sweep up at the reef to flick it off.
        InState<LowAlgaeState>()
            .OnEnter(() => _algaeSweeping = false)
            .OnMechanisms(() => KnockAlgae(lowAlgaeUnder, lowAlgaeOver, lowAlgaeSweepTime))
            .OnGamePiece(() => StowPieces());

        InState<HighAlgaeState>()
            .OnEnter(() => _algaeSweeping = false)
            .OnMechanisms(() => KnockAlgae(highAlgaeUnder, highAlgaeOver, highAlgaeSweepTime))
            .OnGamePiece(() => StowPieces());

        InState<ProcessorState>()
            .OnCheckTransition(() => new StowState(this));

        InState<StackState>()
            .OnMechanisms(() => SetSetpoint(stow))
            .OnGamePiece(() => StowPieces());

        InState<BargeState>()
            .OnMechanisms(() => SetSetpoint(bargePrep))
            .OnGamePiece(() => StowPieces());

        InState<RobotSpecialState>()
            .OnCheckTransition(() => new StowState(this));

        InState<ClimbState>()
            .OnEnter(() => { _unwinding = false; _climberParked = false; ReleaseCage(); })
            .OnMechanisms(() =>
            {
                SetSetpoint(stow);
                _climberTarget = climberDeployAngle;
            })
            .OnGamePiece(() => StowPieces());

        InState<ClimbedState>()
            .OnExit(StartUnwind)
            .OnMechanisms(() =>
            {
                SetSetpoint(stow);
                _climberTarget = climberClimbedAngle;
                // Second press closes the arm, whether or not the cage is in it.
                WinchUp();
            })
            .OnGamePiece(() => StowPieces());
    }
}

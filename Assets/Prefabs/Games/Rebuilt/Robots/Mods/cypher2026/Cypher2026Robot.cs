using System.Collections.Generic;
using Games.Rebuilt.Components;
using Games.Rebuilt.Robots;
using MoSimCore.BaseClasses.GameManagement;
using MoSimCore.Enums;
using RobotFramework.Components;
using RobotFramework.Controllers.PidSystems;
using RobotFramework.Enums;
using UnityEngine;

/// <summary>
/// Shared code for team 4661's 2026 robots. The intake, hopper and hood are real bodies on GenericJoints with
/// motors of limited strength, so fuel in the way holds them back. Rollers pull the fuel in from under the intake,
/// carry it along the hopper floor and push it up into the flywheel, which throws it along the hood.
///
/// Controls: Intake = slap down and intake. Stow = fold up. AutoShoot = aim at the hub and shoot
/// (passes when outside the alliance zone). AutoPass = pass. ManualShoot = shoot straight ahead.
/// </summary>
public abstract class Cypher2026Robot : RebuiltRobotBase
{
    [Header("Moving parts")]
    [SerializeField] private Transform intake;
    [SerializeField] private Transform hopper;
    [SerializeField] private Transform hood;
    [SerializeField] private Transform[] intakeRollers;
    [SerializeField] private Transform[] indexerRollers;
    [SerializeField] private Transform[] flywheels;

    [Header("Intake")]
    [Tooltip("Degrees the intake slaps down from folded.")]
    [SerializeField] private float intakeDownAngle = 130f;
    [SerializeField] private RollerGroup intakeWheels;
    [SerializeField] private float intakeRpm = 750f;
    [Tooltip("Part of the intake speed that holds the fuel in when not intaking.")]
    [SerializeField, Range(0f, 1f)] private float holdSpeed = 0.2f;
    [Tooltip("Strongest push of the intake motor, in Nm. Fuel in the way can stall it.")]
    [SerializeField] private float intakeTorque = 10f;
    [SerializeField] private PidConstants intakePid = new PidConstants(5f, 0f, 0.25f, 6f, 1f);
    [Tooltip("The bare rollers. Solid while folding, so the intake pushes on fuel instead of passing through it.")]
    [SerializeField] private Collider[] rollerBodies;
    [Tooltip("Front of the bumper. Fuel grips it to climb up while intaking and slides off it otherwise.")]
    [SerializeField] private Collider bumperFront;
    [SerializeField] private PhysicMaterial bumperGrip, bumperSmooth;
    [Tooltip("On: the intake slowly folds in while shooting to push fuel to the shooter, then drops back down.")]
    [SerializeField] private bool closeWhileShooting;
    [Tooltip("How far the intake folds in on an empty hopper, in degrees from fully folded.")]
    [SerializeField] private float closeWhileShootingAngle = 50f;
    [SerializeField] private float closeWhileShootingSpeed = 24f;
    [Tooltip("Closing slowly is geared down, so it pushes harder than a normal fold. In Nm.")]
    [SerializeField] private float closeWhileShootingTorque = 40f;

    [Header("Hopper")]
    [Tooltip("How far the hopper slides open, in metres.")]
    [SerializeField] private float hopperTravel = 0.25f;
    [Tooltip("Strongest push of the hopper motor, in N.")]
    [SerializeField] private float hopperForce = 90f;
    [SerializeField] private PidConstants hopperPid = new PidConstants(8f, 0f, 0f, 1.1f, 1f);
    [Tooltip("On: the hopper closes when the intake folds up. Off: once pushed open it stays open.")]
    [SerializeField] private bool hopperClosesWithIntake = true;
    [SerializeField] private int capacity = 35;
    [Tooltip("Belts in the hopper floor that carry fuel to the shooter. With liners, the first two are the left and right side.")]
    [SerializeField] private FuelBelt[] indexerBelts;
    [SerializeField] private float indexerSpeed = 1f;
    [SerializeField] private float hopperBack = -0.06f;
    [SerializeField] private float hopperFront = 0.32f;

    [Header("Shooter")]
    [SerializeField] private ShooterWheel shooterWheel;
    [Tooltip("Wheels that push fuel from the hopper floor up into the flywheel. Their speed sets the fire rate.")]
    [SerializeField] private ShooterWheel feeder;
    [SerializeField] private float feederSpeed = 0.95f;
    [Tooltip("Wheels at the mouth of the shooter that line the fuel up in single file. Only for a narrow shooter.")]
    [SerializeField] private ShooterWheel[] liners;
    [SerializeField] private float linerSpeed = 1.6f;
    [Tooltip("No shot for this long while feeding means fuel is wedged. One side then turns back for a moment.")]
    [SerializeField] private float jamTime = 0.35f;
    [Tooltip("After shooting the feeder turns back this long, so no fuel stays against the flywheel. In seconds.")]
    [SerializeField] private float feederBackOff = 0.15f;
    [Tooltip("On: fuel leaves over the back of the robot, so the back turns to the hub.")]
    [SerializeField] private bool shootsBackwards;
    [Tooltip("Flywheel axle in robot space.")]
    [SerializeField] private Vector3 flywheelCenter = new Vector3(0f, 0.372f, -0.075f);
    [SerializeField] private float ballPathRadius = 0.125f;
    [SerializeField] private float spinUpTime = 0.5f;
    [SerializeField] private float aimTolerance = 2.5f;
    [Tooltip("The robot only shoots when driving slower than this (m/s): no shooting on the move.")]
    [SerializeField] private float stoppedSpeed = 0.2f;

    [Header("Hood")]
    [Tooltip("Lowest and highest launch angle the hood can make, in degrees above the floor.")]
    [SerializeField] private Vector2 launchAngleLimits = new Vector2(48f, 76f);
    [Tooltip("How steeply the shot should drop into the hub.")]
    [SerializeField] private float hubEntryAngle = 48f;
    [SerializeField] private float hoodTorque = 40f;
    [SerializeField] private PidConstants hoodPid = new PidConstants(8f, 0f, 0.25f, 4f, 1f);
    [SerializeField] private float maxShotSpeed = 16f;

    [Tooltip("Correction for what the flywheel really gives, 1 = none.")]
    [SerializeField] private float shotSpeedScale = 1f;
    [SerializeField] private Vector3 hubAimOffset = Vector3.zero;

    private readonly Collider[] _hits = new Collider[256];
    private readonly List<Rigidbody> _inHopper = new List<Rigidbody>();
    private readonly HashSet<Rigidbody> _seen = new HashSet<Rigidbody>();
    private RebuiltAutoAimController _aim;
    private Rigidbody _frame;
    private GenericJoint _intakeJoint, _hopperJoint, _hoodJoint;
    private ConfigurableJoint _intakeMotor, _hopperMotor, _hoodMotor;
    private float _hopperRest, _wantedLaunch, _intakePidMax;
    private float _intakeAngle, _hopperOut, _launchAngle, _spin, _feederStopped, _feedStart, _shotSpeed;
    private bool _stopped;
    private bool _down, _intaking, _wantShot, _aimed, _hasSolution;
    private int _fuelMask;

    /// <summary>Fuel in the robot right now.</summary>
    public int FuelCount => _inHopper.Count;
    public float LaunchAngle => _launchAngle;
    public float ShotSpeed => _shotSpeed;
    public bool Aimed => _aimed;

    protected override void Init()
    {
        _aim = GetComponent<RebuiltAutoAimController>();
        _frame = GetComponent<Rigidbody>();
        _fuelMask = LayerMask.GetMask("GamePiece1");
        _intakeJoint = intake.GetComponent<GenericJoint>();
        _hopperJoint = hopper.GetComponent<GenericJoint>();
        _hoodJoint = hood.GetComponent<GenericJoint>();
        _intakeMotor = intake.GetComponent<ConfigurableJoint>();
        _hopperMotor = hopper.GetComponent<ConfigurableJoint>();
        _hoodMotor = hood.GetComponent<ConfigurableJoint>();
        _intakeJoint.SetPid(intakePid);
        _hopperJoint.SetPid(hopperPid);
        _hoodJoint.SetPid(hoodPid);
        _intakePidMax = intakePid.Max;
        _hopperRest = hopper.localPosition.z;
        _launchAngle = _wantedLaunch = launchAngleLimits.y;
        // The parts slide past each other on the real robot; only fuel and the field should stop them.
        IgnoreEachOther(intake, hopper);
        IgnoreEachOther(intake, hood);
        IgnoreEachOther(hopper, hood);
        Scheduler.AddProtectedSystem(MoveMechanisms);
        Scheduler.AddLateRecursive(UpdatePids);
        Scheduler.AddSubsystems(ReadControls, CheckStopped, AimAndSolve);
    }

    private static void IgnoreEachOther(Transform a, Transform b)
    {
        foreach (var one in a.GetComponentsInChildren<Collider>(true))
            foreach (var two in b.GetComponentsInChildren<Collider>(true)) Physics.IgnoreCollision(one, two);
    }

    private void UpdatePids()
    {
        _intakeJoint.UpdatePid(intakePid);
        _hopperJoint.UpdatePid(hopperPid);
        _hoodJoint.UpdatePid(hoodPid);
    }

    private void ReadControls()
    {
        _intaking = IntakeAction;
        if (_intaking) _down = true;
        else if (StowAction.WasTriggered()) _down = false;
    }

    private void AimAndSolve()
    {
        bool auto = OuttakeAction, pass = AutoPass, manual = ManualShoot;
        _wantShot = auto || pass || manual;
        _hasSolution = false;
        if (!_wantShot)
        {
            _aimed = false;
            _aim.SetDefaultMap(DefaultMap.Hub);
            return;
        }

        if (manual)
        {
            _wantedLaunch = 62f;
            _shotSpeed = 7.2f;
            _hasSolution = true;
            _aimed = _stopped;
            return;
        }

        bool atHub = !pass && InAllianceZone();
        if (atHub) _aim.SetDefaultMap(DefaultMap.Hub);
        else _aim.SetPassMapClosest();
        var target = _aim.GetCurrentTarget() + (atHub ? hubAimOffset : Vector3.zero);
        if (!atHub) target.y = transform.parent != null ? transform.parent.position.y : 0f;

        Vector3 muzzle = transform.TransformPoint(Muzzle(_launchAngle));
        var flat = new Vector3(target.x - muzzle.x, 0f, target.z - muzzle.z);
        float distance = Mathf.Max(flat.magnitude, 0.3f), rise = target.y - muzzle.y;

        // Pick the arc that drops in at the entry angle, but only as far as the hood can move.
        float entry = Mathf.Tan((atHub ? hubEntryAngle : 45f) * Mathf.Deg2Rad);
        float angle = Mathf.Atan(2f * rise / distance + entry) * Mathf.Rad2Deg;
        angle = Mathf.Clamp(angle, launchAngleLimits.x, launchAngleLimits.y);
        if (!SpeedFor(distance, rise, angle, out float speed)) return;

        _wantedLaunch = angle;
        // Shoot for the angle the hood is really at, not the one it was asked for.
        if (SpeedFor(distance, rise, _launchAngle, out float real)) speed = real;
        _shotSpeed = Mathf.Min(speed, maxShotSpeed);
        _hasSolution = true;

        float heading = Mathf.Atan2(flat.x, flat.z) * Mathf.Rad2Deg + (shootsBackwards ? 180f : 0f);
        _aim.Aim(heading, 0f);
        // A little more room once on target, so a small bump doesn't stop the feeding.
        float room = _aimed ? 1.6f : 1f;
        _aimed = _stopped && Mathf.Abs(Mathf.DeltaAngle(transform.eulerAngles.y, heading)) < aimTolerance * room
                 && Mathf.Abs(_launchAngle - angle) < 1.5f * room;
    }

    /// <summary>These robots can't shoot on the move: fuel only feeds once the robot stands still.</summary>
    private void CheckStopped()
    {
        var v = _frame.velocity; v.y = 0f;
        _stopped = v.magnitude < (_stopped ? stoppedSpeed * 2f : stoppedSpeed);
    }

    private static bool SpeedFor(float distance, float rise, float angle, out float speed)
    {
        float rad = angle * Mathf.Deg2Rad, c = Mathf.Cos(rad);
        float below = 2f * c * c * (distance * Mathf.Tan(rad) - rise);
        speed = 0f;
        if (below <= 0.001f) return false;
        speed = Mathf.Sqrt(-Physics.gravity.y * distance * distance / below);
        return true;
    }

    /// <summary>Where fuel leaves the flywheel for a launch angle, in robot space.</summary>
    private Vector3 Muzzle(float angle)
    {
        float rad = angle * Mathf.Deg2Rad, forward = shootsBackwards ? -1f : 1f;
        return flywheelCenter + new Vector3(0f, Mathf.Cos(rad) * ballPathRadius, -Mathf.Sin(rad) * ballPathRadius * forward);
    }

    protected override void FixedUpdate()
    {
        base.FixedUpdate();
        if (_frame == null) return;
        bool enabledNow = BaseGameManager.Instance == null || BaseGameManager.Instance.RobotState != RobotState.Disabled;
        if (!enabledNow) { _intaking = false; _wantShot = false; }

        float dt = Time.fixedDeltaTime;
        CountHopper();

        _spin = Mathf.MoveTowards(_spin, _wantShot ? 1f : 0f, dt / Mathf.Max(spinUpTime, 0.01f));
        shooterWheel.SetExit(_launchAngle);
        // Not aimed or still driving: the wheel lets fuel that already touches it rest, so nothing leaves on the move.
        shooterWheel.SetSpeed(_wantShot && _hasSolution && _aimed && _spin >= 1f ? _shotSpeed * shotSpeedScale : 0f);
    }

    private void MoveMechanisms()
    {
        _intakeAngle = Mathf.DeltaAngle(0f, _intakeJoint.GetAngle());
        _hopperOut = hopper.localPosition.z - _hopperRest;
        float sign = shootsBackwards ? -1f : 1f;
        _launchAngle = launchAngleLimits.y - Mathf.DeltaAngle(0f, _hoodJoint.GetAngle()) * sign;

        // Hopper and intake only ever push. If fuel is in the way they stay where the fuel stops them.
        float wantedOut = _down || !hopperClosesWithIntake && _hopperOut > 0.02f || _intakeAngle > 30f ? hopperTravel : 0f;
        bool closing = closeWhileShooting && _down && !_intaking && _wantShot && _spin >= 1f && _aimed;
        intakePid.Max = closing ? closeWhileShootingSpeed * Mathf.Deg2Rad : _down ? _intakePidMax : _intakePidMax * 0.5f;
        float wantedAngle = !_down ? 0f : closing ? closeWhileShootingAngle : intakeDownAngle;

        LimitTorque(_intakeMotor, closing ? closeWhileShootingTorque : intakeTorque);
        LimitTorque(_hoodMotor, hoodTorque);
        LimitForce(_hopperMotor, hopperForce);
        _intakeJoint.SetTargetAngle(wantedAngle).withAxis(JointAxis.X);
        _hopperJoint.SetLinearTarget(wantedOut / 0.0254f).withAxis(JointAxis.Z).useAutomaticStartingOffset();
        _hoodJoint.SetTargetAngle((launchAngleLimits.y - _wantedLaunch) * sign).withAxis(JointAxis.X);

        // The rollers already spin on the way down, so fuel underneath gets pulled in instead of holding the intake up.
        // While folding in slowly they also swallow the fuel that lies on the bumper, or it would hold the intake down.
        bool lifting = closing && _intakeAngle > intakeDownAngle - 15f;
        bool pulling = lifting || _intaking && _intakeAngle > intakeDownAngle * 0.5f && FuelCount < capacity;
        bool feeding = _wantShot && _hasSolution && _aimed && _spin >= 1f;
        if (!feeding) _feedStart = Time.time;
        else _feederStopped = Time.time;
        // Fuel likes to form an arch across the mouth. Turning back one side at a time breaks it.
        float wedged = Time.time - Mathf.Max(_feedStart, shooterWheel.LastShotTime) - jamTime;
        int turnBack = feeding && wedged > 0f && Mathf.Repeat(wedged, 0.5f) < 0.25f ? (int)(wedged / 0.5f) % 2 : -1;
        for (int i = 0; i < liners.Length; i++)
            liners[i].SetSpeed(!feeding ? 0f : i == turnBack ? -linerSpeed : linerSpeed);
        bool backOff = !feeding && _feederStopped > 0f && Time.time < _feederStopped + feederBackOff;
        feeder.SetSpeed(feeding ? feederSpeed : backOff ? -feederSpeed : 0f);
        // While down the rollers keep turning slowly, or fuel rolls back out of the front.
        intakeWheels.SetRpm(pulling ? intakeRpm : !_down ? 0f : feeding ? intakeRpm * 0.6f : intakeRpm * holdSpeed);
        for (int i = 0; i < indexerBelts.Length; i++)
            indexerBelts[i].SetSpeed(liners.Length > 0 && i == turnBack ? -indexerSpeed
                : feeding ? indexerSpeed : pulling ? indexerSpeed * 0.4f : 0f);
        if (bumperFront != null)
        {
            var wanted = feeding && !lifting ? bumperSmooth : bumperGrip;
            if (bumperFront.sharedMaterial != wanted) bumperFront.sharedMaterial = wanted;
        }
        bool folding = (!_down || closing) && _intakeAngle < intakeDownAngle - 15f;
        foreach (var body in rollerBodies) if (body.enabled != folding) body.enabled = folding;
    }

    private const float MotorDamping = 100000f;

    private static void LimitTorque(ConfigurableJoint joint, float torque)
    {
        if (Mathf.Approximately(joint.angularXDrive.maximumForce, torque)) return;
        joint.angularXDrive = new JointDrive { positionDamper = MotorDamping, maximumForce = torque };
    }

    private static void LimitForce(ConfigurableJoint joint, float force)
    {
        if (Mathf.Approximately(joint.zDrive.maximumForce, force)) return;
        joint.zDrive = new JointDrive { positionDamper = MotorDamping, maximumForce = force };
    }

    private void CountHopper()
    {
        _inHopper.Clear();
        _seen.Clear();
        float front = hopperFront + _hopperOut;
        var center = new Vector3(0f, 0.42f, (hopperBack + front) * 0.5f);
        var half = new Vector3(0.33f, 0.27f, (front - hopperBack) * 0.5f);
        int n = Physics.OverlapBoxNonAlloc(transform.TransformPoint(center), half, _hits, transform.rotation, _fuelMask,
            QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var body = _hits[i].attachedRigidbody;
            if (body == null || !_seen.Add(body)) continue;
            var p = transform.InverseTransformPoint(body.worldCenterOfMass) - center;
            if (Mathf.Abs(p.x) < half.x && Mathf.Abs(p.y) < half.y && Mathf.Abs(p.z) < half.z) _inHopper.Add(body);
        }
    }

    protected override void Update()
    {
        base.Update();
        if (_frame == null) return;
        Spin(intakeRollers, _intaking ? 1500f : 0f);
        Spin(indexerRollers, _wantShot && _aimed && _spin >= 1f ? 900f : 0f);
        Spin(flywheels, _spin * 2600f * (shootsBackwards ? -1f : 1f));
    }

    private static void Spin(Transform[] parts, float degreesPerSecond)
    {
        if (parts == null || degreesPerSecond == 0f) return;
        foreach (var p in parts) if (p != null) p.Rotate(degreesPerSecond * Time.deltaTime, 0f, 0f, UnityEngine.Space.Self);
    }
}

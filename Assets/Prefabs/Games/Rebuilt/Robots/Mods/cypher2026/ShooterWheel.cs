using System.Collections;
using System.Collections.Generic;
using Games.Rebuilt.GamePieceSystem;
using UnityEngine;

/// <summary>
/// A driven wheel that turns around its local X axis: the flywheel, or a wheel that feeds it. It grips every fuel that touches it and drags it along until the fuel moves as fast as the
/// wheel wants, with a push that is limited like a real motor.
/// A flywheel also has a hood. Shots cross it in two or three physics steps, too few for plain contacts to bend the
/// path cleanly, so the wheel follows the hood's curve itself and lets go exactly where the hood ends.
/// </summary>
public class ShooterWheel : MonoBehaviour
{
    [Tooltip("Distance from the axle at which fuel starts to touch the wheel, in metres, to the middle of the fuel.")]
    [SerializeField] private float reach = 0.13f;
    [SerializeField] private float halfWidth = 0.3f;
    [Tooltip("Which way the wheel turns, 1 or -1.")]
    [SerializeField] private float direction = 1f;
    [Tooltip("Strongest pull on one fuel, in N.")]
    [SerializeField] private float grip = 260f;
    [Tooltip("On for the flywheel: fuel that leaves it is a shot. Off for a kicker, which holds fuel still when stopped.")]
    [SerializeField] private bool shoots = true;
    [Tooltip("How hard the wheel pushes squeezed fuel outward, in N per metre.")]
    [SerializeField] private float squeezeStiffness = 900f;

    [Tooltip("Distance from the axle to the middle of fuel running along the hood, in metres.")]
    [SerializeField] private float hoodPath = 0.12f;

    private float _exitAngle = 60f;

    /// <summary>Where the hood ends, as the launch angle above the floor in degrees.</summary>
    public void SetExit(float launchAngle) => _exitAngle = launchAngle;

    private const int LipSteps = 2;

    private struct Leaving { public Rigidbody fuel; public Vector3 velocity; public int steps; }

    private readonly List<Leaving> _leaving = new List<Leaving>();
    private readonly Collider[] _hits = new Collider[32];
    private Rigidbody _frame;
    private float _speed;
    private int _mask;

    /// <summary>Fuel shot so far.</summary>
    public int Shots { get; private set; }
    /// <summary>Speed of the last fuel as it left, in m/s.</summary>
    public float LastExitSpeed { get; private set; }

    /// <summary>When the last fuel left, in game time.</summary>
    public float LastShotTime { get; private set; }

    /// <summary>Speed the fuel should leave with, in m/s. 0 = wheel stopped.</summary>
    public void SetSpeed(float metresPerSecond) => _speed = metresPerSecond;

    private void Awake()
    {
        _frame = GetComponentInParent<Rigidbody>();
        _mask = LayerMask.GetMask("GamePiece1");
    }

    private void FixedUpdate()
    {
        if (_frame == null) return;
        float dt = Time.fixedDeltaTime;
        Vector3 axle = transform.position, side = transform.right;
        GuideLeaving(axle, dt);
        int n = Physics.OverlapBoxNonAlloc(axle, new Vector3(halfWidth, reach, reach), _hits, transform.rotation, _mask,
            QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var fuel = _hits[i].attachedRigidbody;
            if (fuel == null || fuel.isKinematic) continue;
            Vector3 out3 = fuel.worldCenterOfMass - axle;
            out3 -= side * Vector3.Dot(out3, side);
            float distance = out3.magnitude;
            if (distance > reach || distance < 0.01f) continue;
            Vector3 outward = out3 / distance;
            Vector3 along = Vector3.Cross(side, outward) * direction;
            Vector3 push = outward * ((reach - distance) * squeezeStiffness);
            Vector3 velocity = fuel.velocity - _frame.GetPointVelocity(fuel.position);
            float speed = Vector3.Dot(velocity, along);
            if (shoots && _speed > 0.1f)
            {
                Vector3 up = _frame.transform.up, ahead = Vector3.Cross(side, up) * direction;
                float at = Mathf.Atan2(-Vector3.Dot(outward, ahead), Vector3.Dot(outward, up)) * Mathf.Rad2Deg;
                if (at <= _exitAngle || at > 170f) continue;
                float next = Mathf.Min(speed + grip / fuel.mass * dt, _speed);
                float turn = next * dt / hoodPath * Mathf.Rad2Deg;
                bool leaves = at - turn <= _exitAngle;
                // Middle of the arc covered in this step, or the end of the hood if the fuel gets there.
                float heading = (leaves ? _exitAngle : at - turn * 0.5f) * Mathf.Deg2Rad;
                Vector3 wanted = (up * Mathf.Sin(heading) + ahead * Mathf.Cos(heading)) * next;
                if (!leaves) wanted += outward * ((hoodPath - distance) / dt * 0.3f);
                Vector3 change = (wanted - velocity) * fuel.mass / dt;
                fuel.AddForce(change);
                _frame.AddForceAtPosition(-change, axle);
                if (!leaves) continue;
                Shots++;
                LastShotTime = Time.time;
                LastExitSpeed = next;
                _leaving.Add(new Leaving { fuel = fuel, velocity = wanted, steps = LipSteps });
                Tag(fuel);
                continue;
            }
            if (!shoots)
            {
                push += along * Mathf.Clamp((_speed - speed) * fuel.mass / dt, -grip, grip);
                // Rubber also stops the fuel from sliding sideways.
                push -= side * Mathf.Clamp(Vector3.Dot(velocity, side) * fuel.mass / dt * 0.5f, -grip * 0.2f, grip * 0.2f);
            }
            fuel.AddForce(push);
            _frame.AddForceAtPosition(-push, axle);
        }
    }

    /// <summary>
    /// Until the fuel is clear of the hood's edge it still runs between hood and wheel, so fuel beside it can't push
    /// it off its line.
    /// </summary>
    private void GuideLeaving(Vector3 axle, float dt)
    {
        for (int i = _leaving.Count - 1; i >= 0; i--)
        {
            var one = _leaving[i];
            if (one.fuel == null || one.steps-- <= 0) { _leaving.RemoveAt(i); continue; }
            Vector3 change = (one.velocity + _frame.GetPointVelocity(one.fuel.position) - one.fuel.velocity) * one.fuel.mass / dt;
            change = Vector3.ClampMagnitude(change, grip);
            one.fuel.AddForce(change);
            _frame.AddForceAtPosition(-change, axle);
            _leaving[i] = one;
        }
    }

    private void Tag(Rigidbody fuel)
    {
        var piece = fuel.GetComponent<RebuiltGamePieceController>();
        if (piece == null) return;
        // Same tag the game's own flywheels leave, so zone penalties count for this robot too.
        piece.parentBody = _frame.gameObject;
        StartCoroutine(ClearOwner(piece));
    }

    private static IEnumerator ClearOwner(RebuiltGamePieceController piece)
    {
        yield return new WaitForSeconds(0.1f);
        if (piece != null) piece.parentBody = null;
    }
}

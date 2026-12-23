using UnityEngine;

/// <summary>
/// A moving belt in the hopper floor. Fuel lying on it gets dragged along until it moves as fast as the belt,
/// with no more force than rubber can give. The belt runs towards the back of the robot (local -Z).
/// </summary>
public class FuelBelt : MonoBehaviour
{
    [Tooltip("Width, thickness of the contact zone and length, in metres. Centred on the top of the belt.")]
    [SerializeField] private Vector3 size = new Vector3(0.6f, 0.02f, 0.3f);
    [Tooltip("Strongest pull on one fuel, in N.")]
    [SerializeField] private float grip = 9f;

    private readonly Collider[] _hits = new Collider[64];
    private Rigidbody _frame;
    private float _speed;
    private int _mask;

    /// <summary>Belt speed in m/s. 0 = off, fuel can roll freely.</summary>
    public void SetSpeed(float metresPerSecond) => _speed = metresPerSecond;

    private void Awake()
    {
        _frame = GetComponentInParent<Rigidbody>();
        _mask = LayerMask.GetMask("GamePiece1");
    }

    private void FixedUpdate()
    {
        if (_frame == null || Mathf.Abs(_speed) < 0.01f) return;
        Vector3 along = -transform.forward;
        int n = Physics.OverlapBoxNonAlloc(transform.position, size * 0.5f, _hits, transform.rotation, _mask,
            QueryTriggerInteraction.Ignore);
        for (int i = 0; i < n; i++)
        {
            var fuel = _hits[i].attachedRigidbody;
            if (fuel == null || fuel.isKinematic) continue;
            float speed = Vector3.Dot(fuel.velocity - _frame.GetPointVelocity(fuel.position), along);
            var push = along * Mathf.Clamp((_speed - speed) * fuel.mass / Time.fixedDeltaTime, -grip, grip);
            fuel.AddForce(push);
            _frame.AddForceAtPosition(-push, fuel.position);
        }
    }
}

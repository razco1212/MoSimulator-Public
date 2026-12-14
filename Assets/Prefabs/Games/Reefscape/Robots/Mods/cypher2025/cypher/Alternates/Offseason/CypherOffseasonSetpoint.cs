using UnityEngine;

/// <summary>One Shmebulock pose: elevator height and arm angle. Tune these in the Setpoints folder.</summary>
[CreateAssetMenu(fileName = "Setpoint", menuName = "Games/Reefscape/cypher2025/CypherOffseasonSetpoint", order = 0)]
public class CypherOffseasonSetpoint : ScriptableObject
{
    [Tooltip("Elevator height in inches above the bottom. 0 = fully down.")]
    public float elevatorHeight;

    [Tooltip("Arm angle in degrees. 0 = the CAD pose (end effector down by the funnel, ready to take coral).")]
    public float armAngle;
}

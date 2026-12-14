using UnityEngine;

[CreateAssetMenu(fileName = "Setpoint", menuName = "Games/Reefscape/cypher2025/CypherSetpoint", order = 0)]
public class CypherSetpoint : ScriptableObject
{
    [Tooltip("Arm angle in degrees. 0 = the pose in the CAD. Positive lifts the end effector.")]
    public float armAngle;

    [Tooltip("Algae intake angle in degrees. 0 = the pose in the CAD. Positive swings the roller down toward the floor.")]
    public float algaeIntakeAngle;
}

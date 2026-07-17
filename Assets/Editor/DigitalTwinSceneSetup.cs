using UnityEditor;
using UnityEngine;

public static class DigitalTwinSceneSetup
{
    [MenuItem("Robotics/Configure GFS-X Digital Twin")]
    public static void ConfigureFromMenu()
    {
        TrainingRoomSceneBuilder.Build();
    }

    [MenuItem("Robotics/Validate Training Scale")]
    public static void ValidateScale()
    {
        GameObject robot = GameObject.Find("Xiao-r GFS-X_1");
        GameObject ball = GameObject.Find("TargetBall");
        GameObject room = GameObject.Find("Training Room 5x6m");

        if (robot == null || ball == null || room == null)
        {
            Debug.LogError(
                "Training scene is incomplete. Run Robotics/Configure GFS-X Digital Twin.");
            return;
        }

        BoxCollider body = robot.GetComponent<BoxCollider>();
        Vector3 bodyWorldSize = body != null
            ? Vector3.Scale(body.size, robot.transform.lossyScale)
            : Vector3.zero;
        float ballWorldDiameter = ball.GetComponent<SphereCollider>() != null
            ? ball.GetComponent<SphereCollider>().bounds.size.x
            : ball.transform.lossyScale.x;

        bool valid =
            Mathf.Abs(bodyWorldSize.x -
                SimulationScale.ToUnity(SimulationScale.RobotWidthMeters)) < 0.02f &&
            Mathf.Abs(bodyWorldSize.z -
                SimulationScale.ToUnity(SimulationScale.RobotLengthMeters)) < 0.02f &&
            Mathf.Abs(ballWorldDiameter -
                SimulationScale.ToUnity(
                    SimulationScale.TargetBallDiameterMeters)) < 0.02f;

        if (valid)
        {
            Debug.Log(
                "Training scale is valid: 4 units/m; robot collider " +
                bodyWorldSize + "; ball diameter " + ballWorldDiameter + ".");
        }
        else
        {
            Debug.LogError(
                "Training scale validation failed. Robot collider " +
                bodyWorldSize + "; ball diameter " + ballWorldDiameter + ".");
        }
    }
}

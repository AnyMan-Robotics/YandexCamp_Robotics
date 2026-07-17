public enum ScriptedRobotPolicy
{
    Idle,
    Forward,
    Spin,
    ApproachKnownTarget,
    BrakeBeforeTarget,
    AimSensorHead,
    ApproachUntilTargetContact
}

public static class ScriptedRobotPolicies
{
    public static RobotAction Evaluate(
        ScriptedRobotPolicy policy,
        RobotObservation observation)
    {
        switch (policy)
        {
            case ScriptedRobotPolicy.Forward:
                return new RobotAction(1f, 0f, 0f);
            case ScriptedRobotPolicy.Spin:
                return new RobotAction(0f, 1f, 0f);
            case ScriptedRobotPolicy.ApproachKnownTarget:
                return Approach(observation, false);
            case ScriptedRobotPolicy.BrakeBeforeTarget:
                return Approach(observation, true);
            case ScriptedRobotPolicy.AimSensorHead:
                return observation.ballVisible > 0.5f
                    ? new RobotAction(0f, 0f, observation.ballOffsetX * 2f)
                    : RobotAction.Zero;
            case ScriptedRobotPolicy.ApproachUntilTargetContact:
                return observation.targetIrInClaw > 0.5f
                    ? RobotAction.Zero
                    : Approach(observation, true);
            default:
                return RobotAction.Zero;
        }
    }

    private static RobotAction Approach(
        RobotObservation observation,
        bool brakeWithLongRangeIr)
    {
        if (observation.ballVisible <= 0.5f)
        {
            return RobotAction.Zero;
        }

        float throttle = brakeWithLongRangeIr
            ? TrainingReadinessMath.BrakingThrottle(
                observation.rotatingLongRangeIrClearance)
            : 0.65f;
        return new RobotAction(
            throttle,
            observation.ballOffsetX,
            observation.ballOffsetX * 2f);
    }
}

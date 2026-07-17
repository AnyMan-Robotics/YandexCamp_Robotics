using NUnit.Framework;
using UnityEngine;

public sealed class RobotContractEditModeTests
{
    [Test]
    public void ObservationContract_HasFrozenSizeAndExactOrder()
    {
        Assert.AreEqual(1, RobotObservation.ContractVersion);
        Assert.AreEqual(14, RobotObservation.Size);
        Assert.AreEqual(0, (int)ObservationField.ObstacleIrLeftClearance);
        Assert.AreEqual(1, (int)ObservationField.ObstacleIrCenterClearance);
        Assert.AreEqual(2, (int)ObservationField.ObstacleIrRightClearance);
        Assert.AreEqual(3, (int)ObservationField.RotatingLongRangeIrClearance);
        Assert.AreEqual(4, (int)ObservationField.TargetIrInClaw);
        Assert.AreEqual(5, (int)ObservationField.BallOffsetX);
        Assert.AreEqual(6, (int)ObservationField.BallConfidence);
        Assert.AreEqual(7, (int)ObservationField.BallVisible);
        Assert.AreEqual(8, (int)ObservationField.LastBallDirection);
        Assert.AreEqual(9, (int)ObservationField.TimeSinceBallSeen);
        Assert.AreEqual(10, (int)ObservationField.SensorHeadYaw);
        Assert.AreEqual(11, (int)ObservationField.PreviousThrottle);
        Assert.AreEqual(12, (int)ObservationField.PreviousSteering);
        Assert.AreEqual(13, (int)ObservationField.PreviousHeadCommand);
    }

    [Test]
    public void MissingObservation_IsSafeAndInRange()
    {
        float[] values = new float[RobotObservation.Size];
        RobotObservation.Missing.WriteTo(values);

        CollectionAssert.AreEqual(
            new[] { 1f, 1f, 1f, 1f, 0f, 0f, 0f, 0f, 0f, 1f, 0f, 0f, 0f, 0f },
            values);
        foreach (float value in values)
        {
            Assert.That(value, Is.InRange(-1f, 1f));
        }
    }

    [Test]
    public void ObservationWrite_ClampsEveryChannel()
    {
        RobotObservation observation = new RobotObservation
        {
            obstacleIrLeftClearance = -3f,
            obstacleIrCenterClearance = 4f,
            obstacleIrRightClearance = 2f,
            rotatingLongRangeIrClearance = -1f,
            targetIrInClaw = 2f,
            ballOffsetX = 5f,
            ballConfidence = -2f,
            ballVisible = 8f,
            lastBallDirection = -9f,
            timeSinceBallSeen = 5f,
            sensorHeadYaw = 2f,
            previousThrottle = -5f,
            previousSteering = 5f,
            previousHeadCommand = 4f
        };

        float[] values = new float[RobotObservation.Size];
        observation.WriteTo(values);
        foreach (float value in values)
        {
            Assert.That(value, Is.InRange(-1f, 1f));
        }

        Assert.AreEqual(0f, values[0]);
        Assert.AreEqual(1f, values[1]);
        Assert.AreEqual(1f, values[5]);
        Assert.AreEqual(-1f, values[8]);
    }

    [TestCase(0f, 640f, -1f)]
    [TestCase(320f, 640f, 0f)]
    [TestCase(640f, 640f, 1f)]
    public void YoloOffset_MatchesRobotPixelFormula(
        float centerPixels,
        float widthPixels,
        float expected)
    {
        Assert.AreEqual(
            expected,
            PerceptionPreprocessing.NormalizeHorizontalOffset(
                centerPixels, widthPixels),
            0.00001f);
    }

    [TestCase(0f, 2f, 0f)]
    [TestCase(1f, 2f, 0.5f)]
    [TestCase(3f, 2f, 1f)]
    [TestCase(1f, 0f, 1f)]
    public void DistanceNormalization_UsesClearanceContract(
        float distanceMeters,
        float maximumMeters,
        float expected)
    {
        Assert.AreEqual(
            expected,
            PerceptionPreprocessing.NormalizeClearance(
                distanceMeters,
                maximumMeters),
            0.00001f);
    }

    [TestCase(-180f, -1f)]
    [TestCase(0f, 0f)]
    [TestCase(180f, 1f)]
    [TestCase(250f, 1f)]
    public void SensorHeadAngle_NormalizesAcrossFullPhysicalRange(
        float angleDegrees,
        float expected)
    {
        Assert.AreEqual(
            expected,
            TrainingReadinessMath.NormalizeSignedAngle(angleDegrees, 180f),
            0.00001f);
    }

    [Test]
    public void ActionChangePenalty_IsTotalVariationAndStepCountIndependent()
    {
        const float coefficient = 0.008f;
        RobotAction start = RobotAction.Zero;
        RobotAction middle = new RobotAction(0.5f, -0.25f, 0.25f);
        RobotAction end = new RobotAction(1f, -0.5f, 0.5f);

        float oneStep = TrainingReadinessMath.ActionChangePenalty(
            start, end, coefficient);
        float twoSteps =
            TrainingReadinessMath.ActionChangePenalty(start, middle, coefficient) +
            TrainingReadinessMath.ActionChangePenalty(middle, end, coefficient);

        Assert.Less(oneStep, 0f);
        Assert.AreEqual(oneStep, twoSteps, 0.000001f);
    }

    [Test]
    public void VelocityChangePenalty_IsTotalVariationAndStepCountIndependent()
    {
        const float coefficient = 0.004f;
        float oneStep = TrainingReadinessMath.VelocityChangePenalty(
            0f, 0.25f, coefficient);
        float fourSteps = 0f;
        for (int i = 0; i < 4; i++)
        {
            fourSteps += TrainingReadinessMath.VelocityChangePenalty(
                i * 0.0625f,
                (i + 1) * 0.0625f,
                coefficient);
        }

        Assert.AreEqual(oneStep, fourSteps, 0.000001f);
    }

    [Test]
    public void BrakingFormula_SlowsNearTargetAndKeepsCreepSpeed()
    {
        float near = TrainingReadinessMath.BrakingThrottle(0f);
        float halfway = TrainingReadinessMath.BrakingThrottle(0.5f);
        float far = TrainingReadinessMath.BrakingThrottle(1f);

        Assert.AreEqual(0.15f, near, 0.00001f);
        Assert.AreEqual(0.475f, halfway, 0.00001f);
        Assert.AreEqual(0.8f, far, 0.00001f);
        Assert.Less(near, far);
    }

    [Test]
    public void CollisionPenalty_DistinguishesSoftAndHardImpact()
    {
        Assert.AreEqual(
            -0.2f,
            TrainingReadinessMath.CollisionPenalty(0.2f, 0.35f, 0.2f, 1f),
            0.00001f);
        Assert.AreEqual(
            -1f,
            TrainingReadinessMath.CollisionPenalty(0.35f, 0.35f, 0.2f, 1f),
            0.00001f);
        Assert.IsFalse(TrainingReadinessMath.IsHardCollision(0.349f, 0.35f));
        Assert.IsTrue(TrainingReadinessMath.IsHardCollision(0.35f, 0.35f));
    }

    [Test]
    public void TargetContact_RequiresNearestBallRecentLockAndFrontSector()
    {
        Assert.IsTrue(TrainingReadinessMath.IsValidTargetContact(
            true, true, true, true));
        Assert.IsFalse(TrainingReadinessMath.IsValidTargetContact(
            false, true, true, true));
        Assert.IsFalse(TrainingReadinessMath.IsValidTargetContact(
            true, false, true, true));
        Assert.IsFalse(TrainingReadinessMath.IsValidTargetContact(
            true, true, false, true));
        Assert.IsFalse(TrainingReadinessMath.IsValidTargetContact(
            true, true, true, false));
    }

    [Test]
    public void StableTargetContact_ConfirmsOnlyAfterRequiredDurationAndResets()
    {
        float stableSeconds = 0f;
        bool confirmed = false;
        for (int step = 0; step < 14; step++)
        {
            stableSeconds = TrainingReadinessMath.UpdateStableTargetContact(
                stableSeconds, true, 0.02f, 0.30f, out confirmed);
            Assert.IsFalse(confirmed);
        }

        Assert.AreEqual(0.28f, stableSeconds, 0.0001f);
        stableSeconds = TrainingReadinessMath.UpdateStableTargetContact(
            stableSeconds, true, 0.02f, 0.30f, out confirmed);
        Assert.IsTrue(confirmed);
        stableSeconds = TrainingReadinessMath.UpdateStableTargetContact(
            stableSeconds, false, 0.02f, 0.30f, out confirmed);
        Assert.IsFalse(confirmed);
        Assert.AreEqual(0f, stableSeconds);
    }

    [Test]
    public void MilestoneReward_CanOnlyBeConsumedOnce()
    {
        bool awarded = false;
        Assert.AreEqual(
            0.15f,
            TrainingReadinessMath.ConsumeMilestone(ref awarded, 0.15f),
            0.00001f);
        Assert.AreEqual(
            0f,
            TrainingReadinessMath.ConsumeMilestone(ref awarded, 0.15f),
            0.00001f);
    }

    [Test]
    public void ScriptedPolicies_ProduceDeterministicContractActions()
    {
        RobotObservation observation = RobotObservation.Missing;
        observation.ballVisible = 1f;
        observation.ballOffsetX = 0.25f;
        observation.rotatingLongRangeIrClearance = 0.5f;

        Assert.AreEqual(
            0f,
            ScriptedRobotPolicies.Evaluate(
                ScriptedRobotPolicy.Idle, observation).throttle);
        Assert.AreEqual(
            1f,
            ScriptedRobotPolicies.Evaluate(
                ScriptedRobotPolicy.Forward, observation).throttle);
        Assert.AreEqual(
            1f,
            ScriptedRobotPolicies.Evaluate(
                ScriptedRobotPolicy.Spin, observation).bodySteering);

        RobotAction approach = ScriptedRobotPolicies.Evaluate(
            ScriptedRobotPolicy.ApproachKnownTarget, observation);
        Assert.AreEqual(0.65f, approach.throttle, 0.00001f);
        Assert.AreEqual(0.25f, approach.bodySteering, 0.00001f);

        RobotAction braking = ScriptedRobotPolicies.Evaluate(
            ScriptedRobotPolicy.BrakeBeforeTarget, observation);
        Assert.AreEqual(0.475f, braking.throttle, 0.00001f);

        RobotAction aiming = ScriptedRobotPolicies.Evaluate(
            ScriptedRobotPolicy.AimSensorHead, observation);
        Assert.AreEqual(0.5f, aiming.sensorHeadYaw, 0.00001f);

        observation.targetIrInClaw = 1f;
        RobotAction stopped = ScriptedRobotPolicies.Evaluate(
            ScriptedRobotPolicy.ApproachUntilTargetContact, observation);
        Assert.AreEqual(0f, stopped.throttle);
        Assert.AreEqual(0f, stopped.bodySteering);
        Assert.AreEqual(0f, stopped.sensorHeadYaw);
    }

    [Test]
    public void PhysicalScale_UsesFourUnitsPerMeter()
    {
        Assert.AreEqual(4f, SimulationScale.UnitsPerMeter);
        Assert.AreEqual(0.20f,
            SimulationScale.ToUnity(SimulationScale.TargetBallDiameterMeters),
            0.0001f);
        Assert.AreEqual(0.60f,
            SimulationScale.ToUnity(SimulationScale.RobotWidthMeters),
            0.0001f);
        Assert.AreEqual(1.06f,
            SimulationScale.ToUnity(SimulationScale.RobotLengthMeters),
            0.0001f);
        Assert.AreEqual(0.80f,
            SimulationScale.ToUnity(SimulationScale.GripperLengthMeters),
            0.0001f);
    }

    [Test]
    public void ActionContract_ClampsThreeContinuousCommands()
    {
        RobotAction action = new RobotAction(-4f, 3f, 8f);
        Assert.AreEqual(-1f, action.throttle);
        Assert.AreEqual(1f, action.bodySteering);
        Assert.AreEqual(1f, action.sensorHeadYaw);
    }

    [Test]
    public void SafetyLayer_StopsOnStaleObstaclePacket()
    {
        GameObject owner = new GameObject("SafetyTest");
        try
        {
            RobotSafetyLimiter limiter = owner.AddComponent<RobotSafetyLimiter>();
            RobotAction safe = limiter.Filter(
                new RobotAction(1f, 1f, 1f),
                RangeSensorPacket.Missing(0d),
                false,
                0.02f);

            Assert.AreEqual(0f, safe.throttle);
            Assert.AreEqual(0f, safe.bodySteering);
            Assert.AreEqual("StaleObstacleSensors", limiter.LastStopReason);
        }
        finally
        {
            Object.DestroyImmediate(owner);
        }
    }

    [Test]
    public void ObservationContract_RoundTripsThroughJson()
    {
        RobotObservation source = RobotObservation.Missing;
        string json = JsonUtility.ToJson(source);
        RobotObservation restored =
            JsonUtility.FromJson<RobotObservation>(json);
        float[] values = new float[RobotObservation.Size];
        restored.WriteTo(values);
        Assert.AreEqual(1f, values[0]);
        Assert.AreEqual(1f, values[9]);
    }
}

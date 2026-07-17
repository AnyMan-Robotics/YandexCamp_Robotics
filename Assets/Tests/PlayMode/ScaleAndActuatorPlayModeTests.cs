using System.Collections;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

public sealed class ScaleAndActuatorPlayModeTests
{
    [UnityTest]
    public IEnumerator ScaleVariants_SettleWithoutNaNOrPersistentJitter()
    {
        GameObject floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "ScaleTestFloor";
        floor.transform.position = new Vector3(0f, -0.05f, 0f);
        floor.transform.localScale = new Vector3(16f, 0.1f, 4f);

        float[] candidates = { 1f, 2f, 4f, 8f };
        Rigidbody[] bodies = new Rigidbody[candidates.Length];
        float[] minimumY = new float[candidates.Length];
        float[] maximumY = new float[candidates.Length];

        for (int i = 0; i < candidates.Length; i++)
        {
            float diameter = SimulationScale.TargetBallDiameterMeters *
                             candidates[i];
            GameObject ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            ball.name = "ScaleCandidate_" + candidates[i] + "x";
            ball.transform.localScale = Vector3.one * diameter;
            ball.transform.position = new Vector3(
                -4.5f + i * 3f,
                0.8f + diameter * 0.5f,
                0f);
            Rigidbody body = ball.AddComponent<Rigidbody>();
            body.mass = 0.057f;
            body.interpolation = RigidbodyInterpolation.Interpolate;
            body.collisionDetectionMode =
                CollisionDetectionMode.ContinuousDynamic;
            bodies[i] = body;
            minimumY[i] = float.PositiveInfinity;
            maximumY[i] = float.NegativeInfinity;
        }

        for (int frame = 0; frame < 180; frame++)
        {
            yield return new WaitForFixedUpdate();
            if (frame < 130)
            {
                continue;
            }

            for (int i = 0; i < bodies.Length; i++)
            {
                float y = bodies[i].position.y;
                minimumY[i] = Mathf.Min(minimumY[i], y);
                maximumY[i] = Mathf.Max(maximumY[i], y);
            }
        }

        for (int i = 0; i < bodies.Length; i++)
        {
            Assert.IsTrue(float.IsFinite(bodies[i].position.x));
            Assert.IsTrue(float.IsFinite(bodies[i].position.y));
            Assert.IsTrue(float.IsFinite(bodies[i].position.z));
            float jitter = maximumY[i] - minimumY[i];
            TestContext.WriteLine(
                candidates[i] + "x: diameter=" +
                SimulationScale.TargetBallDiameterMeters * candidates[i] +
                ", settled vertical jitter=" + jitter);
            Assert.Less(jitter, 0.01f);
            Object.Destroy(bodies[i].gameObject);
        }

        Object.Destroy(floor);
    }

    [Test]
    public void SelectedScale_KeepsCriticalGeometryInStableWorkingRange()
    {
        float diameter = SimulationScale.ToUnity(
            SimulationScale.TargetBallDiameterMeters);
        float width = SimulationScale.ToUnity(
            SimulationScale.RobotWidthMeters);
        float length = SimulationScale.ToUnity(
            SimulationScale.RobotLengthMeters);

        Assert.That(diameter, Is.InRange(0.1f, 0.5f));
        Assert.That(width, Is.InRange(0.4f, 2f));
        Assert.That(length, Is.InRange(0.8f, 3f));
        Assert.AreEqual(4f, SimulationScale.UnitsPerMeter);
    }

    [UnityTest]
    public IEnumerator SensorHead_RespectsPlusMinus180WithoutWraparound()
    {
        GameObject headObject = new GameObject("HeadLimitTest");
        RotatingSensorHead head =
            headObject.AddComponent<RotatingSensorHead>();

        head.SetYawCommand(1f);
        for (int i = 0; i < 140; i++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.That(head.CurrentYawDegrees, Is.InRange(175f, 180.001f));
        Assert.LessOrEqual(head.CurrentYawDegrees, 180.001f);

        head.SetYawCommand(-1f);
        for (int i = 0; i < 280; i++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.That(head.CurrentYawDegrees, Is.InRange(-180.001f, -175f));
        Object.Destroy(headObject);
    }

    [UnityTest]
    public IEnumerator TrackController_ObeysPhysicalSpeedAndAccelerationLimits()
    {
        GameObject robot = new GameObject("TrackModelTest");
        Rigidbody body = robot.AddComponent<Rigidbody>();
        body.useGravity = false;
        TrackController tracks = robot.AddComponent<TrackController>();

        tracks.SetCommand(1f, 0f);
        float previousPwm = 0f;
        for (int i = 0; i < 100; i++)
        {
            yield return new WaitForFixedUpdate();
            float pwmDelta = Mathf.Abs(tracks.LeftPwm - previousPwm);
            Assert.LessOrEqual(
                pwmDelta,
                750f * Time.fixedDeltaTime + 0.01f);
            previousPwm = tracks.LeftPwm;
        }

        Assert.LessOrEqual(
            Mathf.Abs(tracks.LinearVelocity),
            tracks.MaxLinearSpeedMetersPerSecond + 0.005f);
        Assert.IsTrue(float.IsFinite(body.position.z));
        Object.Destroy(robot);
    }
}

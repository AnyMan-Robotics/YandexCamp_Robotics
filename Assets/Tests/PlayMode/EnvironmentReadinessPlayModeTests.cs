using System.Collections;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

public sealed class EnvironmentReadinessPlayModeTests
{
    [UnityTest]
    public IEnumerator ShortRangeIrChannels_AreIndependentDirectedRays()
    {
        SensorRig rig = CreateSensorRig("IndependentIrRig");
        GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
        obstacle.name = "SingleIrObstacle";
        obstacle.transform.localScale = Vector3.one * 0.10f;

        Transform[] anchors = { rig.left, rig.center, rig.right };
        for (int activeChannel = 0; activeChannel < anchors.Length; activeChannel++)
        {
            obstacle.transform.position =
                anchors[activeChannel].position + Vector3.forward * 0.45f;
            Physics.SyncTransforms();
            rig.sensors.ResetSensors();
            for (int frame = 0; frame < 7; frame++)
            {
                yield return new WaitForFixedUpdate();
            }

            float[] clearances =
            {
                rig.sensors.ObstacleIrLeftClearance,
                rig.sensors.ObstacleIrCenterClearance,
                rig.sensors.ObstacleIrRightClearance
            };
            for (int channel = 0; channel < clearances.Length; channel++)
            {
                if (channel == activeChannel)
                {
                    Assert.Less(clearances[channel], 0.9f);
                }
                else
                {
                    Assert.AreEqual(1f, clearances[channel], 0.0001f);
                }
            }
        }

        Object.Destroy(obstacle);
        Object.Destroy(rig.root);
    }

    [UnityTest]
    public IEnumerator LongRangeIr_DetectsInsideThirtyDegreeFovOnly()
    {
        SensorRig rig = CreateSensorRig("LongRangeFovRig");
        GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
        obstacle.name = "LongRangeFovObstacle";
        obstacle.transform.localScale = Vector3.one * 0.12f;

        obstacle.transform.position = rig.longRange.position +
            Quaternion.Euler(0f, 15f, 0f) * Vector3.forward * 2f;
        Physics.SyncTransforms();
        rig.sensors.ResetSensors();
        for (int frame = 0; frame < 8; frame++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.Less(rig.sensors.RotatingLongRangeIrClearance, 1f);

        obstacle.transform.position = rig.longRange.position +
            Quaternion.Euler(0f, 40f, 0f) * Vector3.forward * 2f;
        Physics.SyncTransforms();
        rig.sensors.ResetSensors();
        for (int frame = 0; frame < 8; frame++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.AreEqual(
            1f,
            rig.sensors.RotatingLongRangeIrClearance,
            0.0001f);
        Object.Destroy(obstacle);
        Object.Destroy(rig.root);
    }

    [UnityTest]
    public IEnumerator TargetIr_RecognizesTargetBallAsNearestContact()
    {
        SensorRig rig = CreateSensorRig("TargetContactRig");
        GameObject ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        ball.name = "TargetContactBall";
        ball.tag = "TargetBall";
        ball.transform.localScale = Vector3.one *
            SimulationScale.ToUnity(SimulationScale.TargetBallDiameterMeters);
        ball.transform.position = rig.claw.position + Vector3.forward * 0.22f;
        Physics.SyncTransforms();
        rig.sensors.ResetSensors();

        for (int frame = 0; frame < 7; frame++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.AreEqual(1, rig.sensors.TargetIrInClaw);
        Assert.IsTrue(rig.sensors.LatestPacket.targetBallIsNearestClawObject);
        Assert.AreSame(ball, rig.sensors.DetectedGripperBall);
        Object.Destroy(ball);
        Object.Destroy(rig.root);
    }

    [UnityTest]
    public IEnumerator Yolo_DoesNotSeeTargetThroughWall()
    {
        GameObject cameraObject = new GameObject("OcclusionCamera");
        cameraObject.layer = 8;
        cameraObject.transform.position = new Vector3(4000f, 100f, 4000f);
        Camera camera = cameraObject.AddComponent<Camera>();
        camera.enabled = false;
        SimulatedYoloCamera yolo =
            cameraObject.AddComponent<SimulatedYoloCamera>();
        yolo.ConfigureDetectionNoise(0f, 0f, 0f, Vector2.zero);

        GameObject ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        ball.name = "OccludedTargetBall";
        ball.tag = "TargetBall";
        ball.transform.localScale = Vector3.one * 0.25f;
        ball.transform.position = cameraObject.transform.position + Vector3.forward * 4f;
        Physics.SyncTransforms();
        yolo.SetTarget(ball.transform);
        yolo.RefreshObservation();
        Assert.IsTrue(yolo.LatestDetection.visible);

        GameObject wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
        wall.name = "YoloOccludingWall";
        wall.transform.position = cameraObject.transform.position + Vector3.forward * 2f;
        wall.transform.localScale = new Vector3(2f, 2f, 0.1f);
        Physics.SyncTransforms();
        yolo.RefreshObservation();
        yield return null;

        Assert.IsFalse(yolo.LatestDetection.visible);
        Object.Destroy(wall);
        Object.Destroy(ball);
        Object.Destroy(cameraObject);
    }

    [UnityTest]
    public IEnumerator CameraAndLongRangeIr_RotateAsOneRigidHead()
    {
        GameObject headObject = new GameObject("RigidSensorHead");
        RotatingSensorHead head = headObject.AddComponent<RotatingSensorHead>();
        Transform cameraAnchor = new GameObject("CameraAnchor").transform;
        Transform longRangeAnchor = new GameObject("LongRangeIrAnchor").transform;
        cameraAnchor.SetParent(headObject.transform, false);
        longRangeAnchor.SetParent(headObject.transform, false);

        head.SetYawCommand(1f);
        for (int frame = 0; frame < 40; frame++)
        {
            yield return new WaitForFixedUpdate();
            Assert.Less(
                Vector3.Angle(cameraAnchor.forward, longRangeAnchor.forward),
                0.001f);
        }

        Assert.Greater(head.CurrentYawDegrees, 0f);
        Object.Destroy(headObject);
    }

    [UnityTest]
    public IEnumerator RuntimeReset_ClearsActuatorsHeadAndSensorState()
    {
        SensorRig rig = CreateSensorRig("RuntimeResetRig");
        Rigidbody body = rig.root.AddComponent<Rigidbody>();
        body.useGravity = false;
        TrackController tracks = rig.root.AddComponent<TrackController>();
        RobotSafetyLimiter safety = rig.root.AddComponent<RobotSafetyLimiter>();
        RotatingSensorHead head = rig.longRange.gameObject.AddComponent<RotatingSensorHead>();
        UnityRobotInterface runtime = rig.root.AddComponent<UnityRobotInterface>();

        tracks.ConfigureEpisode(1f, 1f, 0f);
        tracks.SetCommand(1f, 0.5f);
        head.ConfigureCalibration(180f, 720f, 0f, 0f);
        head.SetYawCommand(1f);
        for (int frame = 0; frame < 8; frame++)
        {
            yield return new WaitForFixedUpdate();
        }

        Assert.Greater(tracks.LeftPwm, 0f);
        Assert.Greater(head.CurrentYawDegrees, 0f);
        runtime.ResetRuntime();

        Assert.AreEqual(0f, tracks.LeftPwm);
        Assert.AreEqual(0f, tracks.RightPwm);
        Assert.AreEqual(0f, head.LastCommand);
        Assert.AreEqual(0f, runtime.LastAppliedAction.throttle);
        Assert.AreEqual(1f, rig.sensors.ObstacleIrLeftClearance, 0.0001f);
        Assert.AreEqual(1f, rig.sensors.ObstacleIrCenterClearance, 0.0001f);
        Assert.AreEqual(1f, rig.sensors.ObstacleIrRightClearance, 0.0001f);
        Assert.AreEqual(0, rig.sensors.TargetIrInClaw);
        Assert.AreEqual("None", safety.LastStopReason);
        Object.Destroy(rig.root);
    }

    [UnityTest]
    public IEnumerator FixedForwardGripper_DisablesLinkPhysicsAndStartsOpen()
    {
        GameObject rover = new GameObject("FixedGripperTestRover");
        Rigidbody chassis = rover.AddComponent<Rigidbody>();
        chassis.useGravity = false;
        RoverArmController arm = rover.AddComponent<RoverArmController>();
        arm.enableKeyboardTest = false;
        arm.chassisBody = chassis;
        arm.shoulder = CreateRigidChild(rover.transform, "Shoulder");
        arm.elbow = CreateRigidChild(rover.transform, "Elbow");
        arm.wrist = CreateRigidChild(rover.transform, "Wrist");
        arm.leftJaw = CreateRigidChild(rover.transform, "LeftJaw");
        arm.rightJaw = CreateRigidChild(rover.transform, "RightJaw");
        arm.holdPoint = new GameObject("HoldPoint").transform;
        arm.holdPoint.SetParent(rover.transform, false);
        arm.gripperSensorPoint = new GameObject("TargetIrInClawPoint").transform;
        arm.gripperSensorPoint.SetParent(rover.transform, false);
        arm.gripperController = rover.AddComponent<GripperController>();
        arm.gripperController.holdPoint = arm.holdPoint;

        yield return null;

        Assert.IsTrue(arm.fixedForwardMount);
        Assert.IsTrue(arm.IsConfigured);
        Assert.IsFalse(arm.gripperController.IsClosed);
        Transform[] fixedParts =
        {
            arm.shoulder, arm.elbow, arm.wrist, arm.leftJaw, arm.rightJaw
        };
        foreach (Transform part in fixedParts)
        {
            Rigidbody link = part.GetComponent<Rigidbody>();
            Assert.IsTrue(link.isKinematic);
            Assert.IsFalse(link.useGravity);
            Assert.AreEqual(RigidbodyConstraints.FreezeAll, link.constraints);
        }

        Object.Destroy(rover);
    }

    [UnityTest]
    public IEnumerator Randomizer_ProducesOneThousandValidEpisodeResets()
    {
        const float roomRootScale = 0.45f;
        GameObject room = new GameObject("ResetValidationRoom");
        room.transform.position = new Vector3(1000f, 0f, 1000f);
        room.transform.localScale = Vector3.one * roomRootScale;
        Transform obstacleRoot = new GameObject("Randomized Obstacles").transform;
        obstacleRoot.SetParent(room.transform, false);
        for (int index = 0; index < 4; index++)
        {
            GameObject obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
            obstacle.name = "ResetObstacle_" + index;
            obstacle.transform.SetParent(obstacleRoot, false);
        }

        TrainingRoomRandomizer randomizer =
            room.AddComponent<TrainingRoomRandomizer>();
        GameObject robot = GameObject.CreatePrimitive(PrimitiveType.Cube);
        robot.name = "ResetValidationRobot";
        robot.transform.localScale = new Vector3(0.6f, 0.4f, 1.06f);
        robot.AddComponent<Rigidbody>().useGravity = false;
        GameObject target = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        target.name = "ResetValidationTarget";
        target.tag = "TargetBall";
        target.transform.localScale = Vector3.one *
            SimulationScale.ToUnity(SimulationScale.TargetBallDiameterMeters);

        const int resetCount = 1000;
        float halfRoomWidth = SimulationScale.ToUnity(
            SimulationScale.TrainingRoomWidthMeters * 0.5f) * roomRootScale;
        float halfRoomLength = SimulationScale.ToUnity(
            SimulationScale.TrainingRoomLengthMeters * 0.5f) * roomRootScale;
        for (int reset = 0; reset < resetCount; reset++)
        {
            randomizer.RandomizeEpisode(robot.transform, target.transform, 9f);
            Physics.SyncTransforms();
            Assert.IsTrue(randomizer.LastLayoutHasPath, "reset=" + reset);
            Assert.IsTrue(
                randomizer.ValidateCurrentLayout(robot.transform, target.transform),
                "reset=" + reset);
            Assert.LessOrEqual(
                Mathf.Abs(robot.transform.position.x - room.transform.position.x),
                halfRoomWidth,
                "robot x outside room at reset=" + reset);
            Assert.LessOrEqual(
                Mathf.Abs(robot.transform.position.z - room.transform.position.z),
                halfRoomLength,
                "robot z outside room at reset=" + reset);
            Assert.LessOrEqual(
                Mathf.Abs(target.transform.position.x - room.transform.position.x),
                halfRoomWidth,
                "target x outside room at reset=" + reset);
            Assert.LessOrEqual(
                Mathf.Abs(target.transform.position.z - room.transform.position.z),
                halfRoomLength,
                "target z outside room at reset=" + reset);

            Bounds robotBounds = robot.GetComponent<Collider>().bounds;
            Bounds targetBounds = target.GetComponent<Collider>().bounds;
            foreach (Transform obstacle in obstacleRoot)
            {
                if (!obstacle.gameObject.activeInHierarchy)
                {
                    continue;
                }

                Bounds obstacleBounds = obstacle.GetComponent<Collider>().bounds;
                Assert.IsFalse(
                    obstacleBounds.Intersects(robotBounds),
                    "robot overlap at reset=" + reset);
                Assert.IsFalse(
                    obstacleBounds.Intersects(targetBounds),
                    "target overlap at reset=" + reset);
            }

            if ((reset + 1) % 100 == 0)
            {
                yield return null;
            }
        }

        TestContext.WriteLine("Validated episode resets: " + resetCount);
        Object.Destroy(target);
        Object.Destroy(robot);
        Object.Destroy(room);
    }

    [UnityTest]
    public IEnumerator EpisodeReset_RestoresRobotTargetAndVelocities()
    {
        GameObject robot = new GameObject("EpisodeResetRobot");
        Rigidbody robotBody = robot.AddComponent<Rigidbody>();
        robotBody.useGravity = false;
        GameObject target = new GameObject("EpisodeResetTarget");
        Rigidbody targetBody = target.AddComponent<Rigidbody>();
        targetBody.useGravity = false;
        Vector3 initialRobotPosition = new Vector3(3000f, 0.5f, 3000f);
        Quaternion initialRobotRotation = Quaternion.Euler(0f, 25f, 0f);
        Vector3 initialTargetPosition = initialRobotPosition + Vector3.forward * 2f;
        Quaternion initialTargetRotation = Quaternion.identity;
        robotBody.position = initialRobotPosition + new Vector3(3f, 1f, 2f);
        robotBody.rotation = Quaternion.Euler(15f, 80f, 20f);
        robotBody.linearVelocity = new Vector3(2f, 3f, 4f);
        robotBody.angularVelocity = Vector3.one;
        targetBody.position = initialTargetPosition + new Vector3(-2f, 0f, 1f);
        targetBody.linearVelocity = Vector3.one;
        targetBody.angularVelocity = Vector3.one;

        TrainingReadinessMath.ResetRigidbody(
            robotBody, initialRobotPosition, initialRobotRotation);
        TrainingReadinessMath.ResetRigidbody(
            targetBody, initialTargetPosition, initialTargetRotation);

        Assert.Less(
            Vector3.Distance(initialRobotPosition, robotBody.position),
            0.001f);
        Assert.Less(
            Vector3.Distance(initialTargetPosition, targetBody.position),
            0.001f);
        Assert.Less(robotBody.linearVelocity.magnitude, 0.001f);
        Assert.Less(robotBody.angularVelocity.magnitude, 0.001f);
        Assert.Less(targetBody.linearVelocity.magnitude, 0.001f);
        Assert.Less(targetBody.angularVelocity.magnitude, 0.001f);
        yield return null;
        Object.Destroy(target);
        Object.Destroy(robot);
    }

    private static SensorRig CreateSensorRig(string name)
    {
        GameObject root = new GameObject(name);
        root.transform.position = new Vector3(2000f, 100f, 2000f);
        Transform left = CreateAnchor(root.transform, "ObstacleIrLeftPoint", -0.6f, 0f);
        Transform center = CreateAnchor(root.transform, "ObstacleIrCenterPoint", 0f, 0f);
        Transform right = CreateAnchor(root.transform, "ObstacleIrRightPoint", 0.6f, 0f);
        Transform longRange = CreateAnchor(root.transform, "RotatingLongRangeIrPoint", 0f, 1f);
        Transform claw = CreateAnchor(root.transform, "TargetIrInClawPoint", 0f, 2f);
        VirtualSensors sensors = root.AddComponent<VirtualSensors>();
        sensors.ConfigureAnchors(left, center, right, longRange, claw);
        sensors.ConfigureNoise(0f, 0f, 0f);
        return new SensorRig(root, sensors, left, center, right, longRange, claw);
    }

    private static Transform CreateAnchor(
        Transform parent,
        string name,
        float x,
        float y)
    {
        Transform anchor = new GameObject(name).transform;
        anchor.SetParent(parent, false);
        anchor.localPosition = new Vector3(x, y, 0f);
        anchor.localRotation = Quaternion.identity;
        return anchor;
    }

    private static Transform CreateRigidChild(Transform parent, string name)
    {
        Transform child = new GameObject(name).transform;
        child.SetParent(parent, false);
        child.gameObject.AddComponent<Rigidbody>();
        return child;
    }

    private sealed class SensorRig
    {
        public readonly GameObject root;
        public readonly VirtualSensors sensors;
        public readonly Transform left;
        public readonly Transform center;
        public readonly Transform right;
        public readonly Transform longRange;
        public readonly Transform claw;

        public SensorRig(
            GameObject root,
            VirtualSensors sensors,
            Transform left,
            Transform center,
            Transform right,
            Transform longRange,
            Transform claw)
        {
            this.root = root;
            this.sensors = sensors;
            this.left = left;
            this.center = center;
            this.right = right;
            this.longRange = longRange;
            this.claw = claw;
        }
    }

}

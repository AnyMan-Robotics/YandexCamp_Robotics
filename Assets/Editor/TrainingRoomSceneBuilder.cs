using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class TrainingRoomSceneBuilder
{
    private const float RobotVisualImportScale = 0.185f;
    private const float TrainingRoomRootScale = 0.45f;

    [MenuItem("Robotics/Build Training Room 5x6m (stable 4x physics)")]
    public static void Build()
    {
        DestroyIfPresent("Cube");
        DestroyIfPresent("Rover Obstacle Course");
        DestroyIfPresent("Training Room 5x6m");

        EnsureFolder("Assets/Materials");
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ??
                        Shader.Find("Standard") ??
                        Shader.Find("Diffuse");
        Material floorMaterial = GetMaterial(
            "Assets/Materials/TrainingRoom_Floor.mat",
            new Color(0.32f, 0.38f, 0.43f), shader);
        Material wallMaterial = GetMaterial(
            "Assets/Materials/TrainingRoom_Walls.mat",
            new Color(0.16f, 0.35f, 0.48f), shader);
        Material obstacleMaterial = GetMaterial(
            "Assets/Materials/TrainingRoom_Obstacles.mat",
            new Color(0.95f, 0.48f, 0.12f), shader);
        Material accentMaterial = GetMaterial(
            "Assets/Materials/TrainingRoom_Accent.mat",
            new Color(0.12f, 0.67f, 0.58f), shader);

        int obstacleLayer = LayerMask.NameToLayer("Obstacle");
        GameObject room = new GameObject("Training Room 5x6m");
        Undo.RegisterCreatedObjectUndo(room, "Create scaled training room");
        room.transform.localScale = Vector3.one * TrainingRoomRootScale;

        float roomWidth = SimulationScale.ToUnity(
            SimulationScale.TrainingRoomWidthMeters);
        float roomLength = SimulationScale.ToUnity(
            SimulationScale.TrainingRoomLengthMeters);
        float floorThickness = SimulationScale.ToUnity(0.04f);
        float wallThickness = SimulationScale.ToUnity(0.08f);
        float wallHeight = SimulationScale.ToUnity(0.80f);

        GameObject floor = Create(
            PrimitiveType.Cube,
            "Floor 5x6m",
            new Vector3(0f, -floorThickness * 0.5f, 0f),
            new Vector3(roomWidth, floorThickness, roomLength),
            room.transform,
            0,
            floorMaterial);
        floor.isStatic = true;

        CreateWall(
            "Wall West",
            new Vector3(-roomWidth * 0.5f, wallHeight * 0.5f, 0f),
            new Vector3(wallThickness, wallHeight, roomLength),
            room.transform, obstacleLayer, wallMaterial);
        CreateWall(
            "Wall East",
            new Vector3(roomWidth * 0.5f, wallHeight * 0.5f, 0f),
            new Vector3(wallThickness, wallHeight, roomLength),
            room.transform, obstacleLayer, wallMaterial);
        CreateWall(
            "Wall South",
            new Vector3(0f, wallHeight * 0.5f, -roomLength * 0.5f),
            new Vector3(roomWidth, wallHeight, wallThickness),
            room.transform, obstacleLayer, wallMaterial);
        CreateWall(
            "Wall North",
            new Vector3(0f, wallHeight * 0.5f, roomLength * 0.5f),
            new Vector3(roomWidth, wallHeight, wallThickness),
            room.transform, obstacleLayer, wallMaterial);

        GameObject obstacleRoot = new GameObject("Randomized Obstacles");
        Undo.RegisterCreatedObjectUndo(obstacleRoot, "Create obstacle root");
        obstacleRoot.transform.SetParent(room.transform, false);

        CreateObstacle(
            PrimitiveType.Cube, "Partition A",
            new Vector3(-1.2f, 0.4f, 0.4f),
            new Vector3(0.8f, 0.8f, 0.16f),
            obstacleRoot.transform, obstacleLayer, wallMaterial);
        CreateObstacle(
            PrimitiveType.Cube, "Partition B",
            new Vector3(1.3f, 0.4f, 1.0f),
            new Vector3(0.16f, 0.8f, 0.8f),
            obstacleRoot.transform, obstacleLayer, wallMaterial);
        CreateObstacle(
            PrimitiveType.Cube, "Crate A",
            new Vector3(-1.5f, 0.25f, -0.8f),
            new Vector3(0.5f, 0.5f, 0.5f),
            obstacleRoot.transform, obstacleLayer, obstacleMaterial);
        CreateObstacle(
            PrimitiveType.Cube, "Crate B",
            new Vector3(1.5f, 0.22f, -0.7f),
            new Vector3(0.65f, 0.44f, 0.38f),
            obstacleRoot.transform, obstacleLayer, accentMaterial);
        CreateObstacle(
            PrimitiveType.Cylinder, "Pillar",
            new Vector3(-0.4f, 0.6f, 1.5f),
            new Vector3(0.30f, 0.60f, 0.30f),
            obstacleRoot.transform, obstacleLayer, obstacleMaterial);
        CreateObstacle(
            PrimitiveType.Cylinder, "Barrel",
            new Vector3(1.1f, 0.45f, 2.0f),
            new Vector3(0.32f, 0.45f, 0.32f),
            obstacleRoot.transform, obstacleLayer, accentMaterial);

        room.AddComponent<TrainingRoomRandomizer>();
        ConfigureRobot(room.transform);
        ConfigureBall(room.transform);

        Physics.SyncTransforms();
        EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
        EditorSceneManager.SaveOpenScenes();
        AssetDatabase.SaveAssets();
        Selection.activeGameObject = room;

        Debug.Log(
            "Built the compact training room with root scale " +
            TrainingRoomRootScale + ". Physical contracts remain in SI units.");
    }

    private static void ConfigureRobot(Transform room)
    {
        GameObject robot = GameObject.Find("Xiao-r GFS-X_1");
        if (robot == null)
        {
            Debug.LogWarning("Robot Xiao-r GFS-X_1 was not found.");
            return;
        }

        Undo.RecordObject(robot.transform, "Scale and place robot");
        robot.transform.localScale = Vector3.one * RobotVisualImportScale;
        float roomScale = GetHorizontalScale(room);
        Vector3 roomCenter = room != null ? room.position : Vector3.zero;
        robot.transform.SetPositionAndRotation(
            roomCenter + new Vector3(0f, SimulationScale.ToUnity(0.02f),
                SimulationScale.ToUnity(-2f) * roomScale),
            room != null ? room.rotation : Quaternion.identity);

        Rigidbody body = EnsureComponent<Rigidbody>(robot);
        body.mass = 2.5f;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        body.constraints |=
            RigidbodyConstraints.FreezeRotationX |
            RigidbodyConstraints.FreezeRotationZ;
        body.position = robot.transform.position;
        body.rotation = robot.transform.rotation;
        body.linearVelocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;

        BoxCollider box = EnsureComponent<BoxCollider>(robot);
        Vector3 lossy = robot.transform.lossyScale;
        box.size = new Vector3(
            SimulationScale.ToUnity(SimulationScale.RobotWidthMeters) / lossy.x,
            SimulationScale.ToUnity(SimulationScale.RobotBodyHeightMeters) / lossy.y,
            SimulationScale.ToUnity(SimulationScale.RobotLengthMeters) / lossy.z);
        box.center = new Vector3(0f, box.size.y * 0.5f, 0f);

        float widthUnity = SimulationScale.ToUnity(SimulationScale.RobotWidthMeters);
        float lengthUnity = SimulationScale.ToUnity(SimulationScale.RobotLengthMeters);
        float bodyHeightUnity = SimulationScale.ToUnity(
            SimulationScale.RobotBodyHeightMeters);
        float cameraHeightUnity = SimulationScale.ToUnity(
            SimulationScale.RobotBodyHeightMeters +
            SimulationScale.CameraExtraHeightMeters);
        float gripperLengthUnity = SimulationScale.ToUnity(
            SimulationScale.GripperLengthMeters);
        float ballRadiusUnity = SimulationScale.ToUnity(
            SimulationScale.TargetBallDiameterMeters * 0.5f);

        Transform center = EnsureWorldAnchor(
            robot.transform, "ObstacleIrCenterPoint",
            robot.transform.position +
            robot.transform.forward * (lengthUnity * 0.5f + 0.02f) +
            Vector3.up * SimulationScale.ToUnity(0.06f),
            robot.transform.rotation);
        Transform left = EnsureWorldAnchor(
            robot.transform, "ObstacleIrLeftPoint",
            robot.transform.position -
            robot.transform.right * (widthUnity * 0.5f + 0.02f) +
            robot.transform.forward * lengthUnity * 0.15f +
            Vector3.up * SimulationScale.ToUnity(0.06f),
            robot.transform.rotation * Quaternion.Euler(0f, -65f, 0f));
        Transform right = EnsureWorldAnchor(
            robot.transform, "ObstacleIrRightPoint",
            robot.transform.position +
            robot.transform.right * (widthUnity * 0.5f + 0.02f) +
            robot.transform.forward * lengthUnity * 0.15f +
            Vector3.up * SimulationScale.ToUnity(0.06f),
            robot.transform.rotation * Quaternion.Euler(0f, 65f, 0f));

        Transform head = EnsureWorldAnchor(
            robot.transform, "SensorHead",
            robot.transform.position + Vector3.up * cameraHeightUnity,
            robot.transform.rotation);
        EnsureComponent<RotatingSensorHead>(head.gameObject);

        Camera camera = robot.GetComponentInChildren<Camera>(true);
        if (camera != null)
        {
            camera.transform.SetParent(head, false);
            camera.transform.localPosition = Vector3.zero;
            camera.transform.localRotation = Quaternion.identity;
            EnsureComponent<SimulatedYoloCamera>(camera.gameObject);
        }

        Transform clawSensor = EnsureWorldAnchor(
            robot.transform, "TargetIrInClawPoint",
            robot.transform.position +
            robot.transform.forward *
            (lengthUnity * 0.5f + gripperLengthUnity * 0.88f) +
            Vector3.up * ballRadiusUnity,
            robot.transform.rotation);
        Transform hold = EnsureWorldAnchor(
            robot.transform, "HoldPoint",
            robot.transform.position +
            robot.transform.forward *
            (lengthUnity * 0.5f + gripperLengthUnity) +
            Vector3.up * ballRadiusUnity,
            robot.transform.rotation);

        TrackController tracks = EnsureComponent<TrackController>(robot);
        tracks.useKeyboardInput = false;
        VirtualSensors sensors = EnsureComponent<VirtualSensors>(robot);
        sensors.ConfigureAnchors(left, center, right, head, clawSensor);

        GripperController gripper = EnsureComponent<GripperController>(robot);
        gripper.sensors = sensors;
        gripper.holdPoint = hold;
        gripper.autoGrabWhenDetected = false;
        gripper.enableKeyboardTest = false;

        RoverArmController arm = EnsureComponent<RoverArmController>(robot);
        arm.fixedForwardMount = true;
        arm.enableKeyboardTest = false;

        EnsureComponent<RobotSafetyLimiter>(robot);
        EnsureComponent<UnityRobotInterface>(robot);
        EnsureComponent<DomainRandomizationController>(robot);
        EnsureComponent<RobotBrain>(robot);
        EnsureComponent<Unity.MLAgents.DecisionRequester>(robot);

        BehaviorParameters behavior = EnsureComponent<BehaviorParameters>(robot);
        behavior.BrainParameters.VectorObservationSize = RobotObservation.Size;
        behavior.BrainParameters.NumStackedVectorObservations = 4;
        behavior.BrainParameters.ActionSpec = ActionSpec.MakeContinuous(3);
        behavior.BehaviorName = "GFSXBallApproach-v1";

        EditorUtility.SetDirty(robot);
    }

    private static void ConfigureBall(Transform room)
    {
        GameObject ball = GameObject.Find("TargetBall");
        if (ball == null)
        {
            ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            ball.name = "TargetBall";
            ball.tag = "TargetBall";
        }

        float diameter = SimulationScale.ToUnity(
            SimulationScale.TargetBallDiameterMeters);
        Undo.RecordObject(ball.transform, "Scale target ball");
        ball.transform.localScale = Vector3.one * diameter;
        float roomScale = GetHorizontalScale(room);
        Vector3 roomCenter = room != null ? room.position : Vector3.zero;
        ball.transform.position = roomCenter + new Vector3(
            0f,
            diameter * 0.5f,
            SimulationScale.ToUnity(-0.8f) * roomScale);

        Rigidbody body = EnsureComponent<Rigidbody>(ball);
        body.mass = 0.057f;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        body.position = ball.transform.position;
        body.linearVelocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;
        EditorUtility.SetDirty(ball);
    }

    private static GameObject CreateObstacle(
        PrimitiveType type,
        string name,
        Vector3 metersPosition,
        Vector3 metersScale,
        Transform parent,
        int layer,
        Material material)
    {
        Vector3 position = SimulationScale.ToUnity(metersPosition);
        Vector3 scale = SimulationScale.ToUnity(metersScale);
        return Create(type, name, position, scale, parent, layer, material);
    }

    private static GameObject CreateWall(
        string name,
        Vector3 position,
        Vector3 scale,
        Transform parent,
        int layer,
        Material material)
    {
        GameObject wall = Create(
            PrimitiveType.Cube, name, position, scale, parent, layer, material);
        wall.isStatic = true;
        return wall;
    }

    private static GameObject Create(
        PrimitiveType type,
        string name,
        Vector3 position,
        Vector3 scale,
        Transform parent,
        int layer,
        Material material)
    {
        GameObject gameObject = GameObject.CreatePrimitive(type);
        Undo.RegisterCreatedObjectUndo(gameObject, "Create training room object");
        gameObject.name = name;
        gameObject.transform.SetParent(parent, false);
        gameObject.transform.localPosition = position;
        gameObject.transform.localScale = scale;
        gameObject.layer = layer;
        Renderer renderer = gameObject.GetComponent<Renderer>();
        if (renderer != null) renderer.sharedMaterial = material;
        return gameObject;
    }

    private static float GetHorizontalScale(Transform room)
    {
        if (room == null)
        {
            return 1f;
        }

        return Mathf.Max(
            0.0001f,
            Mathf.Min(
                Mathf.Abs(room.lossyScale.x),
                Mathf.Abs(room.lossyScale.z)));
    }

    private static Transform EnsureWorldAnchor(
        Transform parent,
        string name,
        Vector3 position,
        Quaternion rotation)
    {
        Transform anchor = parent.Find(name);
        if (anchor == null)
        {
            GameObject anchorObject = new GameObject(name);
            Undo.RegisterCreatedObjectUndo(anchorObject, "Create sensor anchor");
            anchor = anchorObject.transform;
            anchor.SetParent(parent, true);
        }

        anchor.SetPositionAndRotation(position, rotation);
        return anchor;
    }

    private static T EnsureComponent<T>(GameObject target)
        where T : Component
    {
        T component = target.GetComponent<T>();
        return component != null ? component : Undo.AddComponent<T>(target);
    }

    private static Material GetMaterial(
        string path,
        Color color,
        Shader shader)
    {
        Material material = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (material == null)
        {
            material = new Material(shader);
            AssetDatabase.CreateAsset(material, path);
        }

        material.color = color;
        EditorUtility.SetDirty(material);
        return material;
    }

    private static void EnsureFolder(string path)
    {
        if (!AssetDatabase.IsValidFolder(path))
        {
            AssetDatabase.CreateFolder("Assets", "Materials");
        }
    }

    private static void DestroyIfPresent(string name)
    {
        GameObject existing = GameObject.Find(name);
        if (existing != null)
        {
            Undo.DestroyObjectImmediate(existing);
        }
    }
}

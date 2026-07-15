using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

[InitializeOnLoad]
public static class DigitalTwinSceneSetup
{
    private const string RobotName = "Xiao-r GFS-X_1";
    private const string SceneName = "Vanya_Scene";
    private const string TargetBallTag = "TargetBall";

    static DigitalTwinSceneSetup()
    {
        EditorApplication.delayCall += TryAutoConfigure;
    }

    [MenuItem("Robotics/Configure GFS-X Digital Twin")]
    public static void ConfigureFromMenu()
    {
        ConfigureScene(true);
    }

    private static void TryAutoConfigure()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode || EditorApplication.isCompiling)
        {
            return;
        }

        Scene scene = SceneManager.GetActiveScene();
        if (scene.IsValid() && scene.name == SceneName)
        {
            ConfigureScene(false);
        }
    }

    private static void ConfigureScene(bool logResult)
    {
        Scene scene = SceneManager.GetActiveScene();
        GameObject robot = GameObject.Find(RobotName);

        if (!scene.IsValid() || robot == null)
        {
            if (logResult)
            {
                Debug.LogWarning($"Open {SceneName} and make sure {RobotName} exists before running setup.");
            }

            return;
        }

        bool changed = EnsureTag(TargetBallTag);

        Rigidbody body = robot.GetComponent<Rigidbody>();
        if (body == null)
        {
            body = robot.AddComponent<Rigidbody>();
            changed = true;
        }

        changed |= SetRigidbodyDefaults(body);

        BoxCollider box = robot.GetComponent<BoxCollider>();
        if (box == null)
        {
            box = robot.AddComponent<BoxCollider>();
            box.center = new Vector3(0f, 1f, 0f);
            box.size = new Vector3(3.91f, 2f, 3.19f);
            changed = true;
        }

        CapsuleCollider bumper = robot.GetComponent<CapsuleCollider>();
        if (bumper == null)
        {
            bumper = robot.AddComponent<CapsuleCollider>();
            bumper.direction = 0;
            bumper.center = new Vector3(0f, 0.45f, box.center.z + box.size.z * 0.5f);
            bumper.radius = 0.35f;
            bumper.height = Mathf.Max(0.7f, box.size.x - 0.4f);
            changed = true;
        }

        float frontZ = box.center.z + box.size.z * 0.5f + 0.05f;
        float sideX = box.size.x * 0.5f + 0.02f;
        float sensorY = Mathf.Max(0.25f, box.center.y * 0.65f);

        Transform center = EnsureAnchor(robot.transform, "CenterPoint", new Vector3(0f, sensorY, frontZ), Vector3.zero, ref changed);
        Transform left = EnsureAnchor(robot.transform, "LeftIRPoint", new Vector3(-sideX, sensorY, 0f), new Vector3(0f, -90f, 0f), ref changed);
        Transform right = EnsureAnchor(robot.transform, "RightIRPoint", new Vector3(sideX, sensorY, 0f), new Vector3(0f, 90f, 0f), ref changed);
        Transform gripper = EnsureAnchor(robot.transform, "GripperIRPoint", new Vector3(0f, sensorY * 0.8f, frontZ + 0.05f), Vector3.zero, ref changed);
        Transform hold = EnsureAnchor(robot.transform, "HoldPoint", new Vector3(0f, sensorY * 0.8f, frontZ + 0.11f), Vector3.zero, ref changed);

        TrackController trackController = robot.GetComponent<TrackController>();
        if (trackController == null)
        {
            trackController = robot.AddComponent<TrackController>();
            changed = true;
        }

        VirtualSensors sensors = robot.GetComponent<VirtualSensors>();
        if (sensors == null)
        {
            sensors = robot.AddComponent<VirtualSensors>();
            changed = true;
        }

        if (sensors.centerPoint != center || sensors.leftIRPoint != left || sensors.rightIRPoint != right || sensors.gripperIRPoint != gripper)
        {
            sensors.centerPoint = center;
            sensors.leftIRPoint = left;
            sensors.rightIRPoint = right;
            sensors.gripperIRPoint = gripper;
            changed = true;
        }

        GripperController gripperController = robot.GetComponent<GripperController>();
        if (gripperController == null)
        {
            gripperController = robot.AddComponent<GripperController>();
            changed = true;
        }

        if (gripperController.sensors != sensors || gripperController.holdPoint != hold)
        {
            gripperController.sensors = sensors;
            gripperController.holdPoint = hold;
            changed = true;
        }

        changed |= EnsureTargetBall(robot.transform);

        if (changed)
        {
            EditorUtility.SetDirty(robot);
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
        }

        if (logResult)
        {
            Debug.Log(changed
                ? "GFS-X digital twin configured and scene saved."
                : "GFS-X digital twin is already configured.");
        }
    }

    private static bool SetRigidbodyDefaults(Rigidbody body)
    {
        bool changed = false;
        RigidbodyConstraints constraints = body.constraints |
            RigidbodyConstraints.FreezeRotationX |
            RigidbodyConstraints.FreezeRotationZ;

        changed |= SetIfDifferent(body.mass, 2.5f, value => body.mass = value);
        changed |= SetIfDifferent(body.linearDamping, 8f, value => body.linearDamping = value);
        changed |= SetIfDifferent(body.angularDamping, 10f, value => body.angularDamping = value);

        if (body.constraints != constraints)
        {
            body.constraints = constraints;
            changed = true;
        }

        if (body.interpolation != RigidbodyInterpolation.Interpolate)
        {
            body.interpolation = RigidbodyInterpolation.Interpolate;
            changed = true;
        }

        if (body.collisionDetectionMode != CollisionDetectionMode.Continuous)
        {
            body.collisionDetectionMode = CollisionDetectionMode.Continuous;
            changed = true;
        }

        return changed;
    }

    private static bool SetIfDifferent(float current, float expected, System.Action<float> setter)
    {
        if (Mathf.Approximately(current, expected))
        {
            return false;
        }

        setter(expected);
        return true;
    }

    private static Transform EnsureAnchor(
        Transform parent,
        string name,
        Vector3 localPosition,
        Vector3 localEulerAngles,
        ref bool changed)
    {
        Transform anchor = parent.Find(name);
        if (anchor == null)
        {
            GameObject anchorObject = new GameObject(name);
            anchor = anchorObject.transform;
            anchor.SetParent(parent, false);
            anchor.localPosition = localPosition;
            anchor.localEulerAngles = localEulerAngles;
            changed = true;
        }

        return anchor;
    }

    private static bool EnsureTargetBall(Transform robot)
    {
        GameObject ball = GameObject.Find("TargetBall");
        if (ball != null)
        {
            if (ball.tag != TargetBallTag)
            {
                ball.tag = TargetBallTag;
                return true;
            }

            return false;
        }

        ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        ball.name = "TargetBall";
        ball.tag = TargetBallTag;
        ball.transform.localScale = Vector3.one * 0.04f;

        Vector3 position = robot.position + robot.forward * 0.8f;
        position.y = 0.52f;
        ball.transform.position = position;

        Rigidbody ballBody = ball.AddComponent<Rigidbody>();
        ballBody.mass = 0.02f;
        ballBody.interpolation = RigidbodyInterpolation.Interpolate;
        ballBody.collisionDetectionMode = CollisionDetectionMode.Continuous;
        return true;
    }

    private static bool EnsureTag(string tag)
    {
        SerializedObject tagManager = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
        SerializedProperty tags = tagManager.FindProperty("tags");

        for (int i = 0; i < tags.arraySize; i++)
        {
            if (tags.GetArrayElementAtIndex(i).stringValue == tag)
            {
                return false;
            }
        }

        tags.InsertArrayElementAtIndex(tags.arraySize);
        tags.GetArrayElementAtIndex(tags.arraySize - 1).stringValue = tag;
        tagManager.ApplyModifiedProperties();
        return true;
    }
}

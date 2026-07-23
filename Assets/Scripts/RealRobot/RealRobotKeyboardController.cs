using UnityEngine;
using UnityEngine.InputSystem;

namespace YandexCamp.Robotics.RealRobot
{
    [DisallowMultipleComponent]
    [RequireComponent(typeof(RealRobotControlHub))]
    public sealed class RealRobotKeyboardController : MonoBehaviour
    {
        [SerializeField] private RealRobotControlHub controlHub;
        [Header("Manual command scales")]
        [Range(0.05f, 1f)] [SerializeField] private float initialThrottleScale = 0.5f;
        [Range(0.05f, 1f)] [SerializeField] private float steeringScale = 1f;
        [Range(0.05f, 1f)] [SerializeField] private float cameraScale = 0.5f;
        [Tooltip("Normalized units/second at cameraScale=1 — the robot-side node expects a normalized " +
                 "target in [-1, 1], not degrees. RealRobotCommand.cameraAngle is now an absolute target " +
                 "(see RealRobotRosGateway.Update()), so this controller integrates the Q/E hold locally " +
                 "to keep the same rate-based manual-driving feel it always had.")]
        [Min(0.05f)] [SerializeField] private float cameraMaxSlewPerSecond = 1.5f;

        [Header("Throttle presets")]
        [Range(0.05f, 1f)] [SerializeField] private float slowThrottleScale = 0.5f;
        [Range(0.05f, 1f)] [SerializeField] private float mediumThrottleScale = 0.75f;
        [Range(0.05f, 1f)] [SerializeField] private float fastThrottleScale = 1f;

        public float CurrentThrottleScale { get; private set; }

        private void Awake()
        {
            controlHub ??= GetComponent<RealRobotControlHub>();
            CurrentThrottleScale = initialThrottleScale;
        }

        private void Update()
        {
            Keyboard keyboard = Keyboard.current;
            if (keyboard == null || controlHub == null)
            {
                return;
            }

            if (keyboard.f1Key.wasPressedThisFrame)
                controlHub.SetMode(RobotControlMode.Stopped);
            if (keyboard.f2Key.wasPressedThisFrame)
                controlHub.SetMode(RobotControlMode.Manual);
            if (keyboard.f3Key.wasPressedThisFrame)
                controlHub.SetMode(RobotControlMode.Inference);

            if (keyboard.spaceKey.wasPressedThisFrame)
                controlHub.SetEmergencyStop(true);
            if (keyboard.rKey.wasPressedThisFrame)
                controlHub.SetEmergencyStop(false);

            if (keyboard.cKey.wasPressedThisFrame)
                controlHub.Gateway?.CenterCamera();

            if (keyboard.digit1Key.wasPressedThisFrame)
                SetThrottleScale(slowThrottleScale, "slow");
            if (keyboard.digit2Key.wasPressedThisFrame)
                SetThrottleScale(mediumThrottleScale, "medium");
            if (keyboard.digit3Key.wasPressedThisFrame)
                SetThrottleScale(fastThrottleScale, "fast");

            if (controlHub.Mode != RobotControlMode.Manual || controlHub.EmergencyStopActive)
            {
                return;
            }

            float throttle = ReadPair(keyboard.wKey.isPressed, keyboard.sKey.isPressed) * CurrentThrottleScale;
            float steering = ReadPair(keyboard.dKey.isPressed, keyboard.aKey.isPressed) * steeringScale;

            // Клавиатура по-прежнему рулит камерой в rate-режиме (интуитивнее для оператора,
            // держим Q/E — камера едет), хотя канал команды теперь несёт абсолютный угол
            // (см. RealRobotCommand.cameraAngle/RealRobotRosGateway.Update()) — интегрируем сами,
            // читая текущее положение камеры как базу перед отправкой.
            float cameraDelta = ReadPair(keyboard.eKey.isPressed, keyboard.qKey.isPressed) *
                cameraScale * cameraMaxSlewPerSecond * Time.deltaTime;
            float cameraTarget = controlHub.Gateway != null
                ? Mathf.Clamp(controlHub.Gateway.CameraYawNormalized + cameraDelta, -1f, 1f)
                : 0f;

            RobotArmCommand arm = RobotArmCommand.None;
            if (keyboard.oKey.wasPressedThisFrame)
                arm = RobotArmCommand.OpenAndLower;
            if (keyboard.pKey.wasPressedThisFrame)
                arm = RobotArmCommand.CloseAndRaise;

            controlHub.SubmitManual(new RealRobotCommand(
                throttle,
                steering,
                cameraTarget,
                arm));
        }

        private static float ReadPair(bool positive, bool negative) =>
            (positive ? 1f : 0f) - (negative ? 1f : 0f);

        private void SetThrottleScale(float value, string label)
        {
            CurrentThrottleScale = Mathf.Clamp(value, 0.05f, 1f);
            float physicalSpeed = controlHub != null && controlHub.Gateway != null
                ? CurrentThrottleScale * controlHub.Gateway.MaximumLinearMetersPerSecond
                : 0f;
            Debug.Log(
                $"[RealRobot][ManualSpeed] {label}: command={CurrentThrottleScale:F2}, " +
                $"linear={physicalSpeed:F3} m/s",
                this);
        }

        private void OnValidate()
        {
            initialThrottleScale = Mathf.Clamp(initialThrottleScale, 0.05f, 1f);
            steeringScale = Mathf.Clamp(steeringScale, 0.05f, 1f);
            cameraScale = Mathf.Clamp(cameraScale, 0.05f, 1f);
            cameraMaxSlewPerSecond = Mathf.Max(0.05f, cameraMaxSlewPerSecond);
            slowThrottleScale = Mathf.Clamp(slowThrottleScale, 0.05f, 1f);
            mediumThrottleScale = Mathf.Clamp(mediumThrottleScale, 0.05f, 1f);
            fastThrottleScale = Mathf.Clamp(fastThrottleScale, 0.05f, 1f);
        }
    }
}

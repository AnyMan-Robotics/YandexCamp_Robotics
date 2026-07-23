using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    public sealed class RealRobotDebugHud : MonoBehaviour
    {
        [SerializeField] private RealRobotControlHub controlHub;
        [SerializeField] private RealRobotRosGateway gateway;
        [SerializeField] private RealYoloReceiver yolo;
        [SerializeField] private RealRobotKeyboardController keyboardController;
        [SerializeField] private bool visible = true;

        private void Awake()
        {
            controlHub ??= GetComponent<RealRobotControlHub>();
            gateway ??= GetComponent<RealRobotRosGateway>();
            yolo ??= GetComponent<RealYoloReceiver>();
            keyboardController ??= GetComponent<RealRobotKeyboardController>();
        }

        private void OnGUI()
        {
            if (!visible || gateway == null)
            {
                return;
            }

            RealSensorSnapshot s = gateway.LatestSensors;
            RealRobotCommand c = controlHub != null
                ? controlHub.LastAppliedCommand
                : RealRobotCommand.Stop;
            string text =
                $"MODE: {controlHub?.Mode}   E-STOP: {controlHub?.EmergencyStopActive}\n" +
                $"ROS sensors fresh: {gateway.SensorsAreFresh()}   " +
                $"ROS connection error: {gateway.HasConnectionError}   " +
                $"ROS thread alive: {gateway.HasConnectionThread}\n" +
                $"US: {s.ultrasonicMeters:F2} m ({s.ultrasonicNormalized:F3})\n" +
                $"IR left/right/gripper: {(s.leftIrObstacle ? 1 : 0)} / " +
                $"{(s.rightIrObstacle ? 1 : 0)} / {(s.gripperIrActive ? 1 : 0)}\n" +
                $"YOLO visible/rawX/modelX/dist: {yolo?.BallVisible} / " +
                $"{yolo?.RawHorizontalAngle:F3} / {yolo?.HorizontalAngle:F3} / " +
                $"{yolo?.NormalizedDistance:F3}   class={yolo?.ClassName}({yolo?.ClassId})\n" +
                $"Command gas/steer/camera: {c.throttle:F2} / {c.steering:F2} / {c.cameraAngle:F2}\n" +
                $"Target linear/angular: {c.throttle * gateway.MaximumLinearMetersPerSecond:F3} m/s / " +
                $"{c.steering * gateway.MaximumAngularRadiansPerSecond * gateway.TurnSensitivity:F3} rad/s\n" +
                $"Published linear/angular: {gateway.LastPublishedLinearMetersPerSecond:F3} m/s / " +
                $"{gateway.LastPublishedAngularRadiansPerSecond:F3} rad/s\n" +
                $"Robot PWM left/right: {gateway.LastLeftMotorPwm:F1} / {gateway.LastRightMotorPwm:F1}\n" +
                $"Manual throttle scale: {keyboardController?.CurrentThrottleScale:F2}\n" +
                $"Camera yaw: {gateway.CameraYawNormalized:F2}   Arm: {gateway.CurrentArmState}\n\n" +
                "F1 Stop | F2 Manual | F3 ML | Space E-STOP | R Release\n" +
                "WASD drive | 1/2/3 speed | Q/E camera | C center | O open+lower | P close+raise";

            GUI.Box(new Rect(10f, 10f, 650f, 295f), text);
        }
    }
}

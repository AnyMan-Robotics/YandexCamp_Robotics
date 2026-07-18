using System;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    public enum RobotControlMode
    {
        Stopped,
        Manual,
        Inference
    }

    public enum RobotArmCommand
    {
        None = 0,
        OpenAndLower = 1,
        CloseAndRaise = 2
    }

    [Serializable]
    public struct RealRobotCommand
    {
        [Range(-1f, 1f)] public float throttle;
        [Range(-1f, 1f)] public float steering;
        [Range(-1f, 1f)] public float cameraVelocity;
        public RobotArmCommand armCommand;

        public RealRobotCommand(
            float throttle,
            float steering,
            float cameraVelocity,
            RobotArmCommand armCommand = RobotArmCommand.None)
        {
            this.throttle = Mathf.Clamp(throttle, -1f, 1f);
            this.steering = Mathf.Clamp(steering, -1f, 1f);
            this.cameraVelocity = Mathf.Clamp(cameraVelocity, -1f, 1f);
            this.armCommand = armCommand;
        }

        public static RealRobotCommand Stop =>
            new RealRobotCommand(0f, 0f, 0f);
    }

    [Serializable]
    public struct RealSensorSnapshot
    {
        public double receivedAtSeconds;
        public float ultrasonicMeters;
        public float ultrasonicNormalized;
        public bool leftIrObstacle;
        public bool rightIrObstacle;
        public bool gripperIrActive;
        public bool valid;
    }
}

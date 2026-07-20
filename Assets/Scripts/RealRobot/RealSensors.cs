using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    // Зеркало VirtualSensors.cs (симуляция) на стороне реального робота: тот же публичный API
    // (USNormalized/LeftIRObstacle/RightIRObstacle/GripperHasBall), но значения берутся из
    // RealRobotRosGateway вместо Raycast'ов. При недоступности/устаревании ROS-телеметрии
    // отдаёт безопасные дефолты (US=1 — "чисто", ИК=false — "нет препятствия/мяча"), поэтому
    // вызывающему коду (RealRobotAgent) не нужно самому знать про протухание ROS-данных —
    // ровно как VirtualSensors ему не нужно знать про Raycast'ы.
    [DisallowMultipleComponent]
    public sealed class RealSensors : MonoBehaviour
    {
        [SerializeField] private RealRobotRosGateway gateway;

        public bool AreFresh => gateway != null && gateway.SensorsAreFresh();
        public float USNormalized => AreFresh ? gateway.LatestSensors.ultrasonicNormalized : 1f;
        public bool LeftIRObstacle => AreFresh && gateway.LatestSensors.leftIrObstacle;
        public bool RightIRObstacle => AreFresh && gateway.LatestSensors.rightIrObstacle;
        public bool GripperHasBall => AreFresh && gateway.LatestSensors.gripperIrActive;

        private void Awake()
        {
            gateway ??= GetComponent<RealRobotRosGateway>();
        }
    }
}

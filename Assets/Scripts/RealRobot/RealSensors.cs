using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    // Зеркало VirtualSensors.cs (симуляция) на стороне реального робота: тот же публичный API
    // (USNormalized/LeftIRObstacle/RightIRObstacle/GripperHasBall), но значения берутся из
    // RealRobotRosGateway вместо Raycast'ов. При устаревании ROS-телеметрии (ping/Wi-Fi моргнул)
    // отдаём последнее РЕАЛЬНО полученное значение, а не синтетический дефолт "всё чисто" — иначе
    // на каждую сетевую заминку модель на пару тактов видела бы выдуманное "препятствий нет, мяча
    // нет" вместо истинного последнего известного состояния. Safe-дефолты (US=1, ИК=false)
    // остаются только для момента ДО первого когда-либо полученного сообщения (LatestSensors.valid
    // == false) — держать "последнее" значение до этого момента попросту нечего.
    // Отдельно от этого — RealRobotControlHub.ApplySafety() всё равно останавливает привод при
    // протухшей телеметрии через gateway.SensorsAreFresh(), это не отменяется.
    [DisallowMultipleComponent]
    public sealed class RealSensors : MonoBehaviour
    {
        [SerializeField] private RealRobotRosGateway gateway;

        public bool AreFresh => gateway != null && gateway.SensorsAreFresh();
        private bool HasEverReceived => gateway != null && gateway.LatestSensors.valid;
        public float USNormalized => HasEverReceived ? gateway.LatestSensors.ultrasonicNormalized : 1f;
        public bool LeftIRObstacle => HasEverReceived && gateway.LatestSensors.leftIrObstacle;
        public bool RightIRObstacle => HasEverReceived && gateway.LatestSensors.rightIrObstacle;
        public bool GripperHasBall => HasEverReceived && gateway.LatestSensors.gripperIrActive;

        private void Awake()
        {
            gateway ??= GetComponent<RealRobotRosGateway>();
        }
    }
}

using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

namespace YandexCamp.Robotics.RealRobot
{
    [DisallowMultipleComponent]
    public sealed class RealYoloReceiver : MonoBehaviour
    {
        [Serializable]
        private sealed class YoloPacket
        {
            public float angle;
            public float distance;
            public float sees;
            public float conf;
            public float w;
            public float h;
        }

        [SerializeField] private int udpPort = 5005;
        [Min(0.05f)] [SerializeField] private float freshnessSeconds = 0.30f;
        [Tooltip("YOLO packet.distance is bbox height/image height: larger means closer.")]
        [SerializeField] private bool distanceFieldIsCloseness = true;
        [Range(0f, 1f)] [SerializeField] private float farBoundingBoxRatio = 0.02f;
        [Range(0f, 1f)] [SerializeField] private float nearBoundingBoxRatio = 0.35f;
        [SerializeField] private bool invertHorizontalAngle;
        [SerializeField] private bool logPackets;
        [Min(0.2f)] [SerializeField] private float logIntervalSeconds = 0.5f;
        [SerializeField] private bool writePacketCsv = true;
        [SerializeField] private string csvFileName = "real_robot_yolo.csv";

        public bool BallVisible => packetSaysVisible && IsFresh;
        public bool IsFresh => hasPacket &&
            Time.realtimeSinceStartupAsDouble - lastPacketTime <= freshnessSeconds;
        public float RawHorizontalAngle { get; private set; }
        public float HorizontalAngle { get; private set; }
        public float NormalizedDistance { get; private set; } = 1f;
        public float Confidence { get; private set; }
        public double LastPacketTime => lastPacketTime;
        public string PacketLogPath { get; private set; }

        private readonly ConcurrentQueue<YoloPacket> queue = new ConcurrentQueue<YoloPacket>();
        private Thread listenerThread;
        private UdpClient udpClient;
        private volatile bool running;
        private bool hasPacket;
        private bool packetSaysVisible;
        private double lastPacketTime;
        private float nextLogTime;
        private StreamWriter csvWriter;

        private void OnEnable()
        {
            OpenCsv();
            running = true;
            listenerThread = new Thread(ListenLoop)
            {
                IsBackground = true,
                Name = "RealRobot YOLO UDP"
            };
            listenerThread.Start();
        }

        private void Update()
        {
            YoloPacket newest = null;
            while (queue.TryDequeue(out YoloPacket packet))
            {
                newest = packet;
            }

            if (newest == null)
            {
                return;
            }

            hasPacket = true;
            lastPacketTime = Time.realtimeSinceStartupAsDouble;
            packetSaysVisible = newest.sees >= 0.5f;
            RawHorizontalAngle = newest.angle;
            float direction = invertHorizontalAngle
                ? -RawHorizontalAngle
                : RawHorizontalAngle;
            HorizontalAngle = packetSaysVisible ? Mathf.Clamp(direction, -1f, 1f) : 0f;
            Confidence = packetSaysVisible ? Mathf.Clamp01(newest.conf) : 0f;

            if (!packetSaysVisible)
            {
                NormalizedDistance = 1f;
            }
            else if (distanceFieldIsCloseness)
            {
                // Match simulation: 0 = near, 1 = far.
                NormalizedDistance = Mathf.InverseLerp(
                    nearBoundingBoxRatio,
                    farBoundingBoxRatio,
                    Mathf.Clamp01(newest.distance));
            }
            else
            {
                NormalizedDistance = Mathf.Clamp01(newest.distance);
            }

            if (logPackets && Time.unscaledTime >= nextLogTime)
            {
                Debug.Log(
                    $"[RealRobot][YOLO] visible={BallVisible} x={HorizontalAngle:F3} " +
                    $"rawX={RawHorizontalAngle:F3} distance={NormalizedDistance:F3} " +
                    $"conf={Confidence:F3}",
                    this);
                nextLogTime = Time.unscaledTime + logIntervalSeconds;
            }

            WritePacketCsv(newest);
        }

        private void ListenLoop()
        {
            try
            {
                udpClient = new UdpClient(udpPort);
                udpClient.Client.ReceiveTimeout = 250;
                if (!running)
                {
                    // OnDisable() already ran and closed a still-null udpClient before this
                    // thread reached the bind above — close it ourselves so the port isn't
                    // left open for the process lifetime.
                    udpClient.Close();
                    udpClient = null;
                    return;
                }

                IPEndPoint endpoint = new IPEndPoint(IPAddress.Any, 0);
                while (running)
                {
                    try
                    {
                        byte[] bytes = udpClient.Receive(ref endpoint);
                        string json = Encoding.UTF8.GetString(bytes);
                        YoloPacket packet = JsonUtility.FromJson<YoloPacket>(json);
                        if (packet != null)
                        {
                            queue.Enqueue(packet);
                        }
                    }
                    catch (SocketException exception)
                    {
                        if (exception.SocketErrorCode != SocketError.TimedOut && running)
                        {
                            Debug.LogWarning($"[RealRobot][YOLO] UDP: {exception.Message}");
                        }
                    }
                }
            }
            catch (Exception exception)
            {
                if (running)
                {
                    Debug.LogError($"[RealRobot][YOLO] Listener failed: {exception.Message}");
                }
            }
        }

        private void OnDisable()
        {
            running = false;
            udpClient?.Close();
            udpClient = null;
            if (listenerThread != null && listenerThread.IsAlive)
            {
                listenerThread.Join(300);
            }
            listenerThread = null;
            csvWriter?.Dispose();
            csvWriter = null;
        }

        private void OpenCsv()
        {
            if (!writePacketCsv)
            {
                return;
            }

            try
            {
                PacketLogPath = Path.Combine(Application.persistentDataPath, csvFileName);
                bool needsHeader = !File.Exists(PacketLogPath) ||
                                   new FileInfo(PacketLogPath).Length == 0;
                csvWriter = new StreamWriter(PacketLogPath, append: true)
                {
                    AutoFlush = true
                };
                if (needsHeader)
                {
                    csvWriter.WriteLine(
                        "unity_time_s,sees,raw_angle,processed_angle,raw_distance," +
                        "processed_distance,confidence,bbox_w,bbox_h");
                }
                Debug.Log($"[RealRobot] YOLO CSV: {PacketLogPath}", this);
            }
            catch (Exception exception)
            {
                Debug.LogWarning($"[RealRobot] Cannot open YOLO CSV: {exception.Message}", this);
                csvWriter = null;
            }
        }

        private void WritePacketCsv(YoloPacket packet)
        {
            if (csvWriter == null || packet == null)
            {
                return;
            }

            csvWriter.WriteLine(string.Format(
                CultureInfo.InvariantCulture,
                "{0:F6},{1},{2:F5},{3:F5},{4:F5},{5:F5},{6:F5},{7:F5},{8:F5}",
                lastPacketTime,
                packet.sees >= 0.5f ? 1 : 0,
                packet.angle,
                HorizontalAngle,
                packet.distance,
                NormalizedDistance,
                packet.conf,
                packet.w,
                packet.h));
        }

        private void OnValidate()
        {
            udpPort = Mathf.Max(1, udpPort);
            freshnessSeconds = Mathf.Max(0.05f, freshnessSeconds);
            nearBoundingBoxRatio = Mathf.Max(nearBoundingBoxRatio, farBoundingBoxRatio + 0.001f);
            logIntervalSeconds = Mathf.Max(0.2f, logIntervalSeconds);
        }
    }
}

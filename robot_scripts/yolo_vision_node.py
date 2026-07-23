import json
import socket
import threading
import time
from collections import deque
from typing import Any, Optional

import cv2
from ultralytics import YOLO

# distance 20 cm
# detections=8, size=54.8x51.9px, area=2844.2px², normalized=0.1714x0.2161
# distance 35 cm
# detections=9, size=37.7x34.8px, area=1310.0px², normalized=0.1177x0.1449
# distance 50 cm
# detections=9, size=25.3x25.5px, area=646.8px², normalized=0.0791x0.1064
# distance 60 cm
# detections=9, size=21.4x21.9px, area=468.6px², normalized=0.0669x0.0913
# distance 80 cm
# detections=9, size=17.0x16.7px, area=284.0px², normalized=0.0530x0.0697

# ============================================================
# КАМЕРА
# ============================================================

STREAM_URL = "http://192.168.2.156:8080/"

FRAME_WIDTH = 320
FRAME_HEIGHT = 240

# Размер входа YOLO.
IMAGE_SIZE = 1024

# ============================================================
# МОДЕЛЬ И КЛАССЫ
# ============================================================

# MODEL_NAME = "yolo_models/onnx_vino/onnx26/best_int8.onnx"
MODEL_NAME = "yolo_models/best_detect.pt"
CONFIDENCE = 0.20

EXPECTED_CLASS_DICTIONARY = {
    0: "ball",
    1: "cube",
    2: "robot-claw",
}

# Объекты, которые требуется искать.
TARGET_CLASS_NAMES = {
    "ball",
}

TARGET_CLASS_IDS: list[int] = []

# Лочит доступ к TARGET_CLASS_NAMES/TARGET_CLASS_IDS — их читает основной цикл (каждый кадр, см.
# get_target_class_ids()) и пишет поток command_listener_loop() (по команде смены цели от Unity).
target_lock = threading.Lock()

# Заполняется в main() сразу после загрузки модели — нужен command_listener_loop(), чтобы
# провалидировать присланное имя класса и пересчитать TARGET_CLASS_IDS.
model_classes: dict[int, str] = {}


# ============================================================
# ОЦЕНКА ДИСТАНЦИИ ДО МЯЧА
# ============================================================

# Калибровочные измерения из комментариев в начале файла.
# Для каждого расстояния используем эффективный размер bbox:
# sqrt(width * height). Это позволяет учитывать одновременно
# ширину и высоту рамки и немного снижает влияние изменения
# ее пропорций.
#
# Расстояния в калибровке заданы в сантиметрах.
DISTANCE_CALIBRATION: list[tuple[float, float]] = [
    ((54.8 * 51.9) ** 0.5, 20.0),
    ((37.7 * 34.8) ** 0.5, 35.0),
    ((25.3 * 25.5) ** 0.5, 50.0),
    ((21.4 * 21.9) ** 0.5, 60.0),
    ((17.0 * 16.7) ** 0.5, 80.0),
]


def estimate_target_distance_for_json(
    box_width: float,
    box_height: float,
) -> float:
    """
    Оценивает расстояние до мяча по размеру bounding box.

    Между ближайшими калибровочными точками используется
    линейная интерполяция. За пределами измеренного диапазона
    используется линейная экстраполяция по двум ближайшим
    крайним точкам.

    В UDP JSON поле `distance` должно содержать расстояние
    в метрах, дополнительно деленное на 2.
    """
    if box_width <= 0.0 or box_height <= 0.0:
        return 0.0

    effective_size = (box_width * box_height) ** 0.5

    # Для удобства интерполяции сортируем по возрастанию
    # эффективного размера bbox. При увеличении bbox реальное
    # расстояние до мяча уменьшается.
    calibration = sorted(DISTANCE_CALIBRATION)

    if effective_size <= calibration[0][0]:
        left = calibration[0]
        right = calibration[1]
    elif effective_size >= calibration[-1][0]:
        left = calibration[-2]
        right = calibration[-1]
    else:
        left = calibration[0]
        right = calibration[1]

        for index in range(len(calibration) - 1):
            candidate_left = calibration[index]
            candidate_right = calibration[index + 1]

            if (
                candidate_left[0]
                <= effective_size
                <= candidate_right[0]
            ):
                left = candidate_left
                right = candidate_right
                break

    left_size, left_distance_cm = left
    right_size, right_distance_cm = right

    size_span = right_size - left_size

    if abs(size_span) < 1e-9:
        distance_cm = left_distance_cm
    else:
        interpolation_factor = (
            (effective_size - left_size)
            / size_span
        )

        distance_cm = (
            left_distance_cm
            + interpolation_factor
            * (right_distance_cm - left_distance_cm)
        )

    # Экстраполяция для очень большого bbox теоретически может
    # дать отрицательное значение. Физически это невозможно.
    distance_cm = max(0.0, distance_cm)

    distance_meters = distance_cm / 100.0

    # По протоколу в JSON отправляется расстояние в метрах / 2.
    return distance_meters / 2.0


# ============================================================
# УСРЕДНЕНИЕ BOUNDING BOX
# ============================================================

# Размер временного окна для подписи возле рамки.
BOX_AVERAGING_WINDOW_SECONDS = 0.5

# Частота обновления подписи возле рамки.
BOX_OVERLAY_UPDATE_INTERVAL_SECONDS = 0.5

# Частота вывода статистики в консоль.
BOX_LOG_INTERVAL_SECONDS = 2.0


# ============================================================
# UDP
# ============================================================

UDP_IP = "127.0.0.1"
UDP_PORT = 5005

udp_socket = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM,
)


# ============================================================
# UDP-КОМАНДЫ ОТ UNITY (СМЕНА ЦЕЛИ)
# ============================================================

# Отдельный порт от исходящего потока детекций (UDP_PORT=5005) — это входящий канал: Unity шлёт
# сюда {"target": "<имя класса>"} (например, сразу после того как гриппер подтвердил захват мяча,
# чтобы переключить поиск на кубик), см. RealYoloReceiver.SendTargetClassCommand() на стороне Unity.
CMD_UDP_PORT = 5006


def set_target_class(class_name: str) -> None:
    """
    Переключает цель поиска на класс `class_name` (должен присутствовать в словаре классов
    модели). Вызывается из command_listener_loop() по команде от Unity. Идемпотентно — если
    цель уже совпадает, ничего не меняется, кроме отсутствия лишнего лога.
    """
    global TARGET_CLASS_NAMES, TARGET_CLASS_IDS

    with target_lock:
        if TARGET_CLASS_NAMES == {class_name}:
            return

        if class_name not in model_classes.values():
            print(
                f"[YOLO][CMD] Неизвестный класс '{class_name}', "
                f"игнорирую. Известные классы: {list(model_classes.values())}"
            )
            return

        TARGET_CLASS_NAMES = {class_name}
        TARGET_CLASS_IDS = resolve_target_class_ids(model_classes)

    print(f"[YOLO][CMD] Цель переключена на '{class_name}' (id={TARGET_CLASS_IDS})")


def get_target_class_ids() -> list[int]:
    with target_lock:
        return list(TARGET_CLASS_IDS)


def command_listener_loop() -> None:
    command_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    command_socket.bind((UDP_IP, CMD_UDP_PORT))
    command_socket.settimeout(0.5)

    print(f"[UDP][CMD] Слушаю команды смены цели на {UDP_IP}:{CMD_UDP_PORT}")

    while not stop_event.is_set():
        try:
            data, _ = command_socket.recvfrom(1024)
        except socket.timeout:
            continue
        except OSError as error:
            if not stop_event.is_set():
                print(f"[UDP][CMD] Ошибка приёма: {error}")
            continue

        try:
            command = json.loads(data.decode("utf-8"))
            class_name = str(command["target"])
        except (json.JSONDecodeError, KeyError, ValueError) as error:
            print(f"[UDP][CMD] Некорректная команда: {error}")
            continue

        set_target_class(class_name)

    command_socket.close()


# ============================================================
# ОТОБРАЖЕНИЕ
# ============================================================

SHOW_WINDOW = True
WINDOW_NAME = "GFS-X YOLO Vision 320x240"


# ============================================================
# ОБЩИЕ ПЕРЕМЕННЫЕ
# ============================================================

latest_frame: Optional[Any] = None

frame_lock = threading.Lock()
stop_event = threading.Event()


# ============================================================
# ПАМЯТЬ ТРЕКЕРА (кратковременное удержание последней позиции мяча)
# ============================================================

# Если на текущем кадре свежей детекции нет, но мяч был виден совсем недавно (не позже этого
# окна) — продолжаем сообщать последнюю известную рамку вместо мгновенного sees=False. Реальная
# детекция фликерит по отдельным кадрам (смаз при повороте, засветка, доля секунды заслонки
# клешнёй/препятствием), а каждый sees=False на стороне Unity сбрасывает
# timeSinceLastSeen/searchHeadingAccum (см. RobotBrain.FixedUpdate()/RealRobotBrain.FixedUpdate()
# в Assets/Scripts) — без этой памяти единичный пропущенный кадр выглядел бы для политики как
# полная потеря мяча из вида. Полная потеря камеры (см. ветку `frame is None` ниже) сознательно
# НЕ проходит через эту память — это отдельный отказ, о котором нужно сообщать немедленно.
TRACKER_MEMORY_TIMEOUT_SECONDS = 0.8

last_seen_detection: Optional[dict[str, Any]] = None
last_seen_time: float = 0.0


# ============================================================
# СТАТИСТИКА BOUNDING BOX
# ============================================================

class BoundingBoxStatistics:
    """
    Собирает два типа статистики:

    1. Короткое скользящее окно для отображения возле рамки.
    2. Статистику за более длинный интервал для вывода в консоль.
    """

    def __init__(
        self,
        averaging_window: float,
        overlay_update_interval: float,
        log_interval: float,
    ) -> None:
        self.averaging_window = averaging_window
        self.overlay_update_interval = overlay_update_interval
        self.log_interval = log_interval

        # Элементы:
        # (timestamp, width, height, area)
        self.window_samples = deque()

        self.overlay_average: Optional[dict[str, float]] = None

        self.log_width_sum = 0.0
        self.log_height_sum = 0.0
        self.log_area_sum = 0.0
        self.log_detection_count = 0

        now = time.perf_counter()

        self.last_overlay_update = now
        self.last_log_time = now

    def add_detection(
        self,
        timestamp: float,
        width: float,
        height: float,
    ) -> None:
        area = width * height

        self.window_samples.append(
            (
                timestamp,
                width,
                height,
                area,
            )
        )

        self.log_width_sum += width
        self.log_height_sum += height
        self.log_area_sum += area
        self.log_detection_count += 1

    def update(self, timestamp: float) -> None:
        self._remove_old_samples(timestamp)

        if (
            timestamp - self.last_overlay_update
            >= self.overlay_update_interval
        ):
            self._update_overlay_average()
            self.last_overlay_update = timestamp

        if timestamp - self.last_log_time >= self.log_interval:
            self._print_log_average()
            self._reset_log_statistics()

            self.last_log_time = timestamp

    def _remove_old_samples(self, timestamp: float) -> None:
        oldest_allowed_time = timestamp - self.averaging_window

        while (
            self.window_samples
            and self.window_samples[0][0] < oldest_allowed_time
        ):
            self.window_samples.popleft()

    def _update_overlay_average(self) -> None:
        if not self.window_samples:
            self.overlay_average = None
            return

        sample_count = len(self.window_samples)

        average_width = (
            sum(sample[1] for sample in self.window_samples)
            / sample_count
        )

        average_height = (
            sum(sample[2] for sample in self.window_samples)
            / sample_count
        )

        average_area = (
            sum(sample[3] for sample in self.window_samples)
            / sample_count
        )

        self.overlay_average = {
            "width": average_width,
            "height": average_height,
            "area": average_area,
            "width_norm": average_width / FRAME_WIDTH,
            "height_norm": average_height / FRAME_HEIGHT,
            "samples": float(sample_count),
        }

    def _print_log_average(self) -> None:
        interval = self.log_interval

        if self.log_detection_count == 0:
            print(
                f"[BBox AVG {interval:.1f}s] "
                "мяч не обнаружен, измерений нет"
            )
            return

        average_width = (
            self.log_width_sum
            / self.log_detection_count
        )

        average_height = (
            self.log_height_sum
            / self.log_detection_count
        )

        average_area = (
            self.log_area_sum
            / self.log_detection_count
        )

        width_normalized = average_width / FRAME_WIDTH
        height_normalized = average_height / FRAME_HEIGHT

        print(
            f"[BBox AVG {interval:.1f}s] "
            f"detections={self.log_detection_count}, "
            f"size={average_width:.1f}x{average_height:.1f}px, "
            f"area={average_area:.1f}px², "
            f"normalized="
            f"{width_normalized:.4f}x{height_normalized:.4f}"
        )

    def _reset_log_statistics(self) -> None:
        self.log_width_sum = 0.0
        self.log_height_sum = 0.0
        self.log_area_sum = 0.0
        self.log_detection_count = 0


bbox_statistics = BoundingBoxStatistics(
    averaging_window=BOX_AVERAGING_WINDOW_SECONDS,
    overlay_update_interval=BOX_OVERLAY_UPDATE_INTERVAL_SECONDS,
    log_interval=BOX_LOG_INTERVAL_SECONDS,
)


# ============================================================
# КЛАССЫ МОДЕЛИ
# ============================================================

def normalize_class_dictionary(
    model_names: Any,
) -> dict[int, str]:
    if isinstance(model_names, dict):
        return {
            int(class_id): str(class_name)
            for class_id, class_name in model_names.items()
        }

    if isinstance(model_names, list):
        return {
            class_id: str(class_name)
            for class_id, class_name
            in enumerate(model_names)
        }

    raise TypeError(
        f"Неизвестный формат model.names: {type(model_names)}"
    )


def resolve_target_class_ids(
    model_classes: dict[int, str],
) -> list[int]:
    target_ids = [
        class_id
        for class_id, class_name in model_classes.items()
        if class_name in TARGET_CLASS_NAMES
    ]

    missing_classes = TARGET_CLASS_NAMES.difference(
        model_classes.values()
    )

    if missing_classes:
        raise ValueError(
            "В модели отсутствуют целевые классы: "
            + ", ".join(sorted(missing_classes))
        )

    return target_ids


def print_class_information(
    model_classes: dict[int, str],
) -> None:
    print("[YOLO] Словарь классов модели:")

    for class_id, class_name in model_classes.items():
        target_marker = (
            " <- TARGET"
            if class_name in TARGET_CLASS_NAMES
            else ""
        )

        print(
            f"  {class_id}: {class_name}{target_marker}"
        )

    if model_classes != EXPECTED_CLASS_DICTIONARY:
        print(
            "[YOLO] Внимание: словарь модели отличается "
            "от ожидаемого."
        )
        print(
            f"[YOLO] Ожидалось: {EXPECTED_CLASS_DICTIONARY}"
        )
        print(
            f"[YOLO] Получено:   {model_classes}"
        )


# ============================================================
# UDP
# ============================================================

def send_udp_packet(
    angle: float,
    distance: float,
    sees: bool,
    confidence: float,
    box_width: float,
    box_height: float,
    class_id: int = -1,
    class_name: str = "",
) -> None:
    packet = {
        "angle": float(angle),
        "distance": float(distance),
        "sees": 1.0 if sees else 0.0,
        "conf": float(confidence),
        "w": float(box_width),
        "h": float(box_height),
        "classId": int(class_id),
        "className": str(class_name),
    }

    try:
        data = json.dumps(packet).encode("utf-8")

        udp_socket.sendto(
            data,
            (UDP_IP, UDP_PORT),
        )

    except OSError as error:
        print(f"[UDP] Ошибка отправки: {error}")


# ============================================================
# ПОЛУЧЕНИЕ ВИДЕО
# ============================================================

def camera_capture_loop() -> None:
    global latest_frame

    while not stop_event.is_set():
        print(f"[Camera] Подключение: {STREAM_URL}")

        capture = cv2.VideoCapture(STREAM_URL)

        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

        if not capture.isOpened():
            print("[Camera] Не удалось открыть поток.")

            capture.release()
            time.sleep(2.0)
            continue

        print("[Camera] Поток открыт.")

        while not stop_event.is_set():
            success, frame = capture.read()

            if not success or frame is None:
                print(
                    "[Camera] Поток прерван. "
                    "Выполняется переподключение..."
                )
                break

            if (
                frame.shape[1] != FRAME_WIDTH
                or frame.shape[0] != FRAME_HEIGHT
            ):
                frame = cv2.resize(
                    frame,
                    (FRAME_WIDTH, FRAME_HEIGHT),
                    interpolation=cv2.INTER_AREA,
                )

            with frame_lock:
                latest_frame = frame

        capture.release()
        time.sleep(1.0)


def get_latest_frame() -> Optional[Any]:
    with frame_lock:
        if latest_frame is None:
            return None

        return latest_frame.copy()


# ============================================================
# ОТРИСОВКА
# ============================================================

def draw_main_status(
    frame: Any,
    fps: float,
    sees: bool,
    coasting: bool,
    angle: float,
    distance: float,
    confidence: float,
) -> None:
    if sees and coasting:
        status = "BALL TRACKED (memory)"
        status_color = (0, 200, 255)  # оранжевый — не свежая детекция, а память трекера
    elif sees:
        status = "BALL FOUND"
        status_color = (0, 255, 0)
    else:
        status = "NO BALL"
        status_color = (0, 0, 255)

    cv2.putText(
        frame,
        f"FPS: {fps:.1f}",
        (8, 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (0, 255, 0),
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        frame,
        status,
        (8, 36),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        status_color,
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        frame,
        f"angle: {angle:.3f}",
        (8, 54),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.40,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        frame,
        f"distance/2: {distance:.3f} m",
        (8, 72),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.40,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        frame,
        f"confidence: {confidence:.3f}",
        (8, 90),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.40,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )


def draw_box_information(
    frame: Any,
    detection: dict[str, Any],
    is_coasting: bool = False,
) -> None:
    x1 = int(detection["x1"])
    y1 = int(detection["y1"])
    x2 = int(detection["x2"])
    y2 = int(detection["y2"])

    center_x = int((x1 + x2) / 2)
    center_y = int((y1 + y2) / 2)

    # Оранжевый вместо зелёного — рамка не из текущего кадра, а из памяти трекера
    # (см. TRACKER_MEMORY_TIMEOUT_SECONDS), чтобы на видео было видно разницу.
    box_color = (0, 200, 255) if is_coasting else (0, 255, 0)

    cv2.rectangle(
        frame,
        (x1, y1),
        (x2, y2),
        box_color,
        2,
    )

    cv2.circle(
        frame,
        (center_x, center_y),
        3,
        (0, 0, 255),
        -1,
    )

    current_label = (
        f"{detection['class_name']} "
        f"{detection['confidence']:.2f} "
        f"{detection['width']:.0f}x"
        f"{detection['height']:.0f}px"
        + (" (tracked)" if is_coasting else "")
    )

    label_y = max(14, y1 - 5)

    cv2.putText(
        frame,
        current_label,
        (x1, label_y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.38,
        box_color,
        1,
        cv2.LINE_AA,
    )

    average = bbox_statistics.overlay_average

    if average is None:
        return

    average_label = (
        f"avg {BOX_AVERAGING_WINDOW_SECONDS:.1f}s: "
        f"{average['width']:.1f}x"
        f"{average['height']:.1f}px"
    )

    area_label = (
        f"area={average['area']:.0f}px2 "
        f"n={int(average['samples'])}"
    )

    # Стараемся разместить статистику под рамкой.
    first_line_y = y2 + 14
    second_line_y = y2 + 29

    # Если снизу места нет — выводим текст внутри рамки.
    if second_line_y >= FRAME_HEIGHT:
        first_line_y = min(
            FRAME_HEIGHT - 28,
            y1 + 15,
        )

        second_line_y = min(
            FRAME_HEIGHT - 10,
            first_line_y + 15,
        )

    cv2.putText(
        frame,
        average_label,
        (x1, first_line_y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.36,
        (255, 255, 0),
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        frame,
        area_label,
        (x1, second_line_y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.36,
        (255, 255, 0),
        1,
        cv2.LINE_AA,
    )


# ============================================================
# ОСНОВНОЙ ЦИКЛ
# ============================================================

def main() -> None:
    global TARGET_CLASS_IDS, model_classes, last_seen_detection, last_seen_time

    print("[YOLO] Загрузка модели...")

    model = YOLO(MODEL_NAME)

    model_classes = normalize_class_dictionary(
        model.names
    )

    print(f"[YOLO] Модель загружена: {MODEL_NAME}")

    print_class_information(model_classes)

    TARGET_CLASS_IDS = resolve_target_class_ids(
        model_classes
    )

    print(
        f"[YOLO] ID целевых классов: "
        f"{TARGET_CLASS_IDS}"
    )

    print(
        f"[Camera] Разрешение: "
        f"{FRAME_WIDTH}x{FRAME_HEIGHT}"
    )

    print(
        f"[BBox] Усреднение возле рамки: "
        f"{BOX_AVERAGING_WINDOW_SECONDS:.1f} с"
    )

    print(
        f"[BBox] Интервал логирования: "
        f"{BOX_LOG_INTERVAL_SECONDS:.1f} с"
    )

    print(
        f"[UDP] Отправка в "
        f"{UDP_IP}:{UDP_PORT}"
    )

    camera_thread = threading.Thread(
        target=camera_capture_loop,
        daemon=True,
    )

    camera_thread.start()

    command_thread = threading.Thread(
        target=command_listener_loop,
        daemon=True,
    )

    command_thread.start()

    previous_frame_time = time.perf_counter()
    smoothed_fps = 0.0

    try:
        while not stop_event.is_set():
            frame = get_latest_frame()
            current_time = time.perf_counter()

            if frame is None:
                bbox_statistics.update(current_time)

                send_udp_packet(
                    angle=0.0,
                    distance=0.0,
                    sees=False,
                    confidence=0.0,
                    box_width=0.0,
                    box_height=0.0,
                )

                time.sleep(0.02)
                continue

            frame_height, frame_width = frame.shape[:2]

            # Снимок целевых классов на этот кадр — один и тот же список используется и для
            # фильтрации трекера, и для фильтрации детекций ниже, чтобы кадр не мог быть
            # обработан наполовину со старой целью, наполовину с новой (см. set_target_class(),
            # вызывается из command_listener_loop() в отдельном потоке).
            active_class_ids = get_target_class_ids()

            results = model.track(
                source=frame,
                persist=True,
                conf=CONFIDENCE,
                classes=active_class_ids,
                imgsz=IMAGE_SIZE,
                verbose=False,
            )

            best_detection = None
            largest_area = 0.0

            if results and results[0].boxes is not None:
                for box in results[0].boxes:
                    class_id = int(
                        box.cls[0].item()
                    )

                    if class_id not in active_class_ids:
                        continue

                    confidence = float(
                        box.conf[0].item()
                    )

                    x1, y1, x2, y2 = (
                        box.xyxy[0]
                        .cpu()
                        .numpy()
                        .tolist()
                    )

                    box_width = max(
                        0.0,
                        x2 - x1,
                    )

                    box_height = max(
                        0.0,
                        y2 - y1,
                    )

                    box_area = (
                        box_width
                        * box_height
                    )

                    if box_area > largest_area:
                        largest_area = box_area

                        best_detection = {
                            "class_id": class_id,
                            "class_name": model_classes.get(
                                class_id,
                                f"class-{class_id}",
                            ),
                            "confidence": confidence,
                            "x1": x1,
                            "y1": y1,
                            "x2": x2,
                            "y2": y2,
                            "width": box_width,
                            "height": box_height,
                        }

            # Трекер: свежей детекции на этом кадре нет, но мяч был виден совсем недавно —
            # подставляем запомненную рамку вместо мгновенного "не вижу" (см.
            # TRACKER_MEMORY_TIMEOUT_SECONDS выше). last_seen_time НЕ обновляется в этой ветке,
            # чтобы окно памяти отсчитывалось от последней РЕАЛЬНОЙ детекции, а не продлевалось
            # самими кадрами удержания.
            is_coasting = False

            if best_detection is None:
                time_since_last_seen = current_time - last_seen_time
                if (
                    last_seen_detection is not None
                    and time_since_last_seen <= TRACKER_MEMORY_TIMEOUT_SECONDS
                ):
                    best_detection = last_seen_detection
                    is_coasting = True

            sees_target = best_detection is not None

            normalized_angle = 0.0
            normalized_distance = 0.0
            selected_confidence = 0.0

            if best_detection is not None:
                box_width = best_detection["width"]
                box_height = best_detection["height"]

                if not is_coasting:
                    bbox_statistics.add_detection(
                        timestamp=current_time,
                        width=box_width,
                        height=box_height,
                    )

                center_x = (
                    best_detection["x1"]
                    + best_detection["x2"]
                ) / 2.0

                normalized_angle = (
                    center_x - frame_width / 2.0
                ) / (frame_width / 2.0)

                normalized_angle = max(
                    -1.0,
                    min(1.0, normalized_angle),
                )

                normalized_distance = (
                    estimate_target_distance_for_json(
                        box_width=box_width,
                        box_height=box_height,
                    )
                )

                selected_confidence = (
                    best_detection["confidence"]
                )

                send_udp_packet(
                    angle=normalized_angle,
                    distance=normalized_distance,
                    sees=True,
                    confidence=selected_confidence,
                    box_width=box_width,
                    box_height=box_height,
                    class_id=best_detection["class_id"],
                    class_name=best_detection["class_name"],
                )

                if not is_coasting:
                    last_seen_detection = best_detection
                    last_seen_time = current_time

            else:
                send_udp_packet(
                    angle=0.0,
                    distance=0.0,
                    sees=False,
                    confidence=0.0,
                    box_width=0.0,
                    box_height=0.0,
                )

            # Обновляем статистику после добавления
            # текущей детекции.
            bbox_statistics.update(current_time)

            elapsed = (
                current_time
                - previous_frame_time
            )

            previous_frame_time = current_time

            instant_fps = (
                1.0 / elapsed
                if elapsed > 0
                else 0.0
            )

            if smoothed_fps == 0.0:
                smoothed_fps = instant_fps
            else:
                smoothed_fps = (
                    smoothed_fps * 0.9
                    + instant_fps * 0.1
                )

            if SHOW_WINDOW:
                if best_detection is not None:
                    draw_box_information(
                        frame,
                        best_detection,
                        is_coasting=is_coasting,
                    )

                draw_main_status(
                    frame=frame,
                    fps=smoothed_fps,
                    sees=sees_target,
                    coasting=is_coasting,
                    angle=normalized_angle,
                    distance=normalized_distance,
                    confidence=selected_confidence,
                )

                cv2.imshow(
                    WINDOW_NAME,
                    frame,
                )

                pressed_key = (
                    cv2.waitKey(1) & 0xFF
                )

                if pressed_key in (
                    27,
                    ord("q"),
                ):
                    print("[System] Завершение.")
                    break

    except KeyboardInterrupt:
        print("\n[System] Получен Ctrl+C.")

    finally:
        stop_event.set()

        udp_socket.close()
        cv2.destroyAllWindows()

        print("[System] YOLO-нода остановлена.")


if __name__ == "__main__":
    main()
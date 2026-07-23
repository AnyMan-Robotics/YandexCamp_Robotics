"""
Смешанный (каскадный) детектор мяча: YOLO -> цветовой OpenCV-детектор -> память трекера.

На каждом кадре:
  1. Сначала пробуем YOLO (как в yolo_vision_node.py).
  2. Если YOLO ничего не нашла среди активных классов — пробуем цветовой детектор
     из detection.py (HSV-маска оранжевого + форма). Он умеет находить только мяч,
     поэтому применяется лишь пока активная цель — "ball" (см. detect_with_color()).
  3. Если и цветовой детектор ничего не нашёл — как в yolo_vision_node.py, ещё
     TRACKER_MEMORY_TIMEOUT_SECONDS секунд донашиваем последнюю известную рамку
     ("память трекера"), и только потом сообщаем sees=False.

Все настраиваемые параметры (камера, YOLO, цвет, UDP, память трекера) собраны в этом
файле в блоке КОНФИГ ниже — это единственное место, которое нужно редактировать для
подстройки. Камера/UDP-протокол/оценка дистанции/статистика рамки при этом
переиспользуются как код из yolo_vision_node.py (одна реализация протокола, не
дублируем ~250 строк) — сам yolo_vision_node.py не меняется, но его функции читают
настройки из глобальных переменных СВОЕГО модуля, поэтому сразу после импорта мы
прокидываем туда значения из конфига этого файла (см. блок "ПРОКИДЫВАЕМ КОНФИГ").

Запуск: python mix_detection.py — тот же UDP-порт 5005/5006, тот же JSON-формат,
Unity-сторону (RealYoloReceiver.cs) трогать не нужно.
"""

import threading
import time
from typing import Any, Optional

import cv2
from ultralytics import YOLO

import yolo_vision_node as yolo_node
from detection import detect_ball as detect_ball_color

# ============================================================
# КОНФИГ — КАМЕРА
# ============================================================

CAMERA_SOURCE = "http://192.168.2.156:8080/"

FRAME_WIDTH = 320
FRAME_HEIGHT = 240

# ============================================================
# КОНФИГ — YOLO
# ============================================================

YOLO_MODEL_NAME = "yolo_models/best_detect.pt"
YOLO_CONFIDENCE = 0.20
YOLO_IMAGE_SIZE = 512

# ============================================================
# КОНФИГ — ЦВЕТОВОЙ ДЕТЕКТОР (fallback, см. detect_with_color())
# ============================================================

COLOR_HSV_LOWER = (0, 59, 144)
COLOR_HSV_UPPER = (64, 255, 255)
COLOR_MIN_RADIUS_PX = 4.0
COLOR_MIN_CIRCULARITY = 0.6

# По умолчанию выключено — берём просто самый крупный оранжевый контур (см. выбор
# по умолчанию в detection.py). Включи True, если крупный некруглый оранжевый шум
# (кусок клешни/фона) начнёт перебивать мяч по площади.
COLOR_USE_CIRCULARITY = False

# ============================================================
# КОНФИГ — UDP
# ============================================================

UDP_IP = "127.0.0.1"
UDP_PORT = 5005

# Отдельный входящий порт для команд смены цели от Unity (RealYoloReceiver.cs).
CMD_UDP_PORT = 5006

# ============================================================
# КОНФИГ — ПАМЯТЬ ТРЕКЕРА И СТАТИСТИКА РАМКИ
# ============================================================

TRACKER_MEMORY_TIMEOUT_SECONDS = 0.8

BOX_AVERAGING_WINDOW_SECONDS = 0.5
BOX_OVERLAY_UPDATE_INTERVAL_SECONDS = 0.5
BOX_LOG_INTERVAL_SECONDS = 2.0

# ============================================================
# ПРОКИДЫВАЕМ КОНФИГ В yolo_vision_node
# ============================================================

# camera_capture_loop()/send_udp_packet()/command_listener_loop() в yolo_vision_node.py
# читают настройки из глобальных переменных своего модуля в момент вызова — переписывая
# их здесь один раз при импорте, мы делаем конфиг этого файла реально действующим, а
# не просто параллельным набором чисел. Таблица калибровки дистанции
# (yolo_node.DISTANCE_CALIBRATION) сознательно НЕ дублируется и не переопределяется —
# она физически привязана к конкретной камере и задокументирована прямо там, где
# используется, в yolo_vision_node.py.
yolo_node.STREAM_URL = CAMERA_SOURCE
yolo_node.FRAME_WIDTH = FRAME_WIDTH
yolo_node.FRAME_HEIGHT = FRAME_HEIGHT
yolo_node.MODEL_NAME = YOLO_MODEL_NAME
yolo_node.CONFIDENCE = YOLO_CONFIDENCE
yolo_node.IMAGE_SIZE = YOLO_IMAGE_SIZE
yolo_node.UDP_IP = UDP_IP
yolo_node.UDP_PORT = UDP_PORT
yolo_node.CMD_UDP_PORT = CMD_UDP_PORT
yolo_node.TRACKER_MEMORY_TIMEOUT_SECONDS = TRACKER_MEMORY_TIMEOUT_SECONDS

yolo_node.bbox_statistics = yolo_node.BoundingBoxStatistics(
    averaging_window=BOX_AVERAGING_WINDOW_SECONDS,
    overlay_update_interval=BOX_OVERLAY_UPDATE_INTERVAL_SECONDS,
    log_interval=BOX_LOG_INTERVAL_SECONDS,
)

# ============================================================
# ОТОБРАЖЕНИЕ
# ============================================================

SHOW_WINDOW = True
WINDOW_NAME = "GFS-X Mix Vision 320x240"


# ============================================================
# ПАМЯТЬ ТРЕКЕРА (свой экземпляр, отдельно от yolo_vision_node.py)
# ============================================================

last_seen_detection: Optional[dict[str, Any]] = None
last_seen_time: float = 0.0

# Для лога переключений источника детекции (см. main()) — печатаем только при смене,
# чтобы не спамить консоль на каждый кадр.
previous_source: str = "none"


# ============================================================
# ШАГ 1: YOLO
# ============================================================

def detect_with_yolo(
    model: YOLO,
    frame: Any,
    active_class_ids: list[int],
) -> Optional[dict[str, Any]]:
    """
    Логика идентична основному циклу yolo_vision_node.py: гоняем YOLO по кадру и
    берём среди активных классов детекцию с наибольшей площадью bbox.
    """
    results = model.track(
        source=frame,
        persist=True,
        conf=YOLO_CONFIDENCE,
        classes=active_class_ids,
        imgsz=YOLO_IMAGE_SIZE,
        verbose=False,
    )

    best_detection: Optional[dict[str, Any]] = None
    largest_area = 0.0

    if results and results[0].boxes is not None:
        for box in results[0].boxes:
            class_id = int(box.cls[0].item())

            if class_id not in active_class_ids:
                continue

            confidence = float(box.conf[0].item())
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().tolist()

            box_width = max(0.0, x2 - x1)
            box_height = max(0.0, y2 - y1)
            box_area = box_width * box_height

            if box_area > largest_area:
                largest_area = box_area

                best_detection = {
                    "class_id": class_id,
                    "class_name": yolo_node.model_classes.get(
                        class_id, f"class-{class_id}"
                    ),
                    "confidence": confidence,
                    "x1": x1,
                    "y1": y1,
                    "x2": x2,
                    "y2": y2,
                    "width": box_width,
                    "height": box_height,
                }

    return best_detection


# ============================================================
# ШАГ 2: ЦВЕТОВОЙ ДЕТЕКТОР (fallback)
# ============================================================

def resolve_class_id(class_name: str) -> int:
    for class_id, name in yolo_node.model_classes.items():
        if name == class_name:
            return class_id

    return -1


def detect_with_color(
    frame: Any,
    active_class_names: set[str],
) -> Optional[dict[str, Any]]:
    """
    Цветовой детектор из detection.py умеет находить только оранжевый мяч, поэтому
    применяется, только если "ball" сейчас входит в активные цели — иначе (например,
    после переключения на "cube" по команде из Unity) он бесполезен и мог бы дать
    ложное срабатывание на любом оранжевом объекте в кадре.
    """
    if "ball" not in active_class_names:
        return None

    color_detection = detect_ball_color(
        frame,
        hsv_lower=COLOR_HSV_LOWER,
        hsv_upper=COLOR_HSV_UPPER,
        min_radius=COLOR_MIN_RADIUS_PX,
        min_circularity=COLOR_MIN_CIRCULARITY,
        use_circularity=COLOR_USE_CIRCULARITY,
    )

    if color_detection is None:
        return None

    return {
        "class_id": resolve_class_id("ball"),
        "class_name": "ball",
        "confidence": color_detection["confidence"],
        "x1": color_detection["x1"],
        "y1": color_detection["y1"],
        "x2": color_detection["x2"],
        "y2": color_detection["y2"],
        "width": color_detection["width"],
        "height": color_detection["height"],
    }


# ============================================================
# КАСКАД
# ============================================================

def detect_target(
    model: YOLO,
    frame: Any,
    active_class_ids: list[int],
    active_class_names: set[str],
) -> tuple[Optional[dict[str, Any]], str]:
    """
    Возвращает (детекция или None, источник). Источник — только для отладочного
    оверлея/лога, наружу по UDP не уходит (формат пакета не меняется).
    """
    yolo_detection = detect_with_yolo(model, frame, active_class_ids)

    if yolo_detection is not None:
        return yolo_detection, "yolo"

    color_detection = detect_with_color(frame, active_class_names)

    if color_detection is not None:
        return color_detection, "color"

    return None, "none"


# ============================================================
# ОТРИСОВКА ИСТОЧНИКА ДЕТЕКЦИИ
# ============================================================

SOURCE_COLORS = {
    "yolo": (0, 255, 0),
    "color": (255, 200, 0),
    "memory": (0, 200, 255),
    "none": (0, 0, 255),
}


def draw_source_label(frame: Any, source: str) -> None:
    color = SOURCE_COLORS.get(source, (255, 255, 255))

    cv2.putText(
        frame,
        f"source: {source.upper()}",
        (8, 108),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        color,
        1,
        cv2.LINE_AA,
    )


# ============================================================
# ОСНОВНОЙ ЦИКЛ
# ============================================================

def main() -> None:
    global last_seen_detection, last_seen_time, previous_source

    print("[Mix] Загрузка модели...")

    model = YOLO(YOLO_MODEL_NAME)

    yolo_node.model_classes = yolo_node.normalize_class_dictionary(model.names)

    print(f"[Mix] Модель загружена: {YOLO_MODEL_NAME}")

    yolo_node.print_class_information(yolo_node.model_classes)

    yolo_node.TARGET_CLASS_IDS = yolo_node.resolve_target_class_ids(
        yolo_node.model_classes
    )

    print(f"[Mix] ID целевых классов: {yolo_node.TARGET_CLASS_IDS}")
    print(f"[Mix] Камера: {CAMERA_SOURCE}")
    print(f"[Mix] UDP: отправка в {UDP_IP}:{UDP_PORT}, команды на {UDP_IP}:{CMD_UDP_PORT}")

    camera_thread = threading.Thread(
        target=yolo_node.camera_capture_loop,
        daemon=True,
    )

    camera_thread.start()

    command_thread = threading.Thread(
        target=yolo_node.command_listener_loop,
        daemon=True,
    )

    command_thread.start()

    previous_frame_time = time.perf_counter()
    smoothed_fps = 0.0

    try:
        while not yolo_node.stop_event.is_set():
            frame = yolo_node.get_latest_frame()
            current_time = time.perf_counter()

            if frame is None:
                yolo_node.bbox_statistics.update(current_time)

                yolo_node.send_udp_packet(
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

            active_class_ids = yolo_node.get_target_class_ids()

            with yolo_node.target_lock:
                active_class_names = set(yolo_node.TARGET_CLASS_NAMES)

            best_detection, source = detect_target(
                model, frame, active_class_ids, active_class_names
            )

            is_coasting = False

            if best_detection is None:
                time_since_last_seen = current_time - last_seen_time

                if (
                    last_seen_detection is not None
                    and time_since_last_seen <= TRACKER_MEMORY_TIMEOUT_SECONDS
                ):
                    best_detection = last_seen_detection
                    is_coasting = True
                    source = "memory"

            if source != previous_source:
                print(f"[Mix] Источник детекции: {previous_source} -> {source}")
                previous_source = source

            sees_target = best_detection is not None

            normalized_angle = 0.0
            normalized_distance = 0.0
            selected_confidence = 0.0

            if best_detection is not None:
                box_width = best_detection["width"]
                box_height = best_detection["height"]

                if not is_coasting:
                    yolo_node.bbox_statistics.add_detection(
                        timestamp=current_time,
                        width=box_width,
                        height=box_height,
                    )

                center_x = (
                    best_detection["x1"] + best_detection["x2"]
                ) / 2.0

                normalized_angle = (
                    center_x - frame_width / 2.0
                ) / (frame_width / 2.0)

                normalized_angle = max(-1.0, min(1.0, normalized_angle))

                normalized_distance = yolo_node.estimate_target_distance_for_json(
                    box_width=box_width,
                    box_height=box_height,
                )

                selected_confidence = best_detection["confidence"]

                yolo_node.send_udp_packet(
                    angle=normalized_angle,
                    distance=normalized_distance,
                    sees=True,
                    confidence=selected_confidence,
                    box_width=box_width,
                    box_height=box_height,
                    class_id=best_detection.get("class_id", -1),
                    class_name=best_detection["class_name"],
                )

                if not is_coasting:
                    last_seen_detection = best_detection
                    last_seen_time = current_time

            else:
                yolo_node.send_udp_packet(
                    angle=0.0,
                    distance=0.0,
                    sees=False,
                    confidence=0.0,
                    box_width=0.0,
                    box_height=0.0,
                )

            yolo_node.bbox_statistics.update(current_time)

            elapsed = current_time - previous_frame_time
            previous_frame_time = current_time

            instant_fps = 1.0 / elapsed if elapsed > 0 else 0.0

            if smoothed_fps == 0.0:
                smoothed_fps = instant_fps
            else:
                smoothed_fps = smoothed_fps * 0.9 + instant_fps * 0.1

            if SHOW_WINDOW:
                if best_detection is not None:
                    yolo_node.draw_box_information(
                        frame,
                        best_detection,
                        is_coasting=is_coasting,
                    )

                yolo_node.draw_main_status(
                    frame=frame,
                    fps=smoothed_fps,
                    sees=sees_target,
                    coasting=is_coasting,
                    angle=normalized_angle,
                    distance=normalized_distance,
                    confidence=selected_confidence,
                )

                draw_source_label(frame, source)

                cv2.imshow(WINDOW_NAME, frame)

                pressed_key = cv2.waitKey(1) & 0xFF

                if pressed_key in (27, ord("q")):
                    print("[System] Завершение.")
                    break

    except KeyboardInterrupt:
        print("\n[System] Получен Ctrl+C.")

    finally:
        yolo_node.stop_event.set()

        yolo_node.udp_socket.close()
        cv2.destroyAllWindows()

        print("[System] Mix-нода остановлена.")


if __name__ == "__main__":
    main()

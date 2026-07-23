"""
Детектор оранжевого мяча на классическом OpenCV (цвет + форма), без нейросети.

Задуман как замена вызову YOLO (`model.track(...)`) внутри `yolo_vision_node.py` — see
`detect_ball()`, у неё сигнатура "кадр на входе, dict-детекция или None на выходе", как у
`best_detection` в `yolo_vision_node.py`. Сегодня подключение туда НЕ делается — это отдельный
самостоятельный файл с окном для визуальной отладки/калибровки HSV-диапазона под конкретную
камеру и освещение.

Запуск: python detection.py — открывает поток с камеры робота (см. CAMERA_SOURCE), показывает
кадр с рамкой найденного мяча и маску, даёт трекбары для подбора HSV на лету.
"""

from typing import Any, Optional

import cv2
import numpy as np

# ============================================================
# КАМЕРА
# ============================================================

# Тот же источник, что в yolo_vision_node.py. Для теста на ноутбуке без робота
# можно временно поставить CAMERA_SOURCE = 0 (встроенная веб-камера).
CAMERA_SOURCE: Any = "http://192.168.2.156:8080/"

FRAME_WIDTH = 320
FRAME_HEIGHT = 240

# ============================================================
# HSV-ДИАПАЗОН ОРАНЖЕВОГО (СТАРТОВЫЕ ЗНАЧЕНИЯ)
# ============================================================

# Ориентир для оранжевого мяча при комнатном освещении. Под конкретную камеру/свет почти
# наверняка потребуется подстройка — используй трекбары в окне "HSV Tuner" (запусти файл
# напрямую) и клавишу 'p', чтобы распечатать в консоль подобранные значения.
DEFAULT_HSV_LOWER = (0, 59, 144)
DEFAULT_HSV_UPPER = (64, 255, 255)

# ============================================================
# ПОРОГИ ФОРМЫ
# ============================================================

# Контуры мельче этого радиуса (px) отбрасываются — шум/блики.
MIN_RADIUS_PX = 4.0

# circularity = 4*pi*area/perimeter^2, у идеального круга = 1.0. Значения ниже отсекают
# вытянутые/угловатые оранжевые пятна (например, часть клешни или фон), которые прошли
# по цвету, но не похожи на мяч по форме.
MIN_CIRCULARITY = 0.6


# ============================================================
# ЦВЕТОВАЯ МАСКА
# ============================================================

def compute_orange_mask(
    frame: Any,
    hsv_lower: tuple[int, int, int] = DEFAULT_HSV_LOWER,
    hsv_upper: tuple[int, int, int] = DEFAULT_HSV_UPPER,
) -> Any:
    """
    Строит бинарную маску пикселей, попадающих в HSV-диапазон оранжевого.

    Блюр перед переводом в HSV сглаживает шум камеры/сжатие потока, чтобы маска не
    рассыпалась на мелкие дырки. Морфология после inRange убирает точечный шум
    (erode) и снова заращивает контур мяча до его настоящего размера (dilate).
    """
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(
        hsv,
        np.array(hsv_lower, dtype=np.uint8),
        np.array(hsv_upper, dtype=np.uint8),
    )

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.erode(mask, kernel, iterations=2)
    mask = cv2.dilate(mask, kernel, iterations=2)

    return mask


# ============================================================
# ПОИСК КАНДИДАТОВ ПО ФОРМЕ
# ============================================================

def find_ball_candidates(
    mask: Any,
    min_radius: float = MIN_RADIUS_PX,
    min_circularity: float = MIN_CIRCULARITY,
    use_circularity: bool = False,
) -> list[dict[str, Any]]:
    """
    Ищет на маске контуры оранжевого цвета крупнее min_radius и возвращает их
    отсортированными по площади контура по убыванию — самый большой идёт первым.

    circularity (4*pi*area/perimeter^2, 1.0 у идеального круга) всегда считается и
    кладётся в результат для справки, но по умолчанию НЕ используется как фильтр
    (use_circularity=False) — берём просто самое крупное оранжевое пятно, без
    требований к форме. Включи use_circularity=True, если крупный оранжевый шум
    (например, часть клешни/фона) не круглой формы начнёт перебивать мяч по площади.
    """
    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )

    candidates: list[dict[str, Any]] = []

    for contour in contours:
        area = cv2.contourArea(contour)

        if area <= 0.0:
            continue

        perimeter = cv2.arcLength(contour, True)

        if perimeter <= 0.0:
            continue

        circularity = 4.0 * np.pi * area / (perimeter * perimeter)

        (_, _), radius = cv2.minEnclosingCircle(contour)

        if radius < min_radius:
            continue

        if use_circularity and circularity < min_circularity:
            continue

        x, y, width, height = cv2.boundingRect(contour)

        candidates.append(
            {
                "class_name": "ball",
                # Круглость как суррогат confidence — 1.0 у идеального круга, ограничиваем
                # сверху на случай, что из-за пикселизации контура значение чуть превысит 1.0.
                "confidence": float(min(1.0, circularity)),
                "circularity": float(circularity),
                "x1": float(x),
                "y1": float(y),
                "x2": float(x + width),
                "y2": float(y + height),
                "width": float(width),
                "height": float(height),
                "center_x": float(x + width / 2.0),
                "center_y": float(y + height / 2.0),
                "radius": float(radius),
                "area": float(area),
            }
        )

    candidates.sort(key=lambda candidate: candidate["area"], reverse=True)

    return candidates


# ============================================================
# ПУБЛИЧНЫЙ ИНТЕРФЕЙС ДЕТЕКТОРА
# ============================================================

def detect_ball(
    frame: Any,
    hsv_lower: tuple[int, int, int] = DEFAULT_HSV_LOWER,
    hsv_upper: tuple[int, int, int] = DEFAULT_HSV_UPPER,
    min_radius: float = MIN_RADIUS_PX,
    min_circularity: float = MIN_CIRCULARITY,
    use_circularity: bool = False,
) -> Optional[dict[str, Any]]:
    """
    Находит на кадре самый крупный оранжевый объект (bounding box по контуру).

    Возвращает dict в том же формате, что `best_detection` в yolo_vision_node.py
    (class_name/confidence/x1/y1/x2/y2/width/height), либо None, если ничего
    подходящего не найдено. Этим форматом детектор рассчитан на подстановку вместо
    вызова YOLO в основном цикле yolo_vision_node.py.
    """
    mask = compute_orange_mask(frame, hsv_lower, hsv_upper)
    candidates = find_ball_candidates(
        mask, min_radius, min_circularity, use_circularity
    )

    return candidates[0] if candidates else None


# ============================================================
# ОТРИСОВКА ДЛЯ ОТЛАДКИ
# ============================================================

def draw_detection(frame: Any, detection: Optional[dict[str, Any]]) -> None:
    if detection is None:
        cv2.putText(
            frame,
            "NO BALL",
            (8, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )
        return

    x1 = int(detection["x1"])
    y1 = int(detection["y1"])
    x2 = int(detection["x2"])
    y2 = int(detection["y2"])
    center = (int(detection["center_x"]), int(detection["center_y"]))

    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.circle(frame, center, 3, (0, 0, 255), -1)

    label = (
        f"ball conf={detection['confidence']:.2f} "
        f"circ={detection['circularity']:.2f} "
        f"r={detection['radius']:.0f}px"
    )

    cv2.putText(
        frame,
        label,
        (x1, max(14, y1 - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (0, 255, 0),
        1,
        cv2.LINE_AA,
    )


# ============================================================
# ИНТЕРАКТИВНЫЙ ПОДБОР HSV (ТРЕКБАРЫ)
# ============================================================

TUNER_WINDOW_NAME = "HSV Tuner"


def create_tuner_window() -> None:
    cv2.namedWindow(TUNER_WINDOW_NAME)

    cv2.createTrackbar("H min", TUNER_WINDOW_NAME, DEFAULT_HSV_LOWER[0], 179, lambda _: None)
    cv2.createTrackbar("H max", TUNER_WINDOW_NAME, DEFAULT_HSV_UPPER[0], 179, lambda _: None)
    cv2.createTrackbar("S min", TUNER_WINDOW_NAME, DEFAULT_HSV_LOWER[1], 255, lambda _: None)
    cv2.createTrackbar("S max", TUNER_WINDOW_NAME, DEFAULT_HSV_UPPER[1], 255, lambda _: None)
    cv2.createTrackbar("V min", TUNER_WINDOW_NAME, DEFAULT_HSV_LOWER[2], 255, lambda _: None)
    cv2.createTrackbar("V max", TUNER_WINDOW_NAME, DEFAULT_HSV_UPPER[2], 255, lambda _: None)

    # Круглость хранится как int(0..100), чтобы использовать обычный трекбар без плавающей точки.
    cv2.createTrackbar(
        "Circularity x100",
        TUNER_WINDOW_NAME,
        int(MIN_CIRCULARITY * 100),
        100,
        lambda _: None,
    )

    cv2.createTrackbar(
        "Min radius px",
        TUNER_WINDOW_NAME,
        int(MIN_RADIUS_PX),
        60,
        lambda _: None,
    )

    # 0/1-тумблер: включает/выключает фильтр по круглости (по умолчанию выключен —
    # берём просто самый крупный оранжевый контур, см. find_ball_candidates()).
    cv2.createTrackbar(
        "Circularity ON",
        TUNER_WINDOW_NAME,
        0,
        1,
        lambda _: None,
    )


def read_tuner_values() -> tuple[
    tuple[int, int, int], tuple[int, int, int], float, float, bool
]:
    hsv_lower = (
        cv2.getTrackbarPos("H min", TUNER_WINDOW_NAME),
        cv2.getTrackbarPos("S min", TUNER_WINDOW_NAME),
        cv2.getTrackbarPos("V min", TUNER_WINDOW_NAME),
    )

    hsv_upper = (
        cv2.getTrackbarPos("H max", TUNER_WINDOW_NAME),
        cv2.getTrackbarPos("S max", TUNER_WINDOW_NAME),
        cv2.getTrackbarPos("V max", TUNER_WINDOW_NAME),
    )

    min_circularity = cv2.getTrackbarPos("Circularity x100", TUNER_WINDOW_NAME) / 100.0
    min_radius = float(cv2.getTrackbarPos("Min radius px", TUNER_WINDOW_NAME))
    use_circularity = cv2.getTrackbarPos("Circularity ON", TUNER_WINDOW_NAME) == 1

    return hsv_lower, hsv_upper, min_circularity, min_radius, use_circularity


TUNER_PANEL_WIDTH = 320
TUNER_PANEL_HEIGHT = 150


def draw_tuner_panel(
    hsv_lower: tuple[int, int, int],
    hsv_upper: tuple[int, int, int],
    min_circularity: float,
    min_radius: float,
    use_circularity: bool,
) -> Any:
    """
    Трекбары сами по себе показывают только голые числа без единиц/смысла — эта
    картинка выводится в том же окне под ними и переводит текущие позиции в читаемые
    подписи (HSV-диапазон, порог круглости, минимальный радиус).
    """
    panel = np.zeros((TUNER_PANEL_HEIGHT, TUNER_PANEL_WIDTH, 3), dtype=np.uint8)

    circularity_line = (
        f"min circularity: {min_circularity:.2f}"
        if use_circularity
        else "min circularity: OFF (largest blob wins)"
    )

    lines = (
        f"H: {hsv_lower[0]:3d} - {hsv_upper[0]:3d}",
        f"S: {hsv_lower[1]:3d} - {hsv_upper[1]:3d}",
        f"V: {hsv_lower[2]:3d} - {hsv_upper[2]:3d}",
        circularity_line,
        f"min radius: {min_radius:.0f}px",
    )

    for index, line in enumerate(lines):
        cv2.putText(
            panel,
            line,
            (10, 26 + index * 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )

    return panel


# ============================================================
# ОСНОВНОЙ ЦИКЛ ОТЛАДКИ
# ============================================================

def main() -> None:
    print(f"[Detection] Подключение к камере: {CAMERA_SOURCE}")

    capture = cv2.VideoCapture(CAMERA_SOURCE)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    if not capture.isOpened():
        print("[Detection] Не удалось открыть поток камеры.")
        return

    create_tuner_window()

    print(
        "[Detection] Управление: 'p' — распечатать текущие HSV/пороги в консоль, "
        "'q'/ESC — выход."
    )

    try:
        while True:
            success, frame = capture.read()

            if not success or frame is None:
                print("[Detection] Кадр не получен, повтор...")
                continue

            if (
                frame.shape[1] != FRAME_WIDTH
                or frame.shape[0] != FRAME_HEIGHT
            ):
                frame = cv2.resize(
                    frame,
                    (FRAME_WIDTH, FRAME_HEIGHT),
                    interpolation=cv2.INTER_AREA,
                )

            (
                hsv_lower,
                hsv_upper,
                min_circularity,
                min_radius,
                use_circularity,
            ) = read_tuner_values()

            mask = compute_orange_mask(frame, hsv_lower, hsv_upper)
            candidates = find_ball_candidates(
                mask, min_radius, min_circularity, use_circularity
            )
            best = candidates[0] if candidates else None

            display_frame = frame.copy()
            draw_detection(display_frame, best)

            tuner_panel = draw_tuner_panel(
                hsv_lower, hsv_upper, min_circularity, min_radius, use_circularity
            )

            cv2.imshow("Detection", display_frame)
            cv2.imshow("Mask", mask)
            cv2.imshow(TUNER_WINDOW_NAME, tuner_panel)

            key = cv2.waitKey(1) & 0xFF

            if key in (27, ord("q")):
                break

            if key == ord("p"):
                print(
                    f"[Detection] HSV_LOWER={hsv_lower} HSV_UPPER={hsv_upper} "
                    f"min_circularity={min_circularity:.2f} min_radius={min_radius:.0f}px "
                    f"use_circularity={use_circularity}"
                )

    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

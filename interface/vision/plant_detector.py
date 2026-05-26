from ultralytics import YOLO
import numpy as np
import cv2

MODEL_PATH = "yolo11n.pt"
MODEL = None

def load_model():
    global MODEL
    if MODEL is None:
        MODEL = YOLO(MODEL_PATH)

def detect_plants(image: np.ndarray, conf=0.3, exclude_labels=None):
    load_model()
    results = MODEL(image, conf=conf)[0]
    exclude = set(x.lower() for x in (exclude_labels or []))
    plants = []
    for i, box in enumerate(results.boxes, 1):
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        cls = int(box.cls[0])
        label = results.names[cls]
        if label.lower() in exclude:
            continue
        conf_val = float(box.conf[0])
        crop = image[y1:y2, x1:x2]
        health = _estimate_health(crop) if crop.size else 0
        plants.append({
            "id": i,
            "bbox": (x1, y1, x2, y2),
            "label": label,
            "confidence": conf_val,
            "health": health,
        })
    return plants

def _estimate_health(crop):
    hsv = cv2.cvtColor(crop, cv2.COLOR_RGB2HSV)
    total = crop.shape[0] * crop.shape[1]
    if total == 0:
        return 0
    green_mask = cv2.inRange(hsv, (35, 30, 30), (85, 255, 255))
    green_ratio = cv2.countNonZero(green_mask) / total
    brown_mask = cv2.inRange(hsv, (10, 50, 30), (30, 255, 200))
    brown_ratio = cv2.countNonZero(brown_mask) / total
    score = int((green_ratio - brown_ratio * 0.5 + 0.3) * 100)
    return max(0, min(100, score))

def annotate_image(image: np.ndarray, plants: list) -> np.ndarray:
    img = image.copy()
    for p in plants:
        x1, y1, x2, y2 = p["bbox"]
        health = p["health"]
        color = (0, int(health * 2.55), int(255 - health * 2.55))
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        txt = f'#{p["id"]} {p["label"]} {health}%'
        cv2.putText(img, txt, (x1, y1 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    return img

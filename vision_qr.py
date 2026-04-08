from qrdet import QRDetector

class QRDetectorQRDet:
    def __init__(self):
        self.detector = QRDetector(model_size='n')

    def detect(self, frame):
        detections = self.detector.detect(frame)
        if not detections:
            return False, None, None, None, None, None

        d = detections[0]
        x1, y1, x2, y2 = map(int, d["bbox_xyxy"])

        cx = (x1 + x2) // 2
        cy = (y1 + y2) // 2
        area = (x2 - x1) * (y2 - y1)

        msg = d.get("decoded_info\n", "") or ""
        bbox = (x1, y1, x2, y2)

        return True, cx, cy, area, msg, bbox

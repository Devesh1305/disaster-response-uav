"""Vision-based obstacle avoidance running on the Raspberry Pi companion computer.

    python main.py --dry-run                          # bench test: camera + YOLO, no drone
    python main.py --connect /dev/ttyACM0             # Pixhawk over USB
    python main.py --connect /dev/serial0 --baud 57600  # Pixhawk TELEM2 over GPIO UART

The drone only backs off by itself in GUIDED mode. Add --allow-mode-switch to
let the script switch to GUIDED (only with a safety pilot ready to take over).
"""

from __future__ import annotations

import argparse
import sys
import threading
import time

import cv2

from uav.avoidance import BACK_OFF, AvoidanceConfig, ObstacleAvoider
from uav.detector import LargestObjectDetector
from uav.flight import DryRunPixhawk, Pixhawk


class LatestFrameWorker(threading.Thread):
    """Runs detection on the newest frame only, so the video never lags behind."""

    def __init__(self, detector) -> None:
        super().__init__(daemon=True)
        self.detector = detector
        self._frame = None
        self._cv = threading.Condition()
        self.result = None
        self.result_id = 0

    def submit(self, frame) -> None:
        with self._cv:
            self._frame = frame
            self._cv.notify()

    def run(self) -> None:
        while True:
            with self._cv:
                while self._frame is None:
                    self._cv.wait()
                frame, self._frame = self._frame, None
            self.result = self.detector(frame)
            self.result_id += 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=57600)
    ap.add_argument("--dry-run", action="store_true", help="no drone; print commands")
    ap.add_argument("--allow-mode-switch", action="store_true")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--weights", default="yolo11n.pt")
    ap.add_argument("--speed", type=float, default=0.3, help="back-off speed, m/s")
    ap.add_argument("--max-area", type=float, default=0.50)
    ap.add_argument("--growth", type=float, default=1.6)
    ap.add_argument("--headless", action="store_true", help="no video window (in flight)")
    args = ap.parse_args()

    drone = DryRunPixhawk() if args.dry_run else Pixhawk(args.connect, args.baud, args.allow_mode_switch)
    avoider = ObstacleAvoider(AvoidanceConfig(max_area_frac=args.max_area, growth_ratio=args.growth))
    worker = LatestFrameWorker(LargestObjectDetector(args.weights))
    worker.start()

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        print("camera not found", file=sys.stderr)
        return 1

    seen_id = 0
    decision = None
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            worker.submit(frame)

            if worker.result_id != seen_id:  # one decision per new detection
                seen_id = worker.result_id
                det = worker.result
                decision = avoider.update(det.area_frac if det else None)
                if decision.action == BACK_OFF:
                    if not drone.back_off(args.speed):
                        print("obstacle! (not in GUIDED, pilot must react)")
                else:
                    drone.hold()

            if not args.headless:
                det = worker.result
                colour = (0, 0, 255) if decision and decision.action == BACK_OFF else (0, 200, 0)
                if det:
                    x1, y1, x2, y2 = det.box
                    cv2.rectangle(frame, (x1, y1), (x2, y2), colour, 2)
                    cv2.putText(frame, f"{det.label} {det.area_frac:.0%}", (x1, max(20, y1 - 8)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
                if decision:
                    cv2.putText(frame, f"{decision.action}: {decision.reason}", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
                cv2.imshow("UAV obstacle avoidance", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            else:
                time.sleep(0.001)
    finally:
        drone.hold()
        drone.close()
        cap.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
Step 4-1: 웹캠에서 frame 캡처하기

카메라 영상 = 이미지(frame)를 빠르게 여러 장 찍은 것.
OpenCV에서 frame 한 장은 numpy 배열이고 shape는 (높이, 너비, 3), 색 순서는 B, G, R.

실행:
    .venv/bin/python capture.py            # 미리보기 창, s = 저장, q = 종료
    .venv/bin/python capture.py --once     # 창 없이 한 장만 찍어서 저장
    .venv/bin/python capture.py --camera 1 # 외장 웹캠 등 다른 카메라 번호
"""
import argparse
import os
import time

import cv2

SAVE_DIR = "data/captures"


def open_camera(index):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(
            f"카메라 {index}번을 열 수 없어요. "
            "macOS 설정 → 개인정보 보호 및 보안 → 카메라에서 터미널(또는 VS Code) 권한을 확인하세요."
        )
    return cap


def read_frame(cap, warmup=10):
    """처음 몇 장은 자동 노출이 맞춰지기 전이라 어둡게 나와서 버린다."""
    for _ in range(warmup):
        cap.read()
    ok, frame = cap.read()
    if not ok:
        raise RuntimeError("frame을 읽지 못했어요.")
    return frame


def save(frame):
    os.makedirs(SAVE_DIR, exist_ok=True)
    path = os.path.join(SAVE_DIR, time.strftime("%Y%m%d-%H%M%S") + ".png")
    cv2.imwrite(path, frame)
    return path


def describe(frame):
    h, w, ch = frame.shape
    b, g, r = frame[h // 2, w // 2]   # 가운데 pixel. 순서가 [행(세로), 열(가로)]
    print(f"shape = {frame.shape}  (높이 {h}, 너비 {w}, 색 {ch}개)  dtype = {frame.dtype}")
    print(f"가운데 pixel ({w // 2}, {h // 2}) 의 [B, G, R] = [{b}, {g}, {r}]")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()

    cap = open_camera(args.camera)
    try:
        frame = read_frame(cap)
        describe(frame)

        if args.once:
            print("saved:", save(frame))
            return

        print("미리보기: s = 저장, q = 종료")
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            cv2.imshow("capture (s: save, q: quit)", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                print("saved:", save(frame))
            elif key == ord("q"):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

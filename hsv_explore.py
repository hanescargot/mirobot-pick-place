"""
Step 4-2: BGR → HSV 변환, 빨간색 mask 만들기

HSV = Hue(색상), Saturation(채도), Value(밝기)
  - H: 무슨 색인가. 색상환의 각도. OpenCV는 0~179 (360°를 반으로 나눠 uint8에 넣음)
         빨강 ≈ 0 (그리고 179 근처), 노랑 ≈ 30, 초록 ≈ 60, 파랑 ≈ 120
  - S: 얼마나 선명한가. 0 = 회색/흰색, 255 = 순수한 색
  - V: 얼마나 밝은가. 0 = 검정, 255 = 가장 밝음
조명이 바뀌면 주로 V만 크게 바뀌고 H는 비교적 그대로 → "H로 색을 고르고, S·V는 너무 흐리거나 어두운 것만 거른다"

실행:
    .venv/bin/python hsv_explore.py                    # 가장 최근 capture로 창 띄우기
    .venv/bin/python hsv_explore.py path/to/image.png  # 특정 이미지
    .venv/bin/python hsv_explore.py --no-gui           # 창 없이 결과 이미지만 저장
창에서: 이미지를 클릭하면 그 pixel의 BGR / HSV 값 출력, trackbar로 S·V 최소값 조절, q = 종료
"""
import argparse
import glob
import os

import cv2
import numpy as np

CAPTURE_DIR = "data/captures"
OUT_DIR = "data/captures/hsv"


def latest_capture():
    files = sorted(glob.glob(os.path.join(CAPTURE_DIR, "*.png")))
    if not files:
        raise SystemExit("capture가 없어요. 먼저 capture.py로 찍으세요.")
    return files[-1]


def to_hsv(bgr):
    """
    BGR 이미지 → HSV 이미지 (shape는 그대로 (높이, 너비, 3))
    TODO 1: cv2.cvtColor로 변환하세요.
    Hint: cv2.cvtColor(이미지, cv2.COLOR_무엇2무엇)
    """
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)


def red_mask(hsv, s_min=120, v_min=70):
    """
    빨간색 pixel = 255(흰색), 나머지 = 0(검정)인 흑백 mask.
    빨강은 H 원의 0° 근처라서 양 끝 두 구간으로 나뉜다:  0~10  그리고  170~179

    TODO 2: 두 구간을 각각 cv2.inRange로 만들고 합치세요.
    Hint:
      cv2.inRange(hsv, (H최소, S최소, V최소), (H최대, S최대, V최대))  → 범위 안이면 255
      두 mask 합치기: mask1 | mask2   (pixel마다 "둘 중 하나라도 255면 255")
    """
    mask1 = cv2.inRange(hsv, (0, s_min, v_min), (10, 255, 255))     # 빨강 앞쪽: H 0~10
    mask2 = cv2.inRange(hsv, (170, s_min, v_min), (179, 255, 255))  # 빨강 뒤쪽: H 170~179
    return mask1 | mask2


def channels_image(hsv):
    """H, S, V를 각각 흑백 이미지로 나란히. H는 0~179라서 0~255로 늘려서 보여준다."""
    h, s, v = cv2.split(hsv)
    h_vis = (h.astype(np.float32) * 255 / 179).astype(np.uint8)
    row = np.hstack([h_vis, s, v])
    for i, name in enumerate(["H (hue)", "S (saturation)", "V (value)"]):
        cv2.putText(row, name, (i * h.shape[1] + 20, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, 255, 4)
    return row


def overlay(bgr, mask):
    """mask가 255인 곳만 원래 색, 나머지는 어둡게."""
    dark = (bgr * 0.25).astype(np.uint8)
    return np.where(mask[:, :, None] > 0, bgr, dark)


def small(img, width=960):
    h, w = img.shape[:2]
    return cv2.resize(img, (width, int(h * width / w)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image", nargs="?")
    parser.add_argument("--no-gui", action="store_true")
    args = parser.parse_args()

    path = args.image or latest_capture()
    bgr = cv2.imread(path)
    if bgr is None:
        raise SystemExit(f"이미지를 읽을 수 없어요: {path}")
    hsv = to_hsv(bgr)

    h, w = bgr.shape[:2]
    print(f"image: {path}  shape={bgr.shape}")
    print(f"가운데 pixel  BGR={bgr[h // 2, w // 2].tolist()}  HSV={hsv[h // 2, w // 2].tolist()}")

    if args.no_gui:
        os.makedirs(OUT_DIR, exist_ok=True)
        mask = red_mask(hsv)
        name = os.path.splitext(os.path.basename(path))[0]
        cv2.imwrite(os.path.join(OUT_DIR, name + "_channels.jpg"), small(channels_image(hsv), 1800))
        cv2.imwrite(os.path.join(OUT_DIR, name + "_mask.jpg"), small(np.hstack([overlay(bgr, mask), cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]), 1800))
        print(f"빨간 pixel 비율: {np.mean(mask > 0):.1%}")
        print("saved:", OUT_DIR)
        return

    win = "red mask (click: pixel value, q: quit)"
    cv2.namedWindow(win)
    cv2.createTrackbar("S min", win, 120, 255, lambda _: None)
    cv2.createTrackbar("V min", win, 70, 255, lambda _: None)
    scale = 960 / w

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            px, py = int(x / scale), int(y / scale)
            if py < h and px < w:
                print(f"({px}, {py})  BGR={bgr[py, px].tolist()}  HSV={hsv[py, px].tolist()}")

    cv2.setMouseCallback(win, on_click)
    cv2.imshow("H / S / V", small(channels_image(hsv), 1440))

    while True:
        mask = red_mask(hsv, cv2.getTrackbarPos("S min", win), cv2.getTrackbarPos("V min", win))
        cv2.imshow(win, small(overlay(bgr, mask)))
        if cv2.waitKey(30) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

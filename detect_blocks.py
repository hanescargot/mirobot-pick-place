"""
Step 4-3: mask → contour → 중심점 (블록의 pixel 좌표)

흐름:
    이미지 → HSV → 색 범위 mask → 노이즈 제거 → contour(윤곽선) → 면적으로 거르기 → 중심점 (u, v)

용어:
  - contour: mask에서 흰 덩어리 하나의 "테두리 점들". 덩어리 하나 = contour 하나
  - 면적(area): contour 안쪽 pixel 수. 작은 점(노이즈)을 버리는 데 사용
  - 중심점(centroid): 덩어리 안 흰 pixel들의 평균 위치 = 무게중심
  - (u, v): 이미지 좌표. u = 가로(왼쪽 → 오른쪽), v = 세로(위 → 아래). 로봇 좌표 (x, y)와 구분하려고 u, v로 부름

실행:
    .venv/bin/python detect_blocks.py                     # 가장 최근 capture
    .venv/bin/python detect_blocks.py path/to/image.png
결과 이미지: data/captures/detect/
"""
import argparse
import os

import cv2
import numpy as np

from hsv_explore import latest_capture, to_hsv

OUT_DIR = "data/captures/detect"

# 색별 HSV 범위: [(최소 HSV, 최대 HSV), ...]  여러 구간이면 OR로 합침
# 두 환경에서 블록 윗면을 측정해서, 둘 다 잡히도록 정한 값. 조명·카메라가 바뀌면 다시 측정
#            2026-12-04 밤, 어두운 조명 (232121)     2026-12-05 밝은 조명 (001553)
#   red    H 0~2 / 179, S 207~233, V 129~152       H 176~179 / 1, S 125~197, V 103~255
#   green  H 54~66,     S 159~228, V 34~58         H 56~82,       S 85~255,  V 17~166
#   blue   H 120,       S 255,     V 8~31          H 114~120,     S 247~255, V 103~178
#   테이블  H 6~14,      S 106~164, V 82~119        H 4~36,        S 9~72 (그림자 부분 최대 168), V 46~186
# 이전 역광 옆모습 사진(20261204-225311.png)용 값: red S≥240·V≥40, green S≥200·V≥3, blue V≥20
COLOR_RANGES = {
    "red":   [((0, 130, 80), (5, 255, 255)), ((170, 130, 80), (179, 255, 255))],
    "green": [((50, 140, 15), (85, 255, 255))],
    "blue":  [((110, 200, 5), (130, 255, 255))],
}

# 화면에 그릴 색 (BGR)
DRAW_COLORS = {"red": (0, 0, 255), "green": (0, 200, 0), "blue": (255, 80, 0)}

MIN_AREA = 2000  # pixel. 이보다 작은 덩어리는 노이즈로 보고 버림


def color_mask(hsv, ranges):
    """범위 여러 개를 각각 inRange로 만들고 OR(|)로 합친다. (hsv_explore.py의 red_mask를 일반화)"""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, lo, hi)
    return mask


def clean(mask):
    """
    Opening = 깎고(erode) → 다시 불리기(dilate).
    작은 점은 깎을 때 사라지고 다시 안 돌아온다. 큰 덩어리는 깎였다가 원래 크기로 돌아온다.
    """
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def find_contours(mask):
    """
    mask에서 흰 덩어리들의 윤곽선 목록을 찾는다.
    TODO 1: cv2.findContours를 쓰세요.
    Hint:
      contours, hierarchy = cv2.findContours(mask, 모드, 근사방법)
        - 모드: cv2.RETR_EXTERNAL      (가장 바깥 윤곽선만. 블록 안의 구멍은 무시)
        - 근사방법: cv2.CHAIN_APPROX_SIMPLE (직선 부분은 양 끝 점만 저장해서 가볍게)
      hierarchy(윤곽선끼리 포함 관계)는 이번엔 안 씀 → contours만 return
    """

    contours, hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    return contours
 
def big_enough(contours, min_area=MIN_AREA):
    """
    TODO 2: 면적이 min_area 이상인 contour만 남기세요.
    Hint: cv2.contourArea(contour) → 면적(pixel 수)
          list comprehension:  [c for c in contours if 조건]
    """

    return [c for c in contours if cv2.contourArea(c) >= min_area ] 
    


def centroid(contour):
    """
    덩어리의 중심점 (u, v)를 구한다.
    TODO 3: cv2.moments로 구하세요.
    Hint:
      M = cv2.moments(contour)   → dict
        M["m00"] = 면적 (pixel 개수의 합)
        M["m10"] = 모든 pixel의 u(가로 좌표) 합
        M["m01"] = 모든 pixel의 v(세로 좌표) 합
      평균 = 합 / 개수  →  u = m10 / m00,  v = m01 / m00
    """
    M = cv2.moments(contour) 
    u = M["m10"]/M["m00"] #가로 
    v = M["m01"]/M["m00"] #세로

    return (u,v) 

def detect(bgr):
    """이미지 → [{"color", "u", "v", "area", "box"}, ...]"""
    hsv = to_hsv(bgr)
    blocks = []
    for color, ranges in COLOR_RANGES.items():
        mask = clean(color_mask(hsv, ranges))
        for c in big_enough(find_contours(mask)):
            u, v = centroid(c)
            blocks.append({"color": color, "u": u, "v": v, "area": cv2.contourArea(c),
                           "box": cv2.boundingRect(c), "contour": c})
    return blocks


def draw(bgr, blocks):
    out = bgr.copy()
    for b in blocks:
        col = DRAW_COLORS[b["color"]]
        cv2.drawContours(out, [b["contour"]], -1, col, 4)
        u, v = int(round(b["u"])), int(round(b["v"]))
        cv2.drawMarker(out, (u, v), (255, 255, 255), cv2.MARKER_CROSS, 40, 4)
        cv2.putText(out, f"{b['color']} ({u}, {v})", (u + 20, v - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 3)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image", nargs="?")
    args = parser.parse_args()

    path = args.image or latest_capture()
    bgr = cv2.imread(path)
    if bgr is None:
        raise SystemExit(f"이미지를 읽을 수 없어요: {path}")

    blocks = detect(bgr)
    print(f"image: {path}")
    print(f"찾은 덩어리: {len(blocks)}개")
    for b in blocks:
        x, y, w, h = b["box"]
        print(f"  {b['color']:5s}  중심 (u, v) = ({b['u']:.1f}, {b['v']:.1f})  면적 {b['area']:.0f}  box {w}x{h}")

    os.makedirs(OUT_DIR, exist_ok=True)
    name = os.path.splitext(os.path.basename(path))[0]
    out_path = os.path.join(OUT_DIR, name + "_detect.jpg")
    cv2.imwrite(out_path, draw(bgr, blocks))
    print("saved:", out_path)


if __name__ == "__main__":
    main()

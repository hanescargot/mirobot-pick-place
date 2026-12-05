"""
Step 5-1: Homography 기초 (로봇·카메라 없이, 가상 데이터로)

목표: 카메라 pixel (u, v) → 로봇 좌표 (x, y) mm 로 바꾸는 3x3 행렬 H 구하기

    [x']       [u]
    [y']  = H  [v]        x = x' / w,  y = y' / w   ← 마지막에 w로 나누는 게 핵심
    [w ]       [1]

FK에서 쓴 4x4 행렬과 같은 "homogeneous 좌표" 아이디어:
  - 끝에 1을 붙이면 이동(translation)까지 행렬 곱 하나로 표현됨
  - homography는 여기에 "원근"(멀리 있는 건 작게)까지 담음 → 그래서 마지막에 w로 나눔

H는 9칸이지만 전체 크기를 바꿔도 결과가 같아서 실제 미지수는 8개.
점 1쌍 = 식 2개 (x, y) → 최소 4쌍이 필요.

이 파일의 가상 상황:
  - 로봇 작업 영역 위에 카메라가 살짝 비스듬히 달려 있음
  - 테이블 위 4점에 로봇 tool을 대서 (x, y)를 기록, 같은 점을 사진에서 클릭해 (u, v)를 기록했다고 가정
  - 사진 클릭은 사람이 하니까 ±1.5 pixel 정도 오차를 섞음

실행:
    .venv/bin/python homography_basics.py
"""
import cv2
import numpy as np

rng = np.random.default_rng(0)

# ---------- 가상 데이터 만들기 (그대로 사용) ----------
# 로봇 좌표계: x = 로봇 앞쪽, y = 로봇 왼쪽 (mm). Mirobot 작업 영역 근처의 테이블 위
# 카메라 화면: u = 오른쪽, v = 아래쪽 (pixel). 카메라는 로봇 맞은편 위에서 내려다봄
#   → 로봇 x가 커질수록(로봇에서 멀어질수록) 화면에서는 아래(v 증가)로 감
#   → 로봇 y가 커질수록(로봇 왼쪽) 화면에서는 오른쪽(u 증가)으로 감
_robot_corners = np.float32([[150, -100], [150, 100], [270, 100], [270, -100]])
_pixel_corners = np.float32([[520, 200], [1420, 230], [1530, 930], [420, 900]])
_H_TRUE = cv2.getPerspectiveTransform(_pixel_corners, _robot_corners)  # 정답 (pixel → robot)


def _make_pairs(robot_xy):
    """robot (x, y)를 정답 H의 역변환으로 pixel (u, v)로 보내고, 클릭 오차를 섞는다."""
    H_inv = np.linalg.inv(_H_TRUE)
    pts = cv2.perspectiveTransform(np.float32(robot_xy).reshape(-1, 1, 2), H_inv).reshape(-1, 2)
    return pts + rng.normal(0, 1.5, pts.shape)


# calibration에 쓸 4점 (작업 영역 네 모서리 근처)
CALIB_ROBOT = np.float32([[160, -90], [160, 90], [260, 90], [260, -90]])
CALIB_PIXEL = np.float32(_make_pairs(CALIB_ROBOT))

# 검증용 점 (calibration에 안 쓴 다른 위치)
TEST_ROBOT = np.float32([[210, 0], [180, -50], [240, 60], [200, 80], [250, -70]])
TEST_PIXEL = np.float32(_make_pairs(TEST_ROBOT))


# ---------- 직접 구현 ----------

def apply_h(H, u, v):
    """
    pixel (u, v) 한 점을 H로 robot (x, y)로 바꾼다.
    (H는 "카메라 사진 위의 위치를 테이블 위 로봇 좌표로 바꾸는 변환 규칙")
    TODO 1:
      1. homogeneous 좌표 만들기:  p = np.array([u, v, 1.0])
      2. 행렬 곱:                  q = H @ p           → [x', y', w]
      3. w로 나누기:               x = q[0] / q[2],  y = q[1] / q[2]
      return x, y
    """
    p = np.array([u, v, 1.0]) # 픽셀 한점 
    q = H @ p  # [x', y', w]
    x = q[0] / q[2]
    y = q[1] / q[2]
    return x,y




def compute_h(pixel_pts, robot_pts):
    """
    대응점 4쌍 이상으로 H (pixel → robot)를 구한다.
    (H는 "카메라 사진 위의 위치를 테이블 위 로봇 좌표로 바꾸는 변환 규칙")

    TODO 2: cv2.findHomography를 쓰세요.
    Hint:
      H, mask = cv2.findHomography(출발 점들, 도착 점들)
        - 출발 = pixel, 도착 = robot  (순서 바꾸면 robot → pixel 행렬이 나옴)
        - mask는 이번엔 안 씀
      return H
    """

    H, mask = cv2.findHomography(pixel_pts, robot_pts)
    return H



# ---------- 검증 (그대로 사용) ----------

def main():
    np.set_printoptions(precision=4, suppress=True)
    print("Calibration 4쌍  pixel (u, v) → robot (x, y) mm")
    for (u, v), (x, y) in zip(CALIB_PIXEL, CALIB_ROBOT):
        print(f"  ({u:7.1f}, {v:7.1f})  →  ({x:6.1f}, {y:6.1f})")

    H = compute_h(CALIB_PIXEL, CALIB_ROBOT)
    print("\nH =")
    print(H)

    print("\n검증 (calibration에 안 쓴 점)")
    errors = []
    for (u, v), (x_true, y_true) in zip(TEST_PIXEL, TEST_ROBOT):
        x, y = apply_h(H, u, v)
        err = np.hypot(x - x_true, y - y_true)
        errors.append(err)
        print(f"  pixel ({u:7.1f}, {v:7.1f}) → 계산 ({x:6.1f}, {y:6.1f})  정답 ({x_true:6.1f}, {y_true:6.1f})  error {err:.2f} mm")
    print(f"\nMax error: {max(errors):.2f} mm,  Mean error: {np.mean(errors):.2f} mm")

    # w로 안 나누면 어떻게 되는지 비교
    u, v = TEST_PIXEL[0]
    q = H @ np.array([u, v, 1.0])
    print(f"\n참고: 첫 검증 점에서 w = {q[2]:.4f}")
    print(f"  w로 나누기 전 ({q[0]:.1f}, {q[1]:.1f})  vs  나눈 후 ({q[0] / q[2]:.1f}, {q[1] / q[2]:.1f})")


if __name__ == "__main__":
    main()

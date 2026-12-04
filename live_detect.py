"""
Step 4-4: 실시간 webcam 영상에 블록 검출 적용

영상 = frame(사진)을 1초에 수십 장 찍은 것.
그래서 "실시간 검출" = capture.py의 반복문 안에서 frame마다 detect_blocks.py의 detect()를 부르는 것.

    while True:
        frame 읽기 → detect(frame) → draw(frame, blocks) → 화면에 표시 → 키 입력 확인

화면 왼쪽 위에 표시되는 것:
  - FPS: 1초에 처리한 frame 수 (카메라는 보통 30)
  - detect: frame 한 장을 검출하는 데 걸린 시간(ms). 1000 / 30 ≈ 33 ms보다 작아야 카메라를 따라감

실행 (직접 터미널에서. 카메라 권한 필요):
    .venv/bin/python live_detect.py             # 기본 카메라
    .venv/bin/python live_detect.py --camera 1  # 다른 카메라
키: s = 지금 frame과 검출 결과 저장, p = 검출 결과를 터미널에 출력, q = 종료
"""
import argparse
import os
import time

import cv2

from capture import open_camera, save
from detect_blocks import OUT_DIR, detect, draw


def print_blocks(blocks):
    print(f"찾은 덩어리: {len(blocks)}개")
    for b in sorted(blocks, key=lambda b: (b["color"], b["v"])):
        print(f"  {b['color']:5s}  (u, v) = ({b['u']:7.1f}, {b['v']:7.1f})  면적 {b['area']:.0f}")


def put_status(img, fps, detect_ms, n):
    text = f"FPS {fps:4.1f}   detect {detect_ms:5.1f} ms   blocks {n}"
    cv2.rectangle(img, (0, 0), (900, 70), (0, 0, 0), -1)
    cv2.putText(img, text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, default=0)
    args = parser.parse_args()

    cap = open_camera(args.camera)
    win = "live detect (s: save, p: print, q: quit)"
    fps, last = 0.0, time.perf_counter()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("frame을 읽지 못했어요.")
                break

            # TODO: frame에서 블록을 찾고, 결과를 그린 이미지를 만드세요.
            # Hint: detect_blocks.py에서 이미 만든 함수 두 개를 그대로 쓰면 됨
            #   blocks = detect(frame)          → 블록 목록
            #   shown  = draw(frame, blocks)    → 윤곽선·중심점이 그려진 새 이미지
            # 검출 시간도 재기: 앞뒤로 time.perf_counter()를 찍어서 빼기 (초 단위 → ×1000 하면 ms)
            
            t0 = time.perf_counter()
            blocks = detect(frame)  
            shown = draw(frame, blocks)
            
            detect_ms = (time.perf_counter() - t0) * 1000

            # FPS: 직전 frame과의 시간 간격으로 계산. 숫자가 튀지 않게 이전 값과 섞어서 부드럽게
            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 * (1.0 / max(now - last, 1e-6))
            last = now

            put_status(shown, fps, detect_ms, len(blocks))
            h, w = shown.shape[:2]
            cv2.imshow(win, cv2.resize(shown, (960, int(h * 960 / w))))

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("p"):
                print_blocks(blocks)
            if key == ord("s"):
                raw_path = save(frame)
                os.makedirs(OUT_DIR, exist_ok=True)
                det_path = os.path.join(OUT_DIR, os.path.splitext(os.path.basename(raw_path))[0] + "_detect.jpg")
                cv2.imwrite(det_path, shown)
                print("saved:", raw_path, det_path)
                print_blocks(blocks)
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

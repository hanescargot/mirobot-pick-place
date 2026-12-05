# Mirobot Pick & Place

Camera로 table 위의 block을 찾고, WLKATA Mirobot (6-axis desktop robot arm)이 그 block을 집어 옮기는 project.
SDK를 호출만 하는 데서 끝나지 않고, robot이 내부에서 하는 계산(kinematics, coordinate transform)을 직접 implement하면서 이해하는 것이 목표.

> Demo video / GIF: _coming soon_

## System architecture

```
Python script ─→ SDK (wlkata-mirobot-python) ─→ G-code ─→ USB serial (CH340) ─→ Mirobot firmware ─→ Motor
                                                                                        │
Python script ←──────────── Pose / joint angle status ←────────────────────────────────┘
```

PC는 "어디로 가"라는 command만 보내고, IK와 motor control 같은 무거운 computation은 robot controller가 담당한다.

## Roadmap

### Step 0. Environment & Connection ✅
**"PC는 robot과 어떻게 대화하는가"**
- **Why**: 모든 작업의 출발점. Command가 어떤 경로로 robot까지 가는지 알아야 문제가 생겼을 때 어디를 볼지 안다.
- **What**: Python virtual environment, USB serial connection, G-code, homing, 첫 coordinate move
- **Output**: `test_connect.py`, `find_port.py` (USB VID로 robot port 자동 탐색)

### Step 1. Forward Kinematics (Python) ✅
**"Robot은 자기 손이 어디 있는지 어떻게 아는가"**
- **Why**: Joint angle만으로 end-effector position을 계산하는 원리를 이해한다. Rotation matrix와 homogeneous transformation은 robotics의 기본 linear algebra이고, 이후 모든 coordinate transform의 바탕이 된다.
- **What**:
  1. ✅ Ground truth data collection: joint angle ↔ robot이 report한 pose
  2. ✅ 2-link planar FK로 concept 잡기 (J1 + J2 + J3, error 0.01 mm)
  3. ✅ Mirobot 6-axis FK를 numpy로 implement (4x4 homogeneous transformation chain)
  4. ✅ 6-axis 전체 data로 error 비교: max position error **0.012 mm**, max orientation error **0.001°**
- **Output**: `collect_data.py`, `data/fk_samples.csv`, `fk_planar.py`, `fk_6axis.py`

### Step 2. Inverse Kinematics (Python) ✅
**"손을 원하는 곳에 두려면 joint를 어떻게 움직여야 하는가"**
- **Why**: FK의 반대 방향. Motion planning은 "target pose에 가기 위한 joint angle과, 여러 solution 중 어떤 것을 고를지"를 푸는 일이라 IK가 기본이 된다. Solution이 여러 개이거나 없을 수 있다는 점이 FK와의 핵심 차이.
- **What**:
  1. ✅ 2-link analytic IK (law of cosines + `atan2`), elbow-up / elbow-down / unreachable 확인
  2. ✅ Mirobot IK (tool 수직 아래 자세): decoupling으로 J1~J3 = position, J5·J6 = orientation
  3. ✅ `FK(IK(target)) == target` self-check: position error 0.000000 mm
  4. ✅ 실제 robot에서 firmware IK(`set_tool_pose()`)와 joint angle 비교: max diff **0.116°**
     - Firmware의 joint로 FK를 계산하면 tool이 target보다 일관되게 약 **0.28 mm 아래** → firmware 쪽의 작은 systematic z offset (첫 test의 z 229.704 vs 230과 같은 경향)
  5. ⏭️ (Optional, later) 직접 만든 FK를 이용한 numerical IK (Jacobian 기초): 이번 project는 analytic IK로 충분해서 보류
- **Output**: `ik_2link.py`, `ik_mirobot.py`, `ik_robot_test.py`

### Step 3. Forward Kinematics (C++ / Eigen) ✅
**"같은 수학을 robot software의 실제 언어로"**
- **Why**: Industrial robot software는 performance 때문에 C++로 작성되는 경우가 많다. Python으로 검증한 algorithm을 C++로 옮기며 두 language의 결과가 일치하는지 확인한다.
- **What**: Eigen library로 FK 재구현, Python version과 같은 test data로 검증
  1. ✅ CMake + Eigen 3.4 build 환경 (`hello_eigen`)
  2. ✅ `rot_x/y/z`, `rot`, `trans`, 6-axis chain을 Eigen으로 구현
  3. ✅ `data/fk_samples.csv`로 검증: max position error **0.012 mm**, max orientation error **0.001°** (Python과 같은 수준)
- **Output**: `cpp/fk_6axis.cpp`, `cpp/CMakeLists.txt`
- **Visual**: [rot_x · rot_y · rot_z 회전 행렬 인터랙티브 그림](https://hanescargot.github.io/mirobot-pick-place/docs/visuals/rotation-matrices.html)

### Step 4. Vision 🔄
**"Camera는 block을 어떻게 찾는가"**
- **Why**: Robot이 무엇을 집을지 스스로 판단하려면 먼저 "보는" 능력이 필요하다.
- **What**: OpenCV로 top-down webcam image에서 color 기반 block detection, pixel coordinate 추출
  1. ✅ Webcam capture (`capture.py`)
  2. ✅ BGR → HSV, color mask (`hsv_explore.py`)
  3. ✅ Mask → contour → centroid (u, v): 떨어뜨려 놓은 블록 6개(red/green/blue) 모두 검출 (`detect_blocks.py`)
  4. ✅ 실시간 webcam 영상에 적용: 밝은 조명에서도 6개 모두 검출 (`live_detect.py`, 검출 약 20 ms/frame)
  5. ⬜ 카메라(위에서 수직)·조명 고정
- **Output**: Block detection module, detection 결과 image
- **정리**: [Block detection pipeline 단계별 설명](docs/vision-pipeline.md)

  ![Block detection result](docs/images/2026-12-04-block-detection.jpg)

### Step 5. Camera-Robot Calibration 🔄
**"Camera가 본 위치를 robot은 어떻게 이해하는가"**
- **Why**: Camera는 pixel 단위로, robot은 base frame 기준 mm 단위로 세상을 본다. 두 coordinate system을 연결해야 "본 것"을 "집을" 수 있다.
- **What**: Robot tool로 table 위 4점을 찍어 pixel ↔ robot coordinate homography 계산 (table plane 가정)
  1. ✅ 가상 데이터로 homography 원리 익히기: 4점으로 H 계산, 검증 점 오차 Max 0.71 mm (`homography_basics.py`)
  2. ⬜ 실제 calibration 데이터 수집 (robot tool (x, y) + 사진 (u, v))
  3. ⬜ 실제 H 계산과 오차 측정
- **Output**: Calibration module, 변환 error 측정 결과

### Step 6. Pick & Place Integration
**"보고, 계산하고, 집는다"**
- **Why**: 지금까지의 module을 하나의 pipeline으로 연결해서 실제로 동작하는 system을 만든다.
- **What**: Detection → coordinate transform → approach → pick → place → home
- **Output**: Demo video, 성공률 측정, limitation과 next step 정리

## Project structure

```
mirobot-pick-place/
├── README.md
├── requirements.txt
├── find_port.py        # USB VID로 Mirobot serial port 탐색
├── test_connect.py     # Connection & 첫 move test
├── collect_data.py     # FK ground truth data collection
├── data/               # 수집한 data
└── docs/
    ├── glossary.md     # 용어집
    └── til/            # Daily learning log (TIL)
```

## Setup

```bash
# Python 3.9 사용 (SDK가 Python 3.11+와 호환되지 않음, docs/til/2026-11-24.md 참고)
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

python test_connect.py
```

## Learning notes

- [Glossary](docs/glossary.md)
- [TIL (Today I Learned)](docs/til/)

# SO-101 Imitation Lab

**글로 적은 물체를 카메라로 찾아 집어 옮기는 저가형 6축 로봇팔 프로젝트입니다.**
모터 통신부터 캘리브레이션, 카메라-로봇 좌표 맞추기, 집기 동작, 모방학습까지 노트북 한 대에서 돌아갑니다.

[HuggingFace LeRobot SO-101 과정](https://huggingface.co/docs/lerobot/so101)과 SO-101 모방학습 강의(7~10장)에서 출발했습니다. 과제 코드를 더 안전하게 다시 구현하고, 물체를 찾아 집는 기능(`vision_pick/`)을 새로 만들었습니다.

![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB) ![LeRobot 0.7.1](https://img.shields.io/badge/LeRobot-0.7.1-FFB000) ![PyTorch](https://img.shields.io/badge/PyTorch-CUDA-EE4C2C) ![MuJoCo](https://img.shields.io/badge/MuJoCo-simulation-444444) ![Qt](https://img.shields.io/badge/UI-PySide6-41CD52)

| 시뮬레이션: 학습한 ACT 정책이 블록을 옮기는 모습 | 6축 제어 UI와 3D 미리보기 (가상 모터로 실행) |
|---|---|
| ![ACT 정책 시뮬레이션](docs/images/sim_act.gif) | ![제어 UI](docs/images/control_ui.png) |

## 한눈에 보기

- **무엇을 만들었나:** "건전지"라고 적으면 카메라로 찾고, 크기와 방향을 재고, 집어서 화면에 클릭한 자리에 내려놓습니다.
- **핵심 기능:** 카메라 위치를 손으로 맞추지 않습니다. 켤 때마다 팔이 스스로 1분쯤 움직이며 카메라와 로봇의 좌표를 맞춥니다.
- **제약:** 제어 보드가 하나뿐이라 리더·팔로워 두 팔(모터 12개)을 포트 하나에 연결했습니다.
- **시험:** 가상 모터와 가상 카메라로 로봇 없이 돌리는 자동 시험이 109개 있습니다.

## 결과

### 실제 로봇: 찾아서 집어 옮기기

2026-12-15 ~ 12-22의 실행 기록 전체이며, 완료 여부는 프로그램이 판정했습니다 (집게가 빈손으로 닫히지 않고 끝까지 실행됨).

| 조건 | 완료 / 시도 | 내용 |
|---|---|---|
| 좌표를 손으로 맞춤 | **1 / 5** | 실패 3번은 맞춘 뒤 카메라나 받침대가 약 4cm 움직인 것이 원인 |
| 좌표를 자동으로 맞춤 | **7 / 10** | 과자 봉지 3/3, 종이컵 1/1, 건전지 3/4, 캔 0/2 |

- 자동 좌표 맞추기의 예상 오차는 성공한 실행에서 3~4mm였습니다 (프로그램이 스스로 추정한 값).
- 시도 횟수가 적고 도중에 그리퍼도 바꿨으므로, 정밀한 성공률이 아니라 현재 수준을 보여 주는 값입니다.
- 캔은 아직 집지 못했습니다 (1번은 놓침, 1번은 직접 정지).

### 모방학습

| 실험 | 결과 |
|---|---|
| 시뮬레이션 ACT (시연 100개, 30,000 step, RTX 4060 Laptop에서 약 1시간 45분) | 블록 위치를 바꿔 가며 **20 / 20 성공**, 목표와의 거리 0.8~1.0cm |
| 실제 로봇 ACT (시연 10개, 12,000 step) | 성공 0. 시연이 적었고, 그 뒤 그리퍼를 바꿔 데이터를 다시 모으는 단계 |

## 구조

```mermaid
flowchart LR
    T["글 입력<br/>(예: 건전지)"] --> D["물체 찾기<br/>Grounding DINO"]
    C["front 카메라"] --> D
    C --> A["자동 좌표 맞추기<br/>카메라 위치 계산"]
    M["모터 값"] --> A
    D --> P["크기·방향 재기<br/>집기 계획"]
    A --> P
    P --> K["역기구학<br/>책상 간격 검사"]
    K --> R["모터 제어<br/>막힘·폭주 감지"]
    R --> L["시연 녹화<br/>LeRobot 형식"]
    L --> I["모방학습<br/>ACT / SmolVLA"]
```

| 폴더 | 내용 |
|---|---|
| [`vision_pick/`](vision_pick/README.md) | 글로 적은 물체를 찾아 집어 옮기기, 자동 좌표 맞추기, 캘리브레이션 창 |
| [`control_calibration/`](control_calibration/README.md) | STS3215 모터 통신, ID 설정, 캘리브레이션, 텔레오퍼레이션, 제어 UI |
| [`imitation_learning/`](imitation_learning/README.md) | 시연 녹화 → 학습(ACT, SmolVLA) → 정책 실행 → 보충 녹화 |
| [`mujoco_imitation_learning/`](mujoco_imitation_learning/README.md) | MuJoCo에서 시연 생성 → ACT 학습 → 평가 |
| [`lerobot_plugin/`](lerobot_plugin/README.md) | 보드 하나로 공식 LeRobot 명령을 쓰게 하는 플러그인 |
| `qt_common/` · [`tools/`](tools/README.md) | 모든 창이 같이 쓰는 UI 부품 · Windows용 학습 보조 도구 |

## 해결한 문제

### 1. 카메라가 조금만 움직여도 빗나감 → 로봇이 스스로 좌표를 맞춤
- **문제:** 손으로 좌표를 맞춘 뒤 카메라나 받침대가 4cm쯤 움직이면 집게가 물체를 밟았습니다.
- **해결:** 팔이 여러 자세로 움직이는 동안 화면에서 팔 위의 점들을 추적(optical flow)합니다. 모터 값으로 아는 팔의 움직임과 점의 움직임이 맞도록 카메라의 위치와 방향을 최적화로 구합니다. 표식이나 체커보드가 필요 없습니다.
- **안전하게 실패하기:** 예상 오차가 8mm를 넘으면 결과를 쓰지 않습니다.

### 2. "카메라가 움직였다"는 오류의 진짜 원인 찾기
- **문제:** 좌표 맞추기가 6번 연속 실패했고, 그중 4번은 카메라나 받침대가 움직인 것 같다는 안내가 나왔습니다.
- **분석:** 실제 실행 화면을 저장해 보니 배경은 0픽셀 움직였습니다. 팔이 화면 밖으로 나가 추적할 점이 없던 것이 원인이었습니다.
- **해결:** 배경의 움직임과 자세마다 보인 점의 수로 원인을 구분해, 카메라를 옮길 방향까지 알려 줍니다. 로봇이 화면에 없으면 팔을 움직이기 전에 멈춥니다.

### 3. 다시 캘리브레이션할 때마다 생기는 오류 → 로봇 기준값
- **문제:** 관절을 끝까지 움직이지 않고 캘리브레이션하면 범위가 좁게 저장되어, 시작하자마자 "막힘"으로 멈췄습니다.
- **해결:** 로봇의 기준값을 따로 보관하고 새로 잰 값과 비교해, 덜 움직인 것인지 다시 조립한 것인지 구분합니다. 로봇팔을 바꿔도 창 안에서 다시 캘리브레이션할 수 있습니다.

### 4. 보드 하나로 두 팔 쓰기
- **문제:** LeRobot의 공식 녹화·실행 명령은 팔마다 포트가 따로 있어야 합니다.
- **해결:** 리더 모터의 ID를 7~12로 옮기고, 한 포트를 함께 쓰는 녹화·정책 실행 코드와 LeRobot 플러그인을 만들었습니다.

### 5. 시연 데이터를 사람이 모으는 부담 → 로봇이 스스로 녹화
- **해결:** 집어 옮기는 동작을 LeRobot 데이터셋으로 저장하는 기능을 넣었습니다. 완료한 동작만 남기고, 멈춰 있는 장면은 줄입니다.
- **상태:** 가상 로봇 시험까지 마쳤고, 실제 로봇 녹화는 다음 단계입니다.

## 안전장치

- 힘을 준 직후 관절이 혼자 돌거나, 움직이다 막히거나, 내려가다 물체를 밟으면 바로 멈춥니다.
- 계획한 경로가 책상에 닿지 않는지 움직이기 전에 검사합니다.
- `Esc`로 언제든 정지합니다. 정지하면 팔은 그 자리에 서고, 잡은 물체를 놓지 않습니다.
- 모터에 저장되는 값(ID, 기준값)은 쓴 뒤 다시 읽어 확인합니다.

## 다음 단계

1. 로봇이 스스로 만든 건전지 시연을 모아 ACT를 학습하고 실제 로봇에서 평가하기
2. 물체별로 여러 번 반복해 성공률 측정하기, 캔 집기 개선하기
3. "건전지를 상자에 놓아" 같은 문장 명령 연결하기

---

# 설치와 실행

## 환경

| 항목 | Windows | Linux |
|---|---|---|
| OS | Windows 11 | Ubuntu (X11 데스크톱) |
| 확인한 범위 | 실제 로봇까지 | 가상 로봇까지 (실제 로봇·카메라는 아직) |
| Python | 3.12 (uv 가상환경) | 3.12 (uv 가상환경) |
| 로봇 포트 | `COM3` | `/dev/ttyACM0` |
| 포트·카메라 설정 (`imitation_learning/config.toml`) | `[robot]`, `[[cameras]]` | `[linux.robot]`, `[linux.cameras]` |
| 따로 설치할 것 | FFmpeg 8 shared | `libxcb-cursor0`, `ffmpeg` |

공통

- 주요 패키지: lerobot 0.7.1 (`feetech`, `smolvla`), PyTorch CUDA, mujoco, PySide6, scipy, pyserial
- GPU: RTX 4060 Laptop 8GB (SmolVLA batch 16 학습 가능, 32는 메모리 부족)
- 로봇: SO-101 리더 + 팔로워 (STS3215, 7.4V), 제어 보드 1개, 카메라 2대 (위에서 보는 front, 그리퍼의 wrist)

## 설치: Windows

PowerShell에서 실행한다. [uv](https://docs.astral.sh/uv/)와 FFmpeg(shared 빌드, PATH에 등록)가 먼저 있어야 한다.

```powershell
git clone https://github.com/pth6254/so101-imitation-lab.git
cd so101-imitation-lab
uv venv --python 3.12
.venv\Scripts\activate
uv pip install "lerobot[feetech,core_scripts,smolvla]==0.7.1" pyside6 mujoco scipy
# GPU용 PyTorch (드라이버에 맞는 CUDA 버전 선택)
uv pip install torch torchvision --index-url https://download.pytorch.org/whl/cu132
# 시뮬레이션 패키지
uv pip install -e mujoco_imitation_learning --no-deps
```

로봇과 카메라를 연결한 뒤 번호를 확인해 `config.toml`의 `[robot]`과 `[[cameras]]`에 적는다.

```powershell
python control_calibration\01_find_port.py --list
cd imitation_learning
python 00_check_setup.py --scan-cameras     # 사진을 보고 front / wrist 번호 확인
python 00_check_setup.py                    # 전체 점검
```

## 설치: Linux (Ubuntu)

터미널에서 실행한다. [uv](https://docs.astral.sh/uv/)와 NVIDIA 드라이버가 먼저 있어야 한다.

```bash
sudo apt install libxcb-cursor0 ffmpeg      # Qt 창, 영상 데이터셋에 필요
sudo usermod -aG dialout $USER              # 로봇 포트 권한. 실행 후 로그아웃했다가 다시 로그인

git clone https://github.com/pth6254/so101-imitation-lab.git
cd so101-imitation-lab
uv venv --python 3.12
source .venv/bin/activate
uv pip install "lerobot[feetech,core_scripts,smolvla]==0.7.1" pyside6 mujoco scipy   # CUDA용 PyTorch도 함께 설치된다
# 시뮬레이션 패키지
uv pip install -e mujoco_imitation_learning --no-deps
```

로봇과 카메라를 연결한 뒤 번호를 확인해 `config.toml`의 `[linux.robot]`과 `[linux.cameras]`에 적는다.
**저장소에 적힌 Linux 카메라 번호는 예시이므로 반드시 확인한다.** 번호 대신 `/dev/v4l/by-id/...` 고정 이름을 적으면 USB를 다시 꽂아도 바뀌지 않는다.

```bash
python control_calibration/01_find_port.py --list
cd imitation_learning
python 00_check_setup.py --scan-cameras     # 사진과 고정 이름을 보고 front / wrist 확인
python 00_check_setup.py                    # 전체 점검
```

| Linux에서 막힐 때 | 해결 |
|---|---|
| `Permission denied: /dev/ttyACM0` | 위의 `dialout` 명령을 실행하고 다시 로그인 |
| 꽂은 직후 포트가 안 열림 | 10초쯤 뒤 다시 실행 |
| `Could not exclusively lock port` | 로봇을 쓰는 다른 창을 닫기 (한 번에 한 프로그램만) |
| 창이 안 열리고 `libxcb-cursor0` 안내가 나옴 | 위의 `apt install` 명령 실행 |

## 다른 PC로 옮길 때

캘리브레이션 값은 git에 없다. 같은 로봇을 쓰면 `control_calibration/calibration/`을 `reference` 폴더까지 통째로 복사한다.
Windows와 Linux 사이에서도 그대로 쓸 수 있다. 없으면 아래 1)부터 새로 한다.

## 빠른 시작

### Windows

```powershell
# 1) 모터·캘리브레이션
cd control_calibration
python 04_calibrate.py --role leader   --port COM3 --id my_leader --id-offset 6   # 보드 하나: 리더 ID 7~12
python 04_calibrate.py --role follower --port COM3 --id my_follower              # 로봇 기준값이 있으면 그리퍼만 자동 측정
python 05_teleoperate.py --leader-port COM3 --follower-port COM3 --leader-id my_leader --follower-id my_follower --max-step 15
python ui_qt.py                                   # Qt 제어 UI + 3D 미리보기

# 2) 실제 로봇 이미테이션 러닝
cd ..\imitation_learning
python 03_record_one_board.py --episodes 10
python 04_train.py --policy act                   # 또는 --policy smolvla
python 05_run_policy_one_board.py --policy act --episodes 3 --max-step 10

# 3) 물체를 찾아 집어 옮기기
cd ..\vision_pick
python 05_pick_place.py                           # 창에서 물체 이름을 적는다. --record를 붙이면 시연으로 녹화

# 4) 시뮬레이션: 시연 생성 → ACT 학습 → 평가
cd ..\mujoco_imitation_learning
python run_pipeline.py                            # 기존 .\run_pipeline.ps1도 그대로 쓸 수 있다
python watch_progress.py                          # 진행 막대 (다른 터미널에서)
```

### Linux

```bash
# 1) 모터·캘리브레이션
cd control_calibration
python 04_calibrate.py --role leader   --port /dev/ttyACM0 --id my_leader --id-offset 6   # 보드 하나: 리더 ID 7~12
python 04_calibrate.py --role follower --port /dev/ttyACM0 --id my_follower              # 로봇 기준값이 있으면 그리퍼만 자동 측정
python 05_teleoperate.py --leader-port /dev/ttyACM0 --follower-port /dev/ttyACM0 --leader-id my_leader --follower-id my_follower --max-step 15
python ui_qt.py                                   # Qt 제어 UI + 3D 미리보기

# 2) 실제 로봇 이미테이션 러닝
cd ../imitation_learning
python 03_record_one_board.py --episodes 10
python 04_train.py --policy act                   # 또는 --policy smolvla
python 05_run_policy_one_board.py --policy act --episodes 3 --max-step 10

# 3) 물체를 찾아 집어 옮기기
cd ../vision_pick
python 05_pick_place.py                           # 창에서 물체 이름을 적는다. --record를 붙이면 시연으로 녹화

# 4) 시뮬레이션: 시연 생성 → ACT 학습 → 평가
cd ../mujoco_imitation_learning
python run_pipeline.py
python watch_progress.py                          # 진행 막대 (다른 터미널에서)
```

하드웨어 없이: `--port sim` (control_calibration), `--sim` (imitation_learning 녹화·실행, vision_pick. 캘리브레이션 파일은 있어야 한다).
각 폴더 README의 예시는 Windows 기준이다. Linux에서는 `COM3`를 `/dev/ttyACM0`로, 경로의 `\`를 `/`로 바꾼다.

### 설치 확인 (로봇 필요 없음, 두 OS 공통)

```
python imitation_learning/tests/test_platform.py
python control_calibration/tests/test_offline.py
python qt_common/tests/test_windows.py
python vision_pick/tests/test_pick.py
python vision_pick/tests/test_align.py
```

## 참고·출처

- [LeRobot](https://github.com/huggingface/lerobot) (Apache-2.0)
- SO-101 하드웨어: [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
- `mujoco_imitation_learning/`과 MuJoCo 모델(`control_calibration/assets/`)은 강의 자료를 바탕으로 수정한 것이다.
  공개 배포 전에 원 자료의 라이선스를 확인할 것.

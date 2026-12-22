# so101-imitation-lab

SO-101 로봇팔로 **텔레오퍼레이션 → 시연 데이터 수집 → 이미테이션 러닝(ACT / SmolVLA) → 실제 로봇 실행**까지
노트북 한 대에서 진행한 실습 프로젝트입니다. Windows와 Linux를 모두 지원합니다.
[HuggingFace LeRobot SO-101 문서](https://huggingface.co/docs/lerobot/so101)와 SO-101 이미테이션 러닝 강의(7~10장)를 따라가면서,
과제 코드를 더 안전하고 완성도 높게 다시 구현했습니다.

## 특징

- **보드 하나로 두 팔 운용**: 제어 보드가 하나뿐이어도 리더·팔로워를 한 버스(COM 포트 하나)에 연결.
  한 팔의 모터 ID를 7~12로 옮기고(`08_shift_ids.py`), 녹화·정책 실행 스크립트를 이 구성에 맞게 작성
  (LeRobot 공식 `lerobot-record`/`lerobot-rollout`은 팔마다 포트가 필요해 이 구성에서 못 씀)
- **7장 캘리브레이션 재구현**: LeRobot 0.7.1과 같은 형식의 calibration JSON, 음수 homing offset 버그 수정,
  범위 검사, 자동 백업, 손으로 안 움직이는 팔로워 그리퍼의 **모터 자동 범위 측정**
- **Qt 제어 UI**: 6축 상태·슬라이더·토크·비상 정지 + **MuJoCo 3D 미리보기** 통합 (웹 아님, PySide6)
- **이미테이션 러닝 파이프라인**: config 파일 하나로 점검 → 녹화 → 학습(ACT, `smolvla_base` 추가 학습) → 평가 → 보충
- **시뮬레이션**: MuJoCo에서 IK 시연 생성 → ACT 학습 → 성공률 평가 (Windows에서 동작하도록 수정)
- **하드웨어 없이 시험**: 가상 모터(`sim`)·가상 카메라로 대부분의 스크립트를 시험 가능

## 폴더 구성

```
control_calibration/        모터 통신·ID 설정·캘리브레이션·텔레옵·Qt UI·MuJoCo 미리보기 (7장)
imitation_learning/         실제 로봇 이미테이션 러닝 단계 스크립트 + config.toml
mujoco_imitation_learning/  MuJoCo 시뮬레이션 ACT (9·10장 기반, Windows 수정)
vision_pick/                글로 적은 물체를 카메라로 찾아 집어 옮기기
qt_common/                  모든 Qt 창이 같이 쓰는 Fluent 모양·크기 조절
tools/                      Windows에서 lerobot-train 실행 보완 (경로·심볼릭 링크 문제)
```

각 폴더의 README에 자세한 사용법이 있습니다.

## 환경

| 항목 | Windows | Linux |
|---|---|---|
| OS | Windows 11 | Ubuntu (X11 데스크톱) |
| 확인한 범위 | 실제 로봇까지 (Linux 지원을 넣기 전 코드) | 가상 로봇까지 (실제 로봇·카메라는 아직) |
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
python 05_pick_place.py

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
python 05_pick_place.py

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
```

## 결과

| 실험 | 결과 |
|---|---|
| 리더-팔로워 텔레옵 (보드 하나) | 동작 확인 |
| 시뮬레이션 ACT (시연 100개, 3만 step, RTX 4060 약 1시간 45분) | 성공률 **20/20**, 목표 위치 오차 0.8~1.0cm |
| 실제 로봇 ACT / SmolVLA | 진행 중 |

## 안전

- 팔로워가 움직이는 스크립트는 시작 전에 확인을 묻고, 종료·오류 시 토크를 끈다.
- 한 주기 이동량 제한(`--max-step`)과 캘리브레이션 범위 제한이 있다. 처음엔 느리게 시작할 것.
- 모터 EEPROM(ID, offset)을 쓰는 스크립트는 쓰기 전에 확인하고, 쓴 뒤 다시 읽어 검증한다.

## 참고·출처

- [LeRobot](https://github.com/huggingface/lerobot) (Apache-2.0)
- SO-101 하드웨어: [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
- `mujoco_imitation_learning/`과 MuJoCo 모델(`control_calibration/assets/`)은 강의 자료를 바탕으로 수정한 것이다.
  공개 배포 전에 원 자료의 라이선스를 확인할 것.

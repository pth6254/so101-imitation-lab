# so101-imitation-lab

SO-101 로봇팔로 **텔레오퍼레이션 → 시연 데이터 수집 → 이미테이션 러닝(ACT / SmolVLA) → 실제 로봇 실행**까지
Windows 노트북 한 대에서 진행한 실습 프로젝트입니다.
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
qt_common/                  모든 Qt 창이 같이 쓰는 윈도우 11 Fluent 모양·크기 조절
tools/                      Windows에서 lerobot-train 실행 보완 (경로·심볼릭 링크 문제)
```

각 폴더의 README에 자세한 사용법이 있습니다.

## 환경

| 항목 | 사용한 것 |
|---|---|
| OS | Windows 11 |
| Python | 3.12 (uv 가상환경) |
| 주요 패키지 | lerobot 0.7.1 (`feetech`, `smolvla`), PyTorch CUDA, mujoco, PySide6, pyserial |
| GPU | RTX 4060 Laptop 8GB (SmolVLA batch 16 학습 가능, 32는 메모리 부족) |
| 기타 | FFmpeg 8 shared (영상 데이터셋) |
| 로봇 | SO-101 리더 + 팔로워 (STS3215, 7.4V), 제어 보드 1개, 그리퍼 카메라 + 노트북 카메라 |

## 설치

```powershell
uv venv --python 3.12
.venv\Scripts\activate
uv pip install "lerobot[feetech,core_scripts,smolvla]==0.7.1" pyside6 mujoco
# GPU용 PyTorch (드라이버에 맞는 CUDA 버전 선택)
uv pip install torch torchvision --index-url https://download.pytorch.org/whl/cu132
# 시뮬레이션 패키지
uv pip install -e mujoco_imitation_learning --no-deps
```

## 빠른 시작

```powershell
# 1) 모터·캘리브레이션 (control_calibration)
cd control_calibration
python 01_find_port.py
python 04_calibrate.py --role leader   --port COM3 --id my_leader --id-offset 6   # 보드 하나: 리더 ID 7~12
python 04_calibrate.py --role follower --port COM3 --id my_follower              # 팔로워는 로봇 기준값이 있으면 그리퍼만 자동 측정
python 05_teleoperate.py --leader-port COM3 --follower-port COM3 --leader-id my_leader --follower-id my_follower --max-step 15
python ui_qt.py                                   # Qt 제어 UI + 3D 미리보기

# 2) 실제 로봇 이미테이션 러닝 (imitation_learning, 설정은 config.toml)
cd ..\imitation_learning
python 00_check_setup.py
python 03_record_one_board.py --episodes 10
python 04_train.py --policy act                   # 또는 --policy smolvla
python 05_run_policy_one_board.py --policy act --episodes 3 --max-step 10

# 3) 시뮬레이션 (mujoco_imitation_learning)
cd ..\mujoco_imitation_learning
.\run_pipeline.ps1                                # 시연 생성 → ACT 학습 → 평가
python watch_progress.py                          # 진행 막대
```

하드웨어 없이: `--port sim` (control_calibration), `--sim` (imitation_learning 녹화·실행).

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

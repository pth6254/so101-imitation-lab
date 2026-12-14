# 9·10장 Windows 실행 안내

원본(`Downloads\so101_imitation_learning-main\09_10_so101_mujoco_imitation_learning`)을 복사해
Windows + LeRobot 0.7.1 + MuJoCo 4.1에서 돌아가도록 최소한만 고친 사본이다.

## 고친 곳 (5군데, 모두 `[Windows/LeRobot 0.7 호환]` 주석)

| 파일 | 내용 |
|---|---|
| `103_.../cli.py` | `MUJOCO_GL=egl`은 Linux에서만 설정 (Windows는 기본 GLFW로 화면 밖 렌더링) |
| `103_.../train.py`, `104_.../train.py` | `dataset_to_policy_features`가 `lerobot.utils.feature_utils`로 이동 → 새 위치 먼저, 실패하면 옛 위치 |
| `103_.../inference.py`, `104_.../inference.py` | `predict_action`이 `lerobot.common.control_utils`로 이동 → 같은 방식 |

`pyproject.toml`은 `lerobot<0.5`, `mujoco<4`로 묶여 있어서 그대로 설치하면 LeRobot이 내려간다.
그래서 `--no-deps`로 설치했다 (필요한 glfw, scipy는 따로 설치).

```powershell
uv pip install --python .venv\Scripts\python.exe --no-deps -e .\mujoco_imitation_learning
uv pip install --python .venv\Scripts\python.exe glfw scipy
```

## 9장 실행 (원고 명령에서 `MUJOCO_GL=egl` 제거)

```powershell
cd C:\Users\user\Desktop\so101-imitation-lab; .venv\Scripts\activate
cd mujoco_imitation_learning

so101-ik demo                     # IK expert 시연 보기 (창)
so101-ik demo --headless          # 창 없이 프레임 수만 확인
so101-ik generate --episodes 100  # data\so101_pick_place 에 시연 데이터셋 생성 (폴더가 비어 있어야 함)
so101-ik train --steps 100000     # outputs\act_so101 에 ACT 체크포인트 (GPU 자동 사용)
so101-ik infer --episodes 10      # 성공률 평가 (창: --ui)
```

## 확인된 성능 (RTX 4060 Laptop, batch 32)

- 학습 약 4.9 step/초 → 30k step 약 1.7시간, 100k step 약 5.7시간
- 2 에피소드 생성 약 15초 → 100 에피소드 약 10~15분 (추정)
- 처음 학습할 때 ResNet18 가중치(45MB)를 내려받는다

## 참고

- `TorchCodec could not load the FFmpeg libraries` 경고는 9장에 영향 없음 (이미지로 저장, 영상 디코딩 안 씀).
  실제 로봇 녹화(`lerobot-record`, 영상 저장)를 할 때는 FFmpeg 설치가 필요하다.
- PyTorch: `torch 2.15.0+cu132`, `torchvision 0.29.1+cu132` (드라이버 621.14, CUDA 13.5 지원)

## 진행 상황 보기 (2026-12-14 추가)
- 터미널에서 `so101-ik train ...`을 직접 실행하면 tqdm 진행 막대(속도·남은 시간·loss)가 나온다.
  로그 파일로 보내면(run_pipeline.ps1) 기존처럼 100 step마다 `step ... loss=...` 줄을 쓴다.
- 백그라운드 파이프라인(run_pipeline.ps1)은 로그를 읽는 진행 막대로 본다 (학습에는 영향 없음):
  `python watch_progress.py` (Ctrl+C로 보기만 종료), `--once`로 한 번만 출력

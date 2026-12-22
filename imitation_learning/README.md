# SO-101 실제 로봇 이미테이션 러닝 (단계별 스크립트)

리더로 시연 → 학습(SmolVLA 추가 학습 / ACT) → 팔로워 자율 실행 → 부족한 부분 보충.
설정은 전부 `config.toml` 한 곳에서 바꾸고, 스크립트는 번호 순서대로 실행한다.

```powershell
cd so101-imitation-lab; .venv\Scripts\activate; cd imitation_learning
```

## ★ 지금 구성: 보드 하나(COM3)에 두 팔 → 이 순서로 진행

LeRobot 공식 `lerobot-record`/`lerobot-rollout`(아래 표의 3·5·6단계)은 팔마다 보드가 따로 있고
모터 ID가 1~6이어야 해서 지금은 쓸 수 없다. 대신 보드 하나용 스크립트를 쓴다 (데이터 형식은 같음).

| 순서 | 명령 | 하는 일 |
|---|---|---|
| 0 | `python 00_check_setup.py` | 포트(ID 1~12), 캘리브레이션, 카메라, GPU 점검 |
| 1 | `python camera_preview.py` | 연결된 카메라 전체 확인 (역할·fps·끊김), front 카메라를 작업 영역에 맞추고 고정 |
| 2 | `python 03_record_one_board.py --episodes 10` | 시연 녹화 (처음엔 10개로 끝까지 시험 → 이후 `--resume`으로 추가) |
| 3 | `python 04_train.py --policy act` / `--policy smolvla` | 학습 (그대로 사용) |
| 4 | `python 05_run_policy_one_board.py --policy act --episodes 3 --max-step 10` | 정책이 팔로워를 움직임, 매번 성공 y/n → `results\eval_results.csv` |
| 5 | `python 03_record_one_board.py --resume --episodes 10` | 실패한 상황만 보충 녹화 → 3으로 |

녹화 키 (콘솔 창을 클릭해 둔 상태): `→`/`n`/Space 일찍 끝냄, `←`/`r` 이번 것 버리고 다시, `Esc`/`q` 종료.
리셋 중 `←`는 방금 녹화한 에피소드를 버린다. 에피소드 저장(영상 인코딩)에 약 17초 걸린다 (640×480 카메라 2대, 20초 기준).

정책 실행 안전장치: 한 주기 이동량 제한(`--max-step`, 기본 20), 캘리브레이션 범위 밖 목표는 잘림,
Esc/Ctrl+C/오류 시 팔로워 토크 OFF. 처음엔 `--max-step 10`으로 느리게.

하드웨어 없이 시험: 두 스크립트 모두 `--sim` (가상 모터·카메라).

### 로봇이 스스로 시연 만들기

리더 팔로 조종하는 대신, `vision_pick`이 물체를 집어 옮기는 동작을 같은 형식의 시연으로 저장할 수 있다.
완료한 동작만 저장한다. 가상 로봇으로만 시험했고 실제 녹화는 아직이다. 이름과 작업 문장은 `config.toml`의 `[demo]`에 있다.

```powershell
cd ..\vision_pick
python 05_pick_place.py --text 건전지 --record                          # → data\so101_battery_pick
cd ..\imitation_learning
python 04_train.py --policy act --dataset-name so101_battery_pick
python 05_run_policy_one_board.py --name act_so101_battery_pick --max-step 10
```

## 0. 처음 한 번: config.toml 채우기

| 항목 | 정하는 방법 |
|---|---|
| `follower_port`, `leader_port` | `python ..\control_calibration\01_find_port.py` (USB를 뽑았다 꽂아 구분) |
| `[[cameras]] index` | `python 00_check_setup.py --scan-cameras` → `results\camera_check\scan_index*.jpg` 사진으로 확인 |
| `[task] description` | 영어 한 문장. SmolVLA는 이 문장을 입력으로 쓰므로 녹화·평가 때 같게 유지 |
| `[dataset] name` | 작업마다 다른 이름 (같은 이름이면 덮어쓰기 대신 실행을 거부함) |

## 단계

| 단계 | 명령 | 하는 일 |
|---|---|---|
| 0 | `python 00_check_setup.py` | 포트·모터 ID·캘리브레이션·카메라·GPU·FFmpeg·데이터 현황 점검 (읽기만) |
| 1 | `python 01_calibrate.py --role both` | 팔로워·리더 캘리브레이션 → 우리 도구용 + LeRobot용 JSON 저장 |
| 2 | `python 02_teleop_check.py --preview` | 리더 자세를 MuJoCo 3D로 확인 (팔로워 안 움직임) |
|   | `python 02_teleop_check.py` | 실제 텔레옵, 느리게 (max-step 15). `--fast`, `--smooth 0.3` |
|   | `python 02_teleop_check.py --lerobot` | 녹화와 같은 경로(lerobot-teleoperate)로 마지막 확인 |
| 3 | `python 03_record.py` | 시연 녹화 (기본 50개 × 20초). 나눠서 하려면 `--episodes 10` 후 `--resume` |
| 4 | `python 04_train.py --policy smolvla` | `lerobot/smolvla_base`에 내 데이터로 추가 학습 |
|   | `python 04_train.py --policy act` | 같은 데이터로 ACT 처음부터 학습 (비교용) |
| 5 | `python 05_evaluate.py --policy act` | 팔로워 자율 실행 10회 → 성공 수 입력 → `results\eval_results.csv` |
|   | `python 05_evaluate.py --policy act --free 30` | 녹화 없이 30초 동작만 보기 |
| 6 | `python 06_dagger.py --policy act` | 정책 실행 중 틀릴 때 리더로 수정 → `data\<name>_dagger` |
| 7 | `python 07_merge_dagger.py` | 원래 시연 + 수정 데이터 합치기 → 4단계로 재학습 |

모든 스크립트: `--dry-run`(실행할 명령만 출력), `--config 다른설정.toml`, `-h`(도움말).

## 녹화·평가 중 키

| 키 | 녹화 / 평가 (episodic) | DAgger |
|---|---|---|
| → | 에피소드(또는 리셋)를 일찍 끝냄 | |
| ← | 이번 에피소드 버리고 다시 | |
| Esc | 종료 (그때까지 것은 저장) | |
| Space | | 정책 일시정지 / 재개 |
| Tab | | 리더로 수정 녹화 시작 / 끝 |

## 저장 위치

```
so101-imitation-lab\
├─ data\<name>\                  녹화한 시연 (LeRobot 데이터셋 v3)
├─ data\<name>_dagger\           DAgger 수정 데이터
├─ data\eval\eval_...\           평가 실행 장면
├─ outputs\<policy>_<name>\checkpoints\<step>\pretrained_model\   학습 결과 (last = 마지막)
└─ imitation_learning\results\   카메라 점검 사진, eval_results.csv
```
HF Hub에는 아무것도 올리지 않는다 (`push_to_hub=false`, trackio 끔).

## 안전장치

- 기존 데이터셋·출력 폴더가 있으면 덮어쓰지 않고 거부 (`--resume` 또는 새 이름 안내)
- 녹화가 연결 실패 등으로 0개에서 끝나면 빈 폴더 자동 정리 (녹화된 것이 있으면 절대 안 지움)
- 팔로워가 움직이는 단계(3, 5, 6)는 시작 전에 확인 질문 (`-y`로 생략)
- `--resume` 녹화 시 데이터셋과 config의 카메라 구성이 다르면 거부
- 학습은 Windows 문제를 고친 `..\tools\lerobot_train_win.py`로 실행

## 확인한 것 (Windows, RTX 4060 Laptop)

| 항목 | 결과 |
|---|---|
| 00_check_setup.py | 실제 COM3 팔 모터 ID 1~6 응답, GPU·FFmpeg 정상 |
| 04_train.py (ACT) | 공식 SO-101 데이터셋(카메라 2대, 640×480)으로 300 step: **약 3.4 step/초, 3.7 GB** → 3만 step ≈ 2.5시간 |
| 04_train.py (SmolVLA) | batch 16 ≈ 1.6 step/초, 4.9 GB → 2만 step ≈ 3.5시간 (tools\README.md) |
| 02·03·05·06이 만드는 LeRobot 명령 | 가짜 포트로 인자 파싱 통과 확인 (하드웨어 연결 단계까지 진행) |
| 05 rollout | 정책 카메라 이름 검사까지 통과 확인 |
| 07_merge_dagger.py | 작은 합성 데이터셋으로 3 + 2 = 5 에피소드 병합 확인 |
| 실제 녹화 → ACT 학습 → 자율 실행 (2026-12-15 이후) | 끝까지 실행됨. 시연 10개·12,000 step 모델은 성공 0. 그리퍼를 바꿔 데이터를 다시 모으는 중 |

## 문제 해결

| 증상 | 확인 |
|---|---|
| `Could not connect on port` | 포트 번호, 다른 프로그램(Qt UI 등)이 포트를 쓰는 중인지 |
| 카메라 열 수 없음 | `--scan-cameras`로 번호 재확인, USB 직결, 데이터용 케이블 |
| `Visual feature mismatch` | 평가 때 카메라 이름이 학습 데이터와 다름 → config.toml 카메라 이름을 녹화 때와 같게 |
| 학습 메모리 부족 | `--batch-size`를 절반으로 |
| 학습이 끊김 | `python 04_train.py --policy act --resume` |

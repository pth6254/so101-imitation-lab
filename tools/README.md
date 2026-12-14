# tools: Windows용 LeRobot 보조 도구

## lerobot_train_win.py

`lerobot-train`과 인자가 같다. Windows에서 생기는 두 문제만 고친다 (LeRobot 코드는 수정하지 않음).

| 문제 (LeRobot 0.7.1 + Windows) | 해결 |
|---|---|
| `--policy.path=lerobot/smolvla_base`가 `lerobot\smolvla_base`로 바뀌어 다운로드 실패 | 먼저 내려받아 로컬 경로로 넘김 |
| 체크포인트 끝에 `checkpoints/last` 심볼릭 링크 생성 실패 (WinError 1314) | 권한이 필요 없는 정션(junction)으로 생성 |

## SmolVLA 추가 학습 (기초 모델 smolvla_base + 내 데이터)

```powershell
cd C:\Users\user\Desktop\so101-imitation-lab; .venv\Scripts\activate

python tools\lerobot_train_win.py `
  --policy.path=lerobot/smolvla_base `
  --dataset.repo_id=<내 데이터셋 repo_id> `
  --rename_map='{\"observation.images.<내 카메라1>\": \"observation.images.camera1\", \"observation.images.<내 카메라2>\": \"observation.images.camera2\"}' `
  --batch_size=16 --steps=20000 `
  --policy.device=cuda --policy.push_to_hub=false `
  --trackio.enable=false --save_checkpoint_to_hub=false `
  --output_dir=outputs\smolvla_my_task --job_name=smolvla_my_task
```

- `smolvla_base`의 카메라 입력 이름은 `camera1~3`이다. 내 데이터셋 카메라 이름을 `--rename_map`으로 연결한다 (카메라가 2대면 2개만).
- PowerShell에서 JSON 인자 따옴표가 깨지면 Python에서 `subprocess.run([...])` 리스트로 실행한다.
- LeRobot 0.7.1은 W&B 대신 `trackio`를 쓴다 (`--wandb.*` 인자는 없음).

## 이 PC(RTX 4060 Laptop 8GB)에서 측정한 값

시험 데이터: `lerobot/svla_so101_pickplace` (공식 SO-101, 50 에피소드, 카메라 2대)

| batch | GPU 메모리 | 속도 | 비고 |
|---|---|---|---|
| 8 | 약 3.2 GB | 3.1 step/초 (25 샘플/초) | |
| **16** | **약 4.9 GB** | **1.6 step/초 (26 샘플/초)** | **권장** |
| 32 | 8 GB 초과 | – | 메모리 부족 (OOM) |

- 학습하는 파라미터는 1억 개(전체 4.5억 개 중 행동 생성 부분만, 이미지 인코더는 고정)
- batch 16 × 20,000 step ≈ 3.5시간 (추정)
- 60 step 시험에서 loss 1.26 → 0.35로 감소, 체크포인트 저장·`last` 정션 생성 확인

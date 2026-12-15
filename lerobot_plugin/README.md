# lerobot_robot_so101_shared: 보드 하나로 공식 LeRobot 쓰기

모터 보드 하나(COM 포트 하나)에 SO-101 리더와 팔로워를 함께 연결한 상태에서
공식 `lerobot-teleoperate`, `lerobot-record`, `lerobot-rollout`을 쓰게 해 주는 LeRobot 플러그인입니다.
LeRobot 설치 파일은 수정하지 않습니다.

| type | 장치 | 모터 ID | 캘리브레이션 파일 (기본) |
|---|---|---|---|
| `so101_follower_shared` | 팔로워 (로봇) | 1~6 (`--robot.id_offset`, 기본 0) | `control_calibration/calibration/follower/<id>.json` |
| `so101_leader_shared` | 리더 (텔레옵) | 7~12 (`--teleop.id_offset`, 기본 6) | `control_calibration/calibration/leader/<id>.json` |

- 같은 포트를 쓰는 두 장치는 **연결 하나를 함께 씁니다**. 마지막 장치가 닫을 때 포트가 닫힙니다.
- 캘리브레이션은 `04_calibrate.py`로 만든 파일을 그대로 읽습니다. 다른 폴더를 쓰려면 `--robot.calibration_dir` / `--teleop.calibration_dir` 또는 환경변수 `SO101_CALIB_DIR`.
- 팔로워 장치 이름은 공식과 같은 `so101_follower`라서, 녹화한 데이터셋의 `robot_type`이 공식과 같습니다.
- 두 장치의 모터 ID가 겹치면 시작할 때 거부합니다.

## 설치 (한 번만)
```powershell
cd C:\Users\user\Desktop\so101-imitation-lab
uv pip install --python .venv\Scripts\python.exe --no-deps -e .\lerobot_plugin
```
LeRobot은 이름이 `lerobot_robot_`으로 시작하는 설치 패키지를 자동으로 불러옵니다. 따로 import할 필요가 없습니다.

## 사용
```powershell
.venv\Scripts\activate

# 1) 텔레옵 (처음엔 max_relative_target으로 한 번에 움직이는 양 제한)
lerobot-teleoperate `
  --robot.type=so101_follower_shared --robot.port=COM3 --robot.id=my_follower --robot.max_relative_target=10 `
  --teleop.type=so101_leader_shared  --teleop.port=COM3 --teleop.id=my_leader

# 2) 녹화 (HF Hub에 올리지 않음)
lerobot-record `
  --robot.type=so101_follower_shared --robot.port=COM3 --robot.id=my_follower `
  --robot.cameras="{ front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}, wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30} }" `
  --teleop.type=so101_leader_shared --teleop.port=COM3 --teleop.id=my_leader `
  --dataset.repo_id=local/so101_pick_cube_official --dataset.root=data\so101_pick_cube_official `
  --dataset.single_task="Pick up the red cube and place it on the plate" `
  --dataset.num_episodes=10 --dataset.episode_time_s=20 --dataset.reset_time_s=10 `
  --dataset.push_to_hub=false

# 3) 정책 실행: 리더가 필요 없으므로 팔로워만 (공식 so101_follower로도 가능)
lerobot-rollout --robot.type=so101_follower_shared --robot.port=COM3 --robot.id=my_follower ...
```
`robot.connect()`는 공식과 똑같이 팔로워 모터 설정(PID, 동작 모드, 그리퍼 토크 제한)을 씁니다.

## 시험 (하드웨어 없이)
```powershell
.venv\Scripts\python.exe -m unittest discover -s lerobot_plugin\tests -v
```

# 07장 SO-101 모터 제어·캘리브레이션: 개선 구현

원본 `so101_imitation_learning-main/07_so101_control_calibration`의 흐름(드라이버 → ID 설정 →
캘리브레이션 → 텔레오퍼레이션)을 따른다. LeRobot 0.7.1의 실제 동작(`motors_bus.py`,
`so_follower.py`, rustypot STS3215 레지스터 정의)과 대조해 다시 구현했다. 사용하는 라이브러리는 pyserial뿐이다.

## 파일 대응표

| 이 폴더 | 원본 07 | HF 문서 / LeRobot |
|---|---|---|
| `feetech_bus.py` | `motor_control.py`, `202_feetech_motor_con.py` | 내부 SerialMotorsBus (rustypot) |
| `01_find_port.py` | (없음) | `lerobot-find-port` |
| `02_setup_motors.py` | `201_motor_id_setting.py` | `lerobot-setup-motors` |
| `03_monitor.py` | `position_test.py` | - |
| `04_calibrate.py` | `203_*` (`--joints`로 1축), `205_*` (6축) | `lerobot-calibrate` |
| `05_teleoperate.py` | `204_*` (1축), `206_*` (6축) | `lerobot-teleoperate` |
| `06_compare_calibration.py` | (없음) | 결과 비교·검증 |
| `ui_qt.py`, `so101_controller.py` | (없음) | 제어 UI (Qt 데스크톱 앱) |
| `07_mujoco_preview.py`, `assets/` | (없음, 9·10장 MuJoCo 모델 사용) | 실제 팔 자세를 MuJoCo 가상 SO-101로 미리보기 (별도 창) |
| `08_shift_ids.py` | (없음) | 보드 하나에 두 팔: 리더 모터 ID 1~6 → 7~12 (`--reverse`로 복구). 이후 `--id-offset 6`, 텔레옵은 같은 포트 |
| `mujoco_arm.py`, `mujoco_view.py` | (없음) | MuJoCo 변환·모델 공통 코드, Qt UI용 3D 위젯 |
| `arm_reference.py` | (없음) | 로봇 기준값: 팔로워를 다시 캘리브레이션해도 관절 값이 틀어지지 않게 지킨다 |
| `09_auto_range.py`, `10_check_pair.py` | (없음) | 모터가 스스로 그리퍼 범위 재기, 리더-팔로워 짝 점검 |
| `sim_serial.py`, `tests/` | (없음) | 하드웨어 없이 시험 |

## 제어 UI (Qt)

```powershell
python ui_qt.py
```

- **연결과 진단:** 포트 선택·연결, 모터 스캔. 6축의 위치(raw·각도), 전압, 온도, 부하, **축별 통신 성공률**(초록 95% 이상 / 주황 / 빨강)을 실시간으로 보여 준다.
- **제어:** 축별·전체 토크 ON/OFF, 슬라이더와 ±20/±100/가운데 버튼으로 위치를 지정한다.
- **안전장치:**
  - 토크를 켜면 목표를 현재 위치로 먼저 맞추므로 팔이 튀지 않는다.
  - 목표는 허용 범위(모터 limit 또는 선택한 캘리브레이션) 안으로 제한되고, 천천히 이동한다.
  - **비상 정지는 버튼 또는 Space / Esc 키**. broadcast로 전체 토크를 즉시 끈다.
  - 창을 닫으면 UI에서 켠 축의 토크를 끈다.
- **3D 미리보기 (MuJoCo):** 오른쪽 패널에 실제 팔의 자세를 가상 SO-101로 실시간 표시한다.
  - 마우스: 드래그 = 회전, 오른쪽 드래그 = 이동, 휠 = 확대/축소, 더블클릭 = 시점 초기화
  - **방향 반전 ▾:** 실제 팔과 반대로 움직이는 관절을 화면에서만 뒤집는다(모터에는 쓰지 않음)
  - 카드의 각도와 3D 화면의 값은 같은 식(LeRobot degrees, 그리퍼 0~100%)으로 계산한다
  - MuJoCo가 그린 이미지를 Qt 위젯에 표시하는 방식이라 별도 창이 뜨지 않는다. mujoco가 없으면 안내 문구만 나오고 나머지 기능은 그대로 쓸 수 있다.
  - 공통 코드: `mujoco_arm.py`(변환·모델), `mujoco_view.py`(Qt 위젯)
- 시리얼 통신은 `so101_controller.py`의 작업 스레드가 전담한다. 그래서 통신이 느리거나 실패해도 화면이 멈추지 않는다.
- 필요 패키지: `pyside6`, `mujoco` (`uv pip install pyside6 mujoco`)

## MuJoCo 가상 로봇 미리보기

```powershell
python 07_mujoco_preview.py --port COM4 --role leader --id my_leader   # 리더 자세를 3D로
python 07_mujoco_preview.py --port COM3                                # JSON 없이 모터의 offset/limit 사용
python 07_mujoco_preview.py --port sim                                 # 하드웨어 없이
```

- **용도:** 텔레옵 전에 리더를 움직여 보고, 화면 속 로봇이 같은 방향·범위로 움직이는지 확인한다. 실제 팔로워에 토크를 켜기 전에 캘리브레이션이 틀린 관절을 찾을 수 있다.
- **변환:** LeRobot 기본(degrees)과 같다. 가동 범위 가운데 = 0 rad, 그리퍼는 0~100%를 모델 범위에 대응한다. `so101_new_calib` 모델이 이 기준으로 만들어져 있다.
- **방향이 반대인 관절:** `--flip wrist_roll,gripper`처럼 뒤집는다.
- **안전:** 모터에는 아무것도 쓰지 않는다(읽기 전용). 물리 시뮬레이션 없이 각도를 바로 넣어서 보여 준다.
- **Windows:** `uv pip install mujoco`로 끝난다. 별도 설치나 `MUJOCO_GL` 설정이 필요 없다(원고의 `MUJOCO_GL=egl`은 Linux 전용).
- 한 포트는 한 프로그램만 열 수 있다. 미리보기 중에는 같은 포트로 UI나 텔레옵을 실행할 수 없다.
- 모델 파일 `assets/so101_new_calib.xml`과 `assets/meshes/`는 09_10장 자료에서 복사했다.

## 원본 대비 개선점

| 구분 | 원본 07 | 개선 구현 |
|---|---|---|
| 음수 homing_offset | `& 0xFFFF` (2의 보수) → 잘못 기록됨 | sign-magnitude(bit 11), LeRobot과 같음 |
| Present/Goal_Position | `& 0x0FFF`로 자름 | sign-magnitude(bit 15) 디코딩 |
| EEPROM 잠금 | 203/205는 잠금 해제 없이 씀 | 토크 OFF + Lock 0으로 쓴 뒤 다시 읽어 검증 |
| 응답 검증 | 길이만 확인 | 헤더·ID·체크섬·에러 비트 확인, 재시도 |
| ID 설정 | 현재 ID를 손으로 입력, baudrate 미설정 | 모든 baudrate 탐색, 모터 2개 이상이면 중단, 모델 확인, ID와 baudrate 설정 후 재확인 |
| 범위 측정 | 양 끝에서 ENTER (한 점) | 움직이는 동안 연속 기록 (`--mode enter`로 원본 방식도 가능) |
| wrist_roll | 일반 관절처럼 측정 | 0~4095 고정 (LeRobot과 같음) |
| 결과 점검 | min==max만 확인 | 범위가 좁거나 가운데 자세(2047)가 범위 밖·끝 근처면 저장하지 않고 [범위만 다시 / 가운데부터 다시 / 그대로 저장 / 중단]을 고르게 함 (10장 방식 강화, `--force`로 무시) |
| 저장 | 그대로 덮어씀 | 임시 파일에 쓴 뒤 교체(원자적 저장). 기존 파일은 `backups/<id>.backup_날짜시간.json`으로 보관 (10장 방식) |
| 떨림 | 없음 | `--smooth α` EMA 필터 (8장의 α=0.3). 필터 상태를 실수로 유지하고 팔로워 현재 위치에서 시작. 기본은 끔 |
| leader/follower | 같은 코드가 파일 2개로 중복 | `--role` 하나로 처리, 포트는 인자로 받음 |
| 정규화 | 204는 -100~100, 206은 0~1이고 drive_mode 무시 | degrees(LeRobot 0.7.1 기본) / -100~100, 그리퍼 0~100, drive_mode 반영 |
| 통신 | 206은 관절마다 따로 12회 | sync read/write 각 1회 |
| 루프 주기 | 206은 제어 없음 | `--fps` 고정 주기 |
| 시작 순간 | 팔로워가 바로 목표로 튐 | 현재 위치를 목표로 쓴 뒤 토크 ON, `--max-step`으로 속도 제한 |
| 모터 설정값 확인 | 없음 | 모터의 offset/limit이 JSON과 다르면 다시 씀 |
| 팔로워 설정 | 없음 | P16/I0/D32, 그리퍼 토크·전류 제한 (LeRobot과 같음) |
| 종료 | Ctrl+C일 때만 토크 OFF | 연속 통신 실패 시 정지, 어떤 경우든 finally에서 토크 OFF |
| 호환성 | 형식만 비슷함 | JSON이 LeRobot `MotorCalibration`과 같음. `--export-lerobot`으로 `lerobot-teleoperate`에서 바로 사용 가능 |

## 실행 순서 (Windows 기준)

```powershell
cd so101-imitation-lab
.venv\Scripts\activate
cd control_calibration

# 0) 하드웨어 없이 먼저 시험
python -m unittest discover -s tests -v

# 1) 포트 찾기 (리더·팔로워 각각)
python 01_find_port.py

# 2) 모터 ID 설정: 모터를 하나씩 연결하라는 안내를 따른다
python 02_setup_motors.py --role follower --port COM3
python 02_setup_motors.py --role leader   --port COM4

# 3) 6개 모터가 모두 응답하는지 확인
python 03_monitor.py --port COM3 --scan
python 03_monitor.py --port COM3

# 4) 캘리브레이션
python 04_calibrate.py --role follower --port COM3 --id my_follower
python 04_calibrate.py --role leader   --port COM4 --id my_leader

# 5) 정규화 값 확인: 같은 자세에서 리더와 팔로워 각도가 비슷해야 한다
python 03_monitor.py --port COM3 --role follower --id my_follower
python 03_monitor.py --port COM4 --role leader   --id my_leader

# 5-1) MuJoCo로 리더 자세 미리보기: 화면 속 로봇이 리더와 같은 방향으로 움직이는지 확인
python 07_mujoco_preview.py --port COM4 --role leader --id my_leader

# 6) 텔레오퍼레이션
python 05_teleoperate.py --leader-port COM4 --follower-port COM3 --leader-id my_leader --follower-id my_follower

# 6-1) 팔로워가 떨리면 EMA 필터 추가 (작을수록 부드럽지만 늦게 따라옴)
python 05_teleoperate.py ... --smooth 0.3
```

1축 실습(원본 203/204)은 `--joints shoulder_pan`을 붙이면 된다. 하드웨어 없이 해 보려면 포트에 `sim`을 쓴다.

```powershell
python 04_calibrate.py --role follower --port sim --id simF --auto 4.5
```

## LeRobot 공식 결과와 비교하기 (과제 검증)

```powershell
# 공식 도구로 같은 팔을 캘리브레이션
lerobot-calibrate --robot.type=so101_follower --robot.port=COM3 --robot.id=my_awesome_follower_arm

# 내 결과와 비교 (offset 차이를 보정한 '물리적 끝 위치' 차이를 도 단위로 보여준다)
python 06_compare_calibration.py --role follower --mine my_follower --lerobot my_awesome_follower_arm

# 전원을 껐다 켠 뒤에도 모터 EEPROM에 값이 남았는지 확인
python 06_compare_calibration.py --a calibration\follower\my_follower.json --port COM3
```

반대 방향 검증도 할 수 있다. `04_calibrate.py ... --export-lerobot`으로 저장하고
`lerobot-teleoperate`에서 같은 id를 쓰면, 내 캘리브레이션으로 공식 텔레옵이 동작하는지 볼 수 있다.

> 두 도구는 시작할 때 모터의 offset/limit을 자기 JSON 값으로 다시 쓴다.
> 마지막에 사용한 쪽의 값이 모터에 남는다.

## 안전 수칙
- `02_setup_motors.py`는 모터를 **하나씩만** 연결한 상태에서 실행한다.
- 첫 텔레옵은 팔로워 주변을 비우고 `--max-step 15` 정도로 느리게 시작한다.
- 리더와 팔로워의 움직이는 방향이 반대인 관절이 있으면, 그 관절을 `04_calibrate.py --inverted <관절>`로 다시 캘리브레이션한다.
- 원본 폴더에 있는 `full_arm_calibration_*.json`은 예시 값이다(리더와 팔로워가 같음). 사용하지 않는다.

## 검증 범위
- 프로토콜 인코딩, 정규화, 가상 버스, 전체 스크립트 흐름(가상 SO-101), LeRobot `MotorCalibration`과의 JSON 호환을 `tests/`에서 시험했다.
- 레지스터 주소, 부호 비트, baudrate 표는 설치된 LeRobot 0.7.1의 rustypot STS3215 정의와 대조했다.
- 실제 SO-101에서 캘리브레이션과 리더-팔로워 텔레옵(보드 하나)을 확인했다 (Windows).
- 팔로워는 `vision_pick/05_pick_place.py`의 [로봇팔 캘리브레이션] 버튼으로도 할 수 있다. 이 창은 가상 로봇으로만 시험했다.

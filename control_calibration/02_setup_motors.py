"""
[HF 문서: lerobot-setup-motors / 원본: 201_motor_id_setting.py]  모터 ID·baudrate 설정

    python 02_setup_motors.py --role follower --port COM3
    python 02_setup_motors.py --role leader   --port COM4
    python 02_setup_motors.py --role follower --port COM3 --joints gripper   # 한 개만 다시

원본 201과 다른 점
  - 현재 ID를 손으로 입력하지 않는다. 모든 baudrate에서 broadcast ping으로 모터를 찾는다.
  - 버스에 모터가 2개 이상 보이면 쓰지 않고 멈춘다 (ID 충돌·잘못된 변경 방지).
  - 모델 번호(STS3215=777)를 확인한다.
  - ID와 함께 baudrate도 1,000,000으로 맞춘다 (LeRobot과 같음).
  - 바꾼 뒤 새 ID·새 baudrate로 다시 ping해서 성공을 확인하고 EEPROM을 잠근다.
  - 그리퍼(6)부터 shoulder_pan(1)까지 LeRobot과 같은 순서로 안내한다.

모터는 반드시 하나씩만 보드에 연결한다.
"""

import argparse
import time

from feetech_bus import BAUD_TABLE, BAUD_TO_VALUE, MODEL_STS3215, FeetechError
from so101_common import add_common_args, open_bus, parse_joints, prompt


def find_single_motor(bus, target_baud: int):
    """target_baud를 먼저, 그다음 나머지 baudrate를 차례로 훑어 (baud, id)를 찾는다."""
    order = [target_baud] + [b for b in BAUD_TABLE.values() if b != target_baud]
    for baud in order:
        bus.set_baudrate(baud)
        ids = bus.broadcast_ping()
        if len(ids) > 1:
            raise SystemExit(f"{baud}bps에서 모터 {ids}가 동시에 보입니다. 설정할 모터 하나만 연결하세요.")
        if ids:
            return baud, ids[0]
    return None, None


def setup_one(bus, joint: str, new_id: int, target_baud: int):
    baud, cur_id = find_single_motor(bus, target_baud)
    if baud is None:
        raise SystemExit(f"'{joint}' 모터를 찾지 못했습니다. 3핀 케이블과 보드 전원을 확인하세요.")
    model = bus.read(cur_id, "Model_Number")
    if model != MODEL_STS3215:
        raise SystemExit(f"모델 번호 {model} (STS3215는 {MODEL_STS3215}). 다른 모터가 연결된 것 같습니다.")
    print(f"  발견: ID {cur_id}, {baud}bps, model {model}")

    bus.write(cur_id, "Torque_Enable", 0)
    bus.write(cur_id, "Lock", 0)  # EEPROM 쓰기 허용
    if cur_id != new_id:
        bus.write(cur_id, "ID", new_id)  # 응답은 이전 ID로 온다
        time.sleep(0.05)
    if baud != target_baud:
        bus.write(new_id, "Baud_Rate", BAUD_TO_VALUE[target_baud])  # 응답은 이전 baudrate로 온다
        time.sleep(0.05)

    bus.set_baudrate(target_baud)
    if not bus.ping(new_id):
        raise SystemExit(f"설정 후 ID {new_id} @ {target_baud}bps 응답이 없습니다. 다시 실행하세요.")
    bus.write(new_id, "Lock", 1)
    print(f"  '{joint}' 모터 ID를 {new_id}로 설정 ({target_baud}bps)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--role", choices=["follower", "leader"], required=True)
    ap.add_argument("--port", required=True, help='예: COM3, /dev/ttyACM0, 시뮬레이션은 "sim"')
    ap.add_argument("--joints", help="예: gripper,wrist_roll  (생략하면 6개 전부)")
    ap.add_argument("--auto", action="store_true", help="Enter를 기다리지 않음 (sim 시험용)")
    add_common_args(ap)
    args = ap.parse_args()

    joints = parse_joints(args.joints, args.id_offset)
    target_baud = args.baudrate
    if target_baud not in BAUD_TO_VALUE:
        raise SystemExit(f"지원 baudrate: {sorted(BAUD_TO_VALUE)}")

    print(f"[{args.role}] 모터 설정: 모터를 하나씩 연결하라는 안내를 따르세요.")
    with open_bus(args.port, args, sim_motors=[]) as bus:
        configured = []
        for joint, new_id in reversed(list(joints.items())):  # gripper → shoulder_pan
            if args.port == "sim":  # 가상: 공장 출고 상태(ID 1) 모터 하나만 연결된 것처럼
                from sim_serial import SimMotor
                bus.ser.motors = [SimMotor(1)]
            prompt(f"\n보드에 '{joint}' 모터 하나만 연결하고 ENTER", args.auto)
            try:
                setup_one(bus, joint, new_id, target_baud)
            except FeetechError as e:
                raise SystemExit(f"통신 오류: {e}")
            configured.append((joint, new_id))
    print("\n완료:", ", ".join(f"{j}={i}" for j, i in configured))
    print("이제 모터들을 데이지체인으로 모두 연결하고 03_monitor.py로 6개가 모두 응답하는지 확인하세요.")


if __name__ == "__main__":
    main()

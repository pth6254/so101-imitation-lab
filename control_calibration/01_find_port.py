"""
[HF 문서: lerobot-find-port]  리더·팔로워 보드의 포트 찾기

    python 01_find_port.py          # USB를 뽑았다 꽂는 방식으로 어느 포트인지 찾기
    python 01_find_port.py --list   # 현재 포트 목록만 보기

모터를 움직이지 않는다. Windows는 COM3, Linux는 /dev/ttyACM0 같은 이름이 나온다.
"""

import argparse

from serial.tools import list_ports


def ports() -> dict[str, str]:
    return {p.device: f"{p.description} [{p.hwid}]" for p in list_ports.comports()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action="store_true", help="포트 목록만 출력")
    args = ap.parse_args()

    before = ports()
    print("현재 포트:")
    for dev, desc in sorted(before.items()):
        print(f"  {dev:<12} {desc}")
    if args.list:
        return
    if not before:
        raise SystemExit("포트가 없습니다. 보드의 USB와 전원을 확인하세요.")

    input("\n찾으려는 보드(리더 또는 팔로워)의 USB 케이블을 뽑고 ENTER")
    after = ports()
    gone = sorted(set(before) - set(after))
    if len(gone) == 1:
        print(f"\n이 보드의 포트는 '{gone[0]}' 입니다. ({before[gone[0]]})")
        print("케이블을 다시 꽂으세요. 다른 팔에 대해서도 한 번 더 실행하세요.")
    elif not gone:
        print("\n사라진 포트가 없습니다. 케이블을 실제로 뽑았는지 확인하세요.")
    else:
        print(f"\n여러 포트가 사라졌습니다: {gone}. 하나씩 다시 시도하세요.")


if __name__ == "__main__":
    main()

"""
물체 단어표 (01·04·05번이 사용). 단어를 더하려면 아래 표에 한 줄씩 적는다.

물체 찾기 모델은 영어만 이해한다. 모델이 학습한 사진 자료(Objects365)에 있는 이름을 되도록 그대로 썼다.
찾을 수 있다고 모두 잡을 수 있는 것은 아니다: 세워 둔 캔·종이컵은 pick.py의 ROUND, 나머지는 눕혀 둔 납작한 물체만.
"""

import re

# 로봇이 잡는 법을 아는 물체. 실제 화면에서 점수가 높게 나온 이름이다 ("can"은 0.36, "beverage can"은 0.89)
KINDS = ("snack bag", "beverage can", "white paper cup")
BAG, CAN, CUP = KINDS

COLORS = {
    "빨간색": "red", "빨간": "red", "빨강": "red", "파란색": "blue", "파란": "blue", "파랑": "blue",
    "노란색": "yellow", "노란": "yellow", "노랑": "yellow", "초록색": "green", "초록": "green", "녹색": "green",
    "검은색": "black", "검은": "black", "검정": "black", "흰색": "white", "하얀": "white", "흰": "white",
    "회색": "gray", "갈색": "brown", "주황색": "orange color", "보라색": "purple", "분홍색": "pink", "투명한": "transparent",
}
OBJECTS = {
    # 과자·음료
    "과자 봉지": BAG, "과자봉지": BAG, "과자": BAG, "봉지": BAG,
    "음료수 캔": "can", "캔커피": "can", "캔": "can", "깡통": "can",
    "종이컵": "paper cup", "종이 컵": "paper cup", "컵": "cup", "머그컵": "mug", "유리컵": "drinking glass", "와인잔": "wine glass",
    "텀블러": "tumbler", "물병": "bottle", "페트병": "bottle", "병": "bottle", "컵라면": "cup noodles",
    "사탕": "candy", "초콜릿": "chocolate bar", "쿠키": "cookies", "빵": "bread", "달걀": "egg", "계란": "egg",
    # 과일
    "사과": "apple", "바나나": "banana", "오렌지": "orange", "귤": "tangerine", "레몬": "lemon", "딸기": "strawberry", "포도": "grape",
    # 문구
    "볼펜": "pen", "펜": "pen", "연필": "pencil", "매직": "marker", "마커": "marker", "형광펜": "highlighter pen",
    "지우개": "eraser", "자": "ruler", "줄자": "tape measure", "풀": "glue stick", "테이프": "tape", "스테이플러": "stapler",
    "가위": "scissors", "칼": "knife", "커터칼": "utility knife", "필통": "pencil case", "계산기": "calculator",
    "포스트잇": "sticky note", "메모지": "notepaper", "공책": "notebook", "노트": "notebook", "책": "book", "카드": "card", "명함": "business card",
    # 전자기기
    "휴대폰": "cell phone", "핸드폰": "cell phone", "스마트폰": "cell phone", "마우스": "computer mouse", "키보드": "keyboard",
    "이어폰": "earphone", "헤드폰": "headphone", "리모컨": "remote", "충전기": "charger", "보조배터리": "power bank",
    "건전지": "battery", "배터리": "battery", "유에스비": "usb flash drive", "카메라": "camera", "손목시계": "watch", "시계": "clock",
    # 생활용품
    "휴지": "tissue", "물티슈": "wet wipes", "두루마리 휴지": "toilet paper", "마스크": "mask", "안경": "glasses", "장갑": "gloves",
    "열쇠": "key", "지갑": "wallet", "라이터": "lighter", "빗": "comb", "칫솔": "toothbrush", "치약": "toothpaste", "비누": "soap",
    "립스틱": "lipstick", "립밤": "lip balm", "수건": "towel", "숟가락": "spoon", "젓가락": "chopsticks", "포크": "fork",
    "접시": "plate", "그릇": "bowl", "상자": "box", "박스": "box", "인형": "stuffed toy",
    # 공구·장난감
    "드라이버": "screwdriver", "망치": "hammer", "펜치": "pliers", "나사": "screw", "블록": "block", "큐브": "cube", "주사위": "dice",
    "탁구공": "table tennis ball", "골프공": "golf ball", "테니스공": "tennis ball", "야구공": "baseball", "공": "ball",
    # 기타
    "로봇팔": "robot arm", "로봇 팔": "robot arm", "손": "hand",
}
ALIAS = {"can": CAN, "soda can": CAN, "cup": CUP, "paper cup": CUP}

# 찾기만 하고 로봇은 가지 않는 물체와 이유
TALL = "키가 커서 집게 몸통이 먼저 부딪힐 수 있습니다"
NO_PICK = {
    **dict.fromkeys(("mug", "drinking glass", "wine glass", "tumbler", "bottle", "cup noodles", "bowl", "apple", "orange",
                     "tennis ball", "baseball", "toilet paper", "stuffed toy"), TALL),
    **dict.fromkeys(("knife", "utility knife", "scissors"), "날이 있어 위험합니다"),
    "hand": "사람이 다칠 수 있습니다", "robot arm": "로봇끼리 부딪힐 수 있습니다",
}


def why_not(name: str) -> str:
    """로봇이 가면 안 되는 물체면 그 이유, 괜찮으면 빈 글자. 색이 앞에 붙어도 알아본다 ("blue bottle")."""
    return next((why for k, why in NO_PICK.items() if re.search(rf"\b{re.escape(k)}s?$", name)), "")


def to_english(text: str) -> list[str]:
    """'과자 봉지, cup' → ['snack bag', 'white paper cup']. 바꿀 수 없는 한글이 남으면 ValueError."""
    out = []
    for part in text.split(","):
        part = part.strip().lower()
        for table in (OBJECTS, COLORS, OBJECTS):     # 여러 글자 물체 → 색 → 한 글자 물체
            for ko in sorted(table, key=len, reverse=True):  # 긴 단어부터 ('과자 봉지'를 '과자'보다 먼저)
                if table is OBJECTS and len(ko) == 1:        # '자'가 '의자'에 걸리지 않게 한 글자는 홀로 있을 때만
                    part = re.sub(rf"(?<![가-힣]){ko}(?![가-힣])", f" {table[ko]} ", part)
                else:
                    part = part.replace(ko, f" {table[ko]} ")
        part = " ".join(part.replace(".", " ").split())
        if left := re.findall(r"[가-힣]+", part):
            raise ValueError(f"'{' '.join(left)}'은(는) 아는 단어가 아닙니다. 영어로 적거나 words.py에 더해 주세요.")
        part = ALIAS.get(part, part)
        if part and part not in out:
            out.append(part)
    return out

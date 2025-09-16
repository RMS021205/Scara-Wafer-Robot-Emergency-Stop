import serial
import time
import firebase_admin
from firebase_admin import credentials, db

# Firebase 인증 초기화
cred = credentials.Certificate('/home/scada/Desktop/moas-45385-firebase-adminsdk-rzp7k-d54fbd59b5.json')
firebase_admin.initialize_app(cred, {
    'databaseURL': 'https://moas-45385-default-rtdb.asia-southeast1.firebasedatabase.app/'
})

# 시리얼 연결 함수
def connect_serial(port='/dev/ttyACM0', baud=9600):
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            bytesize=serial.EIGHTBITS,
            timeout=2
        )
        ser.isOpen()
        print(f"[INFO] 시리얼 연결됨: {port}")
        return ser
    except Exception as e:
        print(f"[ERROR] 시리얼 연결 실패: {e}")
        return None

ser = connect_serial()
print("[INFO] 시스템 시작됨")

# 데이터 임시 저장용
current_data = {
    "weight": None,
    "weight_state": None,
    "wafer": None
}

while True:
    if ser is None:
        print("[WARNING] 시리얼 없음. 재시도 중...")
        time.sleep(2)
        ser = connect_serial()
        continue

    try:
        if ser.in_waiting > 0:
            raw_data = ser.readline().decode('utf-8', errors='ignore').strip()
            print(f"[SERIAL] {raw_data}")

            if raw_data.startswith("[RECEIVED] weight:"):
                value = raw_data.replace("[RECEIVED] weight:", "").strip()
                current_data["weight"] = value
                print(f"[DATA] weight = {value}")

            elif raw_data.startswith("[RECEIVED] weight_state:"):
                value = raw_data.replace("[RECEIVED] weight_state:", "").strip()
                current_data["weight_state"] = value
                print(f"[DATA] weight_state = {value}")

            elif raw_data.startswith("[RECEIVED] wafer:"):
                value = raw_data.replace("[RECEIVED] wafer:", "").strip()
                current_data["wafer"] = value
                print(f"[DATA] wafer = {value}")

            # 세 값이 모두 도착했을 때 Firebase에 업로드 및 trigger=1 설정
            if all(current_data.values()):
                try:
                    db.reference().update({
                        "weight": current_data["weight"],
                        "weight_state": current_data["weight_state"],
                        "wafer": current_data["wafer"],
                        "trigger": 1  # 자동 촬영 신호 올리기
                    })
                    print("[FIREBASE] 값 모두 업로드 및 trigger=1 설정 완료")
                except Exception as e:
                    print(f"[ERROR] Firebase 업데이트 실패: {e}")

                current_data = {"weight": None, "weight_state": None, "wafer": None}

        time.sleep(0.1)

    except Exception as e:
        print(f"[ERROR] 예외 발생: {e}")
        time.sleep(1)

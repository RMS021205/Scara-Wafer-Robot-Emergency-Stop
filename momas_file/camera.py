import numpy as np
import cv2
import pyrealsense2 as rs
import firebase_admin
from firebase_admin import credentials, db
import time

# Firebase 초기화
cred = credentials.Certificate('/home/moas/GoogleDrive/moas-45385-firebase-adminsdk-rzp7k-d54fbd59b5.json')
firebase_admin.initialize_app(cred, {
    'databaseURL': 'https://moas-45385-default-rtdb.asia-southeast1.firebasedatabase.app/'
})

# Firebase 데이터 참조
trigger_ref = db.reference('trigger')

# Realsense 파이프라인 설정
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
align_to = rs.stream.color
align = rs.align(align_to)
colorizer = rs.colorizer()
colorizer.set_option(rs.option.color_scheme, 0)

# 파이프라인 미리 시작
pipeline.start(config)
print("카메라 파이프라인 시작됨 (계속 대기 중...)")

try:
    previous_trigger = 0  # 초기 트리거 값

    while True:
        # Firebase에서 trigger 값 읽기
        trigger = trigger_ref.get()
        print(f"[DEBUG] 현재 trigger 값: {trigger}")

        # 트리거가 0 → 1로 바뀐 순간에만 촬영
        if previous_trigger == 0 and trigger == 1:
            print("🟢 트리거 감지됨. 깊이 이미지 캡처 시작")

            # 프레임 수신
            frames = pipeline.wait_for_frames()
            aligned_frames = align.process(frames)
            depth_frame = aligned_frames.get_depth_frame()

            if not depth_frame:
                print("❌ 깊이 프레임 수신 실패")
                continue

            # 컬러맵 적용 후 이미지 저장
            depth_color_image = np.asanyarray(colorizer.colorize(depth_frame).get_data())
            image_path = "/home/moas/GoogleDrive/test_image_files/depth_color.png"
            cv2.imwrite(image_path, depth_color_image)
            print(f"✅ 깊이 이미지 저장 완료: {image_path}")

            # Firebase 트리거 다시 0으로 설정
            trigger_ref.set(0)
            print("🔄 트리거 값을 0으로 리셋함")

        # 현재 값을 이전 값에 저장 (다음 루프에서 비교용)
        previous_trigger = trigger

        time.sleep(0.1)  # 너무 자주 확인하지 않도록 딜레이

except KeyboardInterrupt:
    print("⛔ 수동 종료 감지됨. 종료 중...")

finally:
    pipeline.stop()
    print("✅ 카메라 파이프라인 안전 종료됨")


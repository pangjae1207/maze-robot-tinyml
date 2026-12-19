import serial
import csv

PORT = "COM3"      # PC 포트
BAUD = 9600        # 아두이노 Serial.begin(9600);

ser = serial.Serial(PORT, BAUD, timeout=1)

# === 임계값 설정
OPEN_TH = 8.0   # 8cm보다 크면 "열림"으로 간주

def classify(front_cm, left_cm, right_cm):
    for v in (front_cm, left_cm, right_cm):
        if (v < 0) or (v > 1000):
            return -1   # 센서 값 튀면 값 버림

    open_front = (front_cm > OPEN_TH)
    open_left  = (left_cm  > OPEN_TH)
    open_right = (right_cm > OPEN_TH)


    # 7: 앞 막힘 + 좌우만 열림
    if (not open_front) and open_left and open_right:
        return 7
    # 6: 막다른길 (앞/좌/우 다 막힘)
    if (not open_front) and (not open_left) and (not open_right):
        return 6

    # 5: 십자 교차로 (앞/좌/우 다 열림)
    if open_front and open_left and open_right:
        return 5

    # 4: T자 오른쪽 (앞 + 오른쪽 열림, 왼쪽 막힘)
    if open_front and open_right and (not open_left):
        return 4
    
    # 3: T자 왼쪽 (앞 + 왼쪽 열림, 오른쪽 막힘)
    if open_front and open_left and (not open_right):
        return 3

    # 2: 왼쪽만 가능 (왼쪽만 열림)
    if open_left and (not open_front) and (not open_right):
        return 2

    # 1: 오른쪽만 가능 (오른쪽만 열림)
    if open_right and (not open_front) and (not open_left):
        return 1

    # 0: 직진만 가능 (앞만 열림, 양옆 막힘)
    if open_front and (not open_left) and (not open_right):
        return 0

    # 애매한 조합들은 -1로 return 
    return -1


save_path = "raw_sensor_log_labeled.csv"

with open(save_path, "w", newline="", encoding="utf-8") as f:
    writer = csv.writer(f)
    writer.writerow(["front_cm", "left_cm", "right_cm", "label"])

    print("로깅 + class 판단 시작. Ctrl+C 누르면 종료.")
    try:
        while True:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            print("RAW:", repr(line))

            parts = line.split(",")
            if len(parts) != 3:
                print("깨진 라인:", line)
                continue

            try:
                front = float(parts[0])
                left  = float(parts[1])
                right = float(parts[2])
            except ValueError:
                print("파싱 에러:", line)
                continue

            label = classify(front, left, right)

            writer.writerow([front, left, right, label])
            print(front, left, right, "->", label)
    except KeyboardInterrupt:
        print("종료")

ser.close()
print("저장 위치:", save_path)

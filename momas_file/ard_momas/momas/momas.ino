// ================== 라이브러리 및 핀 설정 ==================

#include <Herkulex.h>
#include <SoftwareSerial.h>
#include <HX711.h>

#define MOTOR_1 0
#define MOTOR_2 1
#define HALL_SENSOR_PIN 2
#define DOUT 4
#define CLK 3
#define Z_ACTUATOR_IN1 5
#define Z_ACTUATOR_IN2 6
#define GRIPPER_ACTUATOR_IN3 8
#define GRIPPER_ACTUATOR_IN4 7
#define ENABLE_PIN 9
#define PUL 10
#define DIR 11
#define ENA 12

#define START_BUTTON_PIN 22
#define STOP_BUTTON_PIN 23
#define RESET_BUTTON_PIN 25
#define EMERGENCY_BUTTON_PIN 24

#define MAX_SPEED 255
#define HOLD 70
#define FLOOR_COUNT 7
#define MIN_WEIGHT 29

// 층별 웨이퍼 저장 위치 (정상/불량)
const int NORMAL_WAFER_POSITION[FLOOR_COUNT] = {2, 3, 4, 5, 6, 7, 8};
const int BROKEN_WAFER_POSITION[FLOOR_COUNT] = {2, 3, 4, 5, 6, 7, 8};

// ================== 전역 변수 ==================
HX711 scale;
int normal_index = 0;
int broken_index = 0;
int current_floor = 0;
int target_floor = 1;
int last_hall_state = HIGH;
bool is_moving_up = true;
bool arrived = true;
bool weight_fault = false;
bool started = false;
bool emergency_stop = false;
bool need_reset_action = false;
bool reset_action_done = false;

unsigned long last_check_time = 0;
float calibration_factor = 4095.4;

// ================== 함수 선언 ==================
void safeDelay(unsigned long ms);
void gripper_UP();
void gripper_DOWN();
void Gripper_safe_GO(unsigned long delay_time);
void Gripper_safe_Reverse(unsigned long delay_time);
void Z_actuator_safe_UP(unsigned long delay_time);
void Z_actuator_safe_DOWN(unsigned long delay_time);

// ================== 초기 설정 ==================
void setup() {
  pinMode(Z_ACTUATOR_IN1, OUTPUT);
  pinMode(Z_ACTUATOR_IN2, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  pinMode(GRIPPER_ACTUATOR_IN3, OUTPUT);
  pinMode(GRIPPER_ACTUATOR_IN4, OUTPUT);
  pinMode(HALL_SENSOR_PIN, INPUT_PULLUP);
  pinMode(PUL, OUTPUT);
  pinMode(DIR, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);
  pinMode(RESET_BUTTON_PIN, INPUT_PULLUP);
  pinMode(EMERGENCY_BUTTON_PIN, INPUT_PULLUP);

  // 시리얼 및 무게 센서 초기화
  Serial.begin(9600);
  scale.begin(DOUT, CLK);
  scale.set_scale(calibration_factor);
  delay(1000);
  scale.tare();
  //Serial.println("Tare complete");

  // Herkulex 서보 초기화
  Herkulex.beginSerial3(115200);
  Herkulex.reboot(MOTOR_1);
  Herkulex.reboot(MOTOR_2);
  delay(400);
  Herkulex.initialize();
  delay(200);
  Herkulex.clearError(MOTOR_1);
  Herkulex.clearError(MOTOR_2);
  Herkulex.torqueON(MOTOR_1);
  Herkulex.torqueON(MOTOR_2);
  delay(1500);
}

void loop() {

  // 1) STOP , emergency 버튼 → 즉시 비상정지
  if (digitalRead(STOP_BUTTON_PIN) == LOW || digitalRead(EMERGENCY_BUTTON_PIN) == LOW) {
    emergency_stop = true;
    stop_all_motors_and_reset_gripper();
  }

  // 2) RESET 버튼 → 원위치 및 초기화
  if (digitalRead(RESET_BUTTON_PIN) == LOW && !reset_action_done) {
    //Serial.println("RESET button pressed");

    Herkulex.torqueON(MOTOR_1);
    Herkulex.torqueON(MOTOR_2);
    
    Gripper_safe_Reverse(6000);
    Z_actuator_safe_DOWN(5000);

    unknown_lack(); // 초기 위치 동작

    arrived = true;

    // 홀센서 안정화 (LOW 상태 방지)
    unsigned long startTime = millis();
    while (digitalRead(HALL_SENSOR_PIN) == LOW) {
        delay(1);
        if (millis() - startTime > 2000) {  
          //Serial.println("Hall sensor reset.");
          break; // 강제로 빠져나옴
      }
    }
    
    last_hall_state = HIGH;
    current_floor = 0;

    normal_index = 0;
    broken_index = 0;
    weight_fault = false;
    
    reset_action_done = true; 

    started = false;
    emergency_stop = false;
  }
  
  // 3. START 버튼 누르면 시스템 시작
  if (!started && digitalRead(START_BUTTON_PIN) == LOW) {
    started = true;
    emergency_stop = false;
    reset_action_done = false;
    delay(500);
    //Serial.println("Start button pressed");
  }

  if (!started || emergency_stop) return;

  check_floor_position();

  if (arrived) {
    process_wafer();
    set_next_floor();
    check_floors_full();
  } else {
    move_to_target();
  }
}

// ================== 주요 동작 함수 ==================

// 비상정지 → 모든 모터 OFF + 그리퍼 리셋
void stop_all_motors_and_reset_gripper() {

  digitalWrite(Z_ACTUATOR_IN1, HIGH);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, 120);
  delay(100);  

  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, 0);           
  

  digitalWrite(GRIPPER_ACTUATOR_IN3, LOW);
  digitalWrite(GRIPPER_ACTUATOR_IN4, LOW);

  Herkulex.torqueOFF(MOTOR_1);
  Herkulex.torqueOFF(MOTOR_2);

  started = false;
  emergency_stop = true;
  //Serial.println("Stop Button pressed");
}

// 웨이퍼 처리 (픽업 → 무게 측정)
void process_wafer() {
  unknown_lack();
  Step();
  gripper_UP();
  check_weight();
}

// 무게 측정 및 정상/불량 판정
void check_weight() {
  while (!scale.is_ready()) safeDelay(10);
  float raw_weight = scale.get_units(20);
  float weight = round(raw_weight * 100) / 100.0;
  Serial.print("[RECEIVED] weight:");
  Serial.println(weight, 2);

  if (weight >= MIN_WEIGHT) {
    Serial.println("[RECEIVED] weight_state:good");
    Serial.println("[RECEIVED] wafer:normal");
    weight_fault = false;
    normal_lack();
  } else {
    Serial.println("[RECEIVED] weight_state:bad");
    Serial.println("[RECEIVED] wafer:broken");
    weight_fault = true;
    broken_lack();
  }

  safeDelay(1000);
}

// 목표 층으로 이동
void move_to_target() {
  static bool message_printed = false;
  if (!message_printed) message_printed = true;

  if (current_floor < target_floor) move_up();
  else if (current_floor > target_floor) move_down();
  else {
    stop_actuator();
    arrived = true;
    message_printed = false;
    gripper_DOWN();
    safeDelay(500);
    return_to_first_floor();
  }
  safeDelay(10);
}

// ================== Z축 이동 제어 ==================
// 위로 이동 (최대 속도)
void move_up() {
  digitalWrite(Z_ACTUATOR_IN1, HIGH);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, MAX_SPEED);
  is_moving_up = true;
}

// 아래로 이동 
void move_down() {
  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, HIGH);
  analogWrite(ENABLE_PIN, MAX_SPEED);
  is_moving_up = false;
}

// 정지 + 홀딩 토크 유지
void stop_actuator() {
  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, 0);
  safeDelay(100);
  digitalWrite(Z_ACTUATOR_IN1, HIGH);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, HOLD);
  safeDelay(100);
  analogWrite(ENABLE_PIN, 0);
}

// ================== 층 위치 감지 ==================
// 홀센서로 층 통과 감지 → 현재 층 업데이트
void check_floor_position() {
  if (millis() - last_check_time >= 10) {
    last_check_time = millis();

    int hall_state = digitalRead(HALL_SENSOR_PIN);
    if (hall_state == LOW && last_hall_state == HIGH) {
      if (is_moving_up) current_floor++;
      else if (current_floor > 1) current_floor--;
    }
    last_hall_state = hall_state;
  }
}

// 웨이퍼 분류 결과에 따라 다음 목표 층 결정
void set_next_floor() {
  if (weight_fault && broken_index < FLOOR_COUNT) {
    target_floor = BROKEN_WAFER_POSITION[broken_index++];
  } else if (!weight_fault && normal_index < FLOOR_COUNT) {
    target_floor = NORMAL_WAFER_POSITION[normal_index++];
  }
  arrived = false;
}

// ================== 안전 지연 함수 ==================
// delay 대체 → 비상정지 버튼을 주기적으로 체크
void safeDelay(unsigned long ms) {
    unsigned long startTime = millis();
    while (millis() - startTime < ms) {
        if (digitalRead(STOP_BUTTON_PIN) == LOW) {
            stop_all_motors_and_reset_gripper();
            return;
        }
        delay(1); // 루프가 너무 빨리 돌지 않도록 최소한의 지연
    }
}

// ================== 그리퍼 제어 ==================
void gripper_UP() {
  Gripper_safe_GO(4700);
  if (emergency_stop) return;
  Z_actuator_safe_UP(1200);
  if (emergency_stop) return;
  Gripper_safe_Reverse(4800);
  if (emergency_stop) return;
  Z_actuator_safe_DOWN(1300);
}

void gripper_DOWN() {
  Gripper_safe_GO(4300);
  if (emergency_stop) return;
  Z_actuator_safe_DOWN(600);
  if (emergency_stop) return;
  Gripper_safe_Reverse(4400);
}

// 그리퍼 전진
void Gripper_safe_GO(unsigned long delay_time) {
  digitalWrite(GRIPPER_ACTUATOR_IN3, HIGH);
  digitalWrite(GRIPPER_ACTUATOR_IN4, LOW);
  safeDelay(delay_time);
  if (emergency_stop) return;
  digitalWrite(GRIPPER_ACTUATOR_IN3, LOW);
  digitalWrite(GRIPPER_ACTUATOR_IN4, LOW);
  safeDelay(100);
}

// 그리퍼 후진
void Gripper_safe_Reverse(unsigned long delay_time) {
  digitalWrite(GRIPPER_ACTUATOR_IN3, LOW);
  digitalWrite(GRIPPER_ACTUATOR_IN4, HIGH);
  safeDelay(delay_time);
  if (emergency_stop) return;
  digitalWrite(GRIPPER_ACTUATOR_IN3, LOW);
  digitalWrite(GRIPPER_ACTUATOR_IN4, LOW);
  safeDelay(100);
}

// ================== Z축 안전 이동 ==================
// 일정 시간 위로 이동 후 정지
void Z_actuator_safe_UP(unsigned long delay_time) {
  digitalWrite(Z_ACTUATOR_IN1, HIGH);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, MAX_SPEED);
  safeDelay(delay_time);
  if (emergency_stop) return;
  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  safeDelay(100);
}

// 일정 시간 아래로 이동 
void Z_actuator_safe_DOWN(unsigned long delay_time) {
  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, HIGH);
  analogWrite(ENABLE_PIN, MAX_SPEED);
  safeDelay(delay_time);
  if (emergency_stop) return;
  digitalWrite(Z_ACTUATOR_IN1, LOW);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  safeDelay(100);
  digitalWrite(Z_ACTUATOR_IN1, HIGH);
  digitalWrite(Z_ACTUATOR_IN2, LOW);
  analogWrite(ENABLE_PIN, HOLD);
  safeDelay(100);
  if (emergency_stop) return;
  analogWrite(ENABLE_PIN, 0);
}

// ================== 스텝모터 제어 ==================
void Step() {
  for (int i = 0; i < 6400; i++) {
    digitalWrite(DIR, LOW);
    digitalWrite(ENA, HIGH);
    digitalWrite(PUL, HIGH);
    delayMicroseconds(100);
    digitalWrite(PUL, LOW);
    delayMicroseconds(100);
  }
  digitalWrite(ENA, LOW);
}

// ================== 서보 모션 ==================
// 초기 위치(픽업 준비)
void unknown_lack() {
  Herkulex.moveAllAngle(MOTOR_1, 45, LED_GREEN);
  Herkulex.moveAllAngle(MOTOR_2, -18.6, LED_BLUE);
  Herkulex.actionAll(1700);
  delay(1900);
}

// 정상 웨이퍼 이동 동작
void normal_lack() {
  move_motor_with_check(-100, 158, 1800);
  move_motor_with_check(-25, 41, 1800);
}

// 불량 웨이퍼 이동 동작
void broken_lack() {
  move_motor_with_check(50, 53, 1700);
}

// 안전한 서보 모션 실행 (비상정지 체크 포함)
void move_motor_with_check(int angle1, int angle2, int moveTime) {
  unsigned long startTime = millis();

  Herkulex.moveAllAngle(MOTOR_1, angle1, LED_GREEN);
  Herkulex.moveAllAngle(MOTOR_2, angle2, LED_BLUE);
  Herkulex.actionAll(moveTime);

  while (millis() - startTime < moveTime) {
    if (digitalRead(STOP_BUTTON_PIN) == LOW) {
      //Serial.println("Stop button pressed");
      Herkulex.torqueOFF(MOTOR_1);
      Herkulex.torqueOFF(MOTOR_2);
      emergency_stop = true;
      started = false;
      stop_all_motors_and_reset_gripper();
      return;
    }
    delay(10);
  }
}

// ================== 상태 확인 ==================
// 모든 층이 가득 찼을 경우 → 무한 대기
void check_floors_full() {
  if (normal_index >= FLOOR_COUNT || broken_index >= FLOOR_COUNT) {
    while (1) {}
  }
}

// ================== 복귀 동작 ==================
void return_to_first_floor() {
  while (current_floor > 1) {
    move_down();
    check_floor_position();
    safeDelay(10);
    if (emergency_stop) return;
  }
  stop_actuator();
  arrived = true;

  if (weight_fault) {
    Herkulex.moveAllAngle(MOTOR_1, -100, LED_GREEN);
    Herkulex.moveAllAngle(MOTOR_2, 150, LED_BLUE);
    Herkulex.actionAll(1800);
    safeDelay(2000);
  }
}


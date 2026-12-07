#include <Servo.h>

// ==============================================================================
// 1. CÔNG TẮC CHẾ ĐỘ & KHAI BÁO CHÂN THỰC TẾ
// ==============================================================================
const bool ENABLE_OBSTACLE = true;

// Động cơ TB6612FNG
const int PWMA = 5, AIN1 = 7, AIN2 = 8;    // Kênh A: Bánh Trái
const int PWMB = 6, BIN1 = 12, BIN2 = 13;  // Kênh B: Bánh Phải

// Servo & Cảm biến siêu âm HC-SR04
const int SERVO_PIN = 10;
const int TRIG_PIN  = 3;
const int ECHO_PIN  = 2;

// Còi báo hiệu vật cản động (HIGH = kêu, LOW = tắt)
const int BUZZER_PIN = 4;
const int BUZZER_ON  = HIGH;
const int BUZZER_OFF = LOW;

// Thanh dò line 5 mắt (Trái -> Phải: A4 -> A0)
const int LINE_PINS[5] = {A4, A3, A2, A1, A0};
const int LINE_ACTIVE  = 0; // 0 = Gặp vạch đen

// Góc quay an toàn của Servo
const int SERVO_CENTER = 90;
const int SERVO_RIGHT  = 45;   // Đổi từ 30 -> 45 độ để tránh kẹt cơ khí
const int SERVO_LEFT   = 135;  // Đổi từ 150 -> 135 độ để tránh kẹt cơ khí

Servo myServo;

// ==============================================================================
// 2. HÀM DRIVER ĐỘNG CƠ, CẢM BIẾN LINE & SIÊU ÂM CHỐNG TREO
// ==============================================================================
const int RIGHT_OFFSET = -5;

void setMotor(int speedLeft, int speedRight) {
  if (speedRight > 0) {
    speedRight = constrain(speedRight + RIGHT_OFFSET, 0, 255);
  }

  if (speedLeft >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, constrain(speedLeft, 0, 255));
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, constrain(-speedLeft, 0, 255));
  }

  if (speedRight >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, constrain(speedRight, 0, 255));
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, constrain(-speedRight, 0, 255));
  }
}

void setBuzzer(bool active) {
  digitalWrite(BUZZER_PIN, active ? BUZZER_ON : BUZZER_OFF);
}

bool hasLine() {
  for (int i = 0; i < 5; i++) {
    if (digitalRead(LINE_PINS[i]) == LINE_ACTIVE) return true;
  }
  return false;
}

int readSinglePing() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 20000);
  if (duration == 0) {
    if (digitalRead(ECHO_PIN) == HIGH) {
      pinMode(ECHO_PIN, OUTPUT);
      digitalWrite(ECHO_PIN, LOW);
      delayMicroseconds(10);
      pinMode(ECHO_PIN, INPUT);
    }
    return 999;
  }
  return (int)(duration * 0.034 / 2);
}

int readDistance() {
  int a = readSinglePing();
  delay(3);
  int b = readSinglePing();
  delay(3);
  int c = readSinglePing();

  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// ==============================================================================
// 3. MÁY TRẠNG THÁI FSM (DÒ LINE PD + BÀI TOÁN 1 & 2)
// ==============================================================================
enum RobotState {
  STATE_FOLLOW_LINE,
  STATE_WAIT_DYNAMIC,
  STATE_SCAN_STATIC,
  STATE_EXIT_LINE,
  STATE_WALL_FOLLOW,
  STATE_REACQUIRE_LINE
};

class RobotFSM {
private:
  // [A] Thông số dò line PD
  const int BASE_SPEED = 125;
  const float Kp = 42.0f;
  const float Kd = 18.0f;
  float lastError = 0.0f;
  int lastDir = 0;

  // [B] Thông số Bài toán 1 & 2
  const int OBSTACLE_DIST = 23;
  const unsigned long WAIT_DYNAMIC_MS = 5000;

  const int EXIT_TURN_PWM = 150;
  const int TIME_TURN_90  = 400;

  const int DIST_WALL_TARGET = 15;
  const int WALL_BASE_PWM    = 130;
  const float WALL_KP        = 3.0f;
  const int WALL_END_DIST    = 35;
  const unsigned long WALL_MIN_MS = 400;

  const unsigned long CENTER_SERVO_MS = 500;  // Thời gian dừng xe trả Servo về 90°
  const int REACQUIRE_OUTER_PWM = 155;
  const int REACQUIRE_INNER_PWM = 85;
  const unsigned long REACQUIRE_MIN_MS = 400;

  unsigned long lastPidMillis = 0;
  unsigned long lastScanMillis = 0;
  unsigned long stateStartMillis = 0;

  int scanStep = 0;
  int distRight = 0;
  int distLeft = 0;
  int avoidDirection = -1;
  int sideServoAngle = SERVO_RIGHT;
  int wallEndCount = 0;

  void changeState(RobotState newState, unsigned long now, const char* msg) {
    currentState = newState;
    stateStartMillis = now;
    Serial.print("[");
    Serial.print(now);
    Serial.print(" ms] -> ");
    Serial.println(msg);
  }

  void runLinePD() {
    const float weights[5] = {-4.0f, -2.0f, 0.0f, 2.0f, 4.0f};
    float weightedSum = 0.0f;
    int sum = 0;

    for (int i = 0; i < 5; i++) {
      if (digitalRead(LINE_PINS[i]) == LINE_ACTIVE) {
        weightedSum += weights[i];
        sum++;
      }
    }

    if (sum == 0) {
      if (lastDir == -1)     setMotor(-150, 165);
      else if (lastDir == 1) setMotor(165, -150);
      else                   setMotor(BASE_SPEED, BASE_SPEED);
      return;
    }

    if (sum == 5) {
      setMotor(BASE_SPEED, BASE_SPEED);
      return;
    }

    float error = weightedSum / sum;
    if (error < 0)      lastDir = -1;
    else if (error > 0) lastDir = 1;

    float correction = (Kp * error) + (Kd * (error - lastError));
    lastError = error;

    int speedLeft  = constrain((int)(BASE_SPEED + correction), -180, 220);
    int speedRight = constrain((int)(BASE_SPEED - correction), -180, 220);
    setMotor(speedLeft, speedRight);
  }

public:
  RobotState currentState = STATE_FOLLOW_LINE;

  void update() {
    unsigned long now = millis();

    switch (currentState) {
      case STATE_FOLLOW_LINE: {
        if (now - lastPidMillis >= 20) {
          lastPidMillis = now;
          runLinePD();
        }

        if (ENABLE_OBSTACLE && (now - lastScanMillis >= 80)) {
          lastScanMillis = now;
          int frontDist = readDistance();
          if (frontDist > 0 && frontDist <= OBSTACLE_DIST) {
            setMotor(0, 0);
            setBuzzer(true);
            changeState(STATE_WAIT_DYNAMIC, now, "VAT CAN DONG: Dung xe + Bat coi cho 5s");
          }
        }
        break;
      }

      case STATE_WAIT_DYNAMIC: {
        setMotor(0, 0);

        if (now - lastScanMillis >= 200) {
          lastScanMillis = now;
          int frontDist = readDistance();

          if (frontDist >= OBSTACLE_DIST + 5) {
            setBuzzer(false);
            lastError = 0.0f;
            changeState(STATE_FOLLOW_LINE, now, "Vat can da roi di -> Tat coi, tiep tuc do line");
            return;
          }
        }

        if (now - stateStartMillis >= WAIT_DYNAMIC_MS) {
          setBuzzer(false);
          scanStep = 0;
          myServo.write(SERVO_RIGHT);
          changeState(STATE_SCAN_STATIC, now, "Het 5s -> Chuyen sang Bai toan 2: Quet hai ben");
        }
        break;
      }

      case STATE_SCAN_STATIC: {
        setMotor(0, 0);

        if (scanStep == 0 && (now - stateStartMillis >= 400)) {
          distRight = readDistance();
          myServo.write(SERVO_LEFT);
          scanStep = 1;
          stateStartMillis = now;
        } else if (scanStep == 1 && (now - stateStartMillis >= 400)) {
          distLeft = readDistance();

          if (distLeft >= distRight) {
            avoidDirection = -1;
            sideServoAngle = SERVO_RIGHT;
            changeState(STATE_EXIT_LINE, now, "Chon re TRAI ne vat can tinh");
          } else {
            avoidDirection = 1;
            sideServoAngle = SERVO_LEFT;
            changeState(STATE_EXIT_LINE, now, "Chon re PHAI ne vat can tinh");
          }
        }
        break;
      }

      case STATE_EXIT_LINE: {
        if (now - stateStartMillis < (unsigned long)TIME_TURN_90) {
          if (avoidDirection == -1) setMotor(-EXIT_TURN_PWM, EXIT_TURN_PWM);
          else                      setMotor(EXIT_TURN_PWM, -EXIT_TURN_PWM);
        } else if (now - stateStartMillis < (unsigned long)(TIME_TURN_90 + 300)) {
          setMotor(0, 0);
          myServo.write(sideServoAngle);
        } else {
          wallEndCount = 0;
          changeState(STATE_WALL_FOLLOW, now, "Bat dau bam song song canh vat can");
        }
        break;
      }

      case STATE_WALL_FOLLOW: {
        if (now - lastScanMillis >= 50) {
          lastScanMillis = now;
          int sideDist = readDistance();

          // Khi vượt qua mép hộp (> 35cm), giữ xe chạy thẳng để đếm đủ 3 mẫu, không bẻ lái ôm góc hộp
          if ((now - stateStartMillis >= WALL_MIN_MS) && (sideDist > WALL_END_DIST)) {
            wallEndCount++;
            setMotor(WALL_BASE_PWM, WALL_BASE_PWM);

            if (wallEndCount >= 3) {
              setMotor(0, 0);
              // Khởi động lại xung PWM để nhả treo IC Servo trước khi quay về 90°
              myServo.detach();
              delay(20);
              myServo.attach(SERVO_PIN);
              myServo.write(SERVO_CENTER);
              changeState(STATE_REACQUIRE_LINE, now, "Het chieu dai hop -> Tra Servo 90 do & bat lai line");
            }
            return;
          }

          wallEndCount = 0;
          int wallError = sideDist - DIST_WALL_TARGET;
          int adjust = constrain((int)(wallError * WALL_KP), -45, 45);

          if (avoidDirection == -1) {
            setMotor(WALL_BASE_PWM + adjust, WALL_BASE_PWM - adjust);
          } else {
            setMotor(WALL_BASE_PWM - adjust, WALL_BASE_PWM + adjust);
          }
        }
        break;
      }

      case STATE_REACQUIRE_LINE: {
        // Pha 1 (500ms đầu): Giữ xe đứng yên để Servo đủ dòng quay dứt khoát về 90°
        if (now - stateStartMillis < CENTER_SERVO_MS) {
          setMotor(0, 0);
          return;
        }
        // Pha 2: Ôm vòng cung quay lại vạch đen
        if (avoidDirection == -1) {
          setMotor(REACQUIRE_OUTER_PWM, REACQUIRE_INNER_PWM);
        } else {
          setMotor(REACQUIRE_INNER_PWM, REACQUIRE_OUTER_PWM);
        }

        if (now - stateStartMillis >= (CENTER_SERVO_MS + REACQUIRE_MIN_MS)) {
          if (hasLine()) {
            lastError = 0.0f;
            lastDir = -avoidDirection;
            lastScanMillis = now;
            changeState(STATE_FOLLOW_LINE, now, "Da bat lai line -> Tiep tuc do line PD");
          }
        }
        break;
      }
    }
  }
};

RobotFSM robot;

// ==============================================================================
// 4. SETUP & LOOP
// ==============================================================================
void setup() {
  Serial.begin(9600);

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  setBuzzer(false);

  for (int i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  myServo.attach(SERVO_PIN);
  myServo.write(SERVO_CENTER);
  setMotor(0, 0);
  delay(1500);

  Serial.println("=== KHOI DONG ROBOT (DO LINE PD + BAI TOAN 1 & 2) ===");
}

void loop() {
  robot.update();
}
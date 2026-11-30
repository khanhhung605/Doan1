#include <Servo.h>

// =========================================================================
// 1. KHAI BÁO CHÂN KHỚP VỚI SƠ ĐỒ PROTEUS & PHẦN CỨNG THỰC TẾ (TV1)
// =========================================================================
// Động cơ bên TRÁI (Kênh A - OUT1, OUT2)
const int ENA = 5;   // PWM tốc độ Trái
const int IN1 = 7;
const int IN2 = 8;

// Động cơ bên PHẢI (Kênh B - OUT3, OUT4)
const int ENB = 6;   // PWM tốc độ Phải
const int IN3 = 12;
const int IN4 = 13;

// Servo 180 độ
const int SERVO_PIN = 9;
Servo myServo;

// Cảm biến siêu âm HC-SR04
const int TRIG_PIN = 2;
const int ECHO_PIN = 3;

// Còi báo hiệu vật cản động
const int BUZZER_PIN = 4;

// 5 mắt cảm biến dò line TCRT5000L (Trái -> Phải)
const int LINE_PINS[5] = {A0, A1, A2, A3, A4};
int lineVal[5] = {0, 0, 0, 0, 0};

// =========================================================================
// 2. CÁC HÀM DRIVER PHẦN CỨNG & LỌC NHIỄU CẢM BIẾN
// =========================================================================
void setMotor(int speedLeft, int speedRight) {
  speedLeft = constrain(speedLeft, -255, 255);
  speedRight = constrain(speedRight, -255, 255);

  // Điều khiển động cơ bên Trái
  if (speedLeft > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, speedLeft);
  } else if (speedLeft < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -speedLeft);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // Điều khiển động cơ bên Phải
  if (speedRight > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, speedRight);
  } else if (speedRight < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -speedRight);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void readLine() {
  for (int i = 0; i < 5; i++) {
    lineVal[i] = digitalRead(LINE_PINS[i]); // 1: gặp vạch đen, 0: nền trắng
  }
}

// Quy đổi 5 mắt dò line sang sai số PID (-100 đến +100; 999 khi mất line)
int getLineError() {
  const int weights[5] = {-100, -50, 0, 50, 100};
  long weightedSum = 0;
  int activeCount = 0;

  for (int i = 0; i < 5; i++) {
    if (lineVal[i] == 1) {
      weightedSum += weights[i];
      activeCount++;
    }
  }

  if (activeCount == 0) {
    return 999; // Mất line
  }
  return (int)(weightedSum / activeCount);
}

// Đo đơn lẻ 1 xung siêu âm với timeout 15ms (~250cm)
int readSinglePing() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 15000);
  if (duration == 0) return 250;
  return (int)(duration * 0.034 / 2);
}

// Bộ lọc trung vị 3 mẫu giúp loại bỏ xung nhiễu đơn lẻ từ rung động động cơ
int readDistance() {
  int a = readSinglePing();
  delay(2);
  int b = readSinglePing();
  delay(2);
  int c = readSinglePing();

  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

// =========================================================================
// 3. MÁY TRẠNG THÁI HỮU HẠN FSM & BỘ ĐIỀU KHIỂN PID (TV2)
// =========================================================================
class RobotFSM {
  private:
    enum State {
      STATE_LINE_FOLLOW,
      STATE_DYNAMIC_WAIT,
      STATE_SCAN_STATIC,
      STATE_EXIT_LINE,
      STATE_WALL_FOLLOW,
      STATE_REACQUIRE_LINE
    };

    State currentState = STATE_LINE_FOLLOW;
    unsigned long stateStartTime = 0;
    unsigned long lastPidTime = 0;

    // Biến phục vụ quét và né vật cản tĩnh
    int scanStep = 0;
    int distLeft = 0;
    int distRight = 0;
    int avoidDir = -1; // -1: né sang Trái (hộp bên Phải), 1: né sang Phải (hộp bên Trái)

    // Tham số PID & ngưỡng vận hành thực tế (có thể tinh chỉnh trên sa bàn)
    float Kp = 1.4f;
    float Ki = 0.0f;
    float Kd = 0.5f;
    int baseSpeed = 160;

    float integral = 0.0f;
    float lastError = 0.0f;

    const int DIST_SAFE = 20;                 // Ngưỡng phát hiện vật cản (cm)
    const int DIST_WALL_TARGET = 15;          // Khoảng cách bám cạnh vật cản tĩnh (cm)
    const unsigned long DYNAMIC_WAIT_MS = 5000; // Thời gian chờ vật cản động (5 giây)
    const unsigned long PID_INTERVAL_MS = 20;   // Chu kỳ lấy mẫu PID (20ms)

  public:
    void update() {
      unsigned long now = millis();

      switch (currentState) {
        // -----------------------------------------------------------------
        // TRẠNG THÁI 1: DÒ LINE PID & GIÁM SÁT VẬT CẢN PHÍA TRƯỚC
        // -----------------------------------------------------------------
        case STATE_LINE_FOLLOW: {
          if (now - lastPidTime < PID_INTERVAL_MS) return;
          lastPidTime = now;

          int frontDist = readDistance();
          if (frontDist < DIST_SAFE) {
            setMotor(0, 0);
            digitalWrite(BUZZER_PIN, HIGH);
            stateStartTime = now;
            currentState = STATE_DYNAMIC_WAIT;
            Serial.println("[FSM] Phat hien vat can -> Dung cho 5s (Vat can dong)");
            return;
          }

          readLine();
          int error = getLineError();

          if (error == 999) {
            // Mất line: chạy thẳng tốc độ thấp để tìm lại vạch
            setMotor(80, 80);
          } else {
            integral = constrain(integral + error, -500.0f, 500.0f);
            float derivative = error - lastError;
            float correction = Kp * error + Ki * integral + Kd * derivative;
            lastError = error;

            int leftSpeed = constrain((int)(baseSpeed + correction), -255, 255);
            int rightSpeed = constrain((int)(baseSpeed - correction), -255, 255);
            setMotor(leftSpeed, rightSpeed);
          }
          break;
        }

        // -----------------------------------------------------------------
        // TRẠNG THÁI 2: CHỜ VẬT CẢN ĐỘNG TRONG 5 GIÂY
        // -----------------------------------------------------------------
        case STATE_DYNAMIC_WAIT: {
          if (now - lastPidTime < 50) return;
          lastPidTime = now;

          int frontDist = readDistance();
          if (frontDist >= DIST_SAFE) {
            digitalWrite(BUZZER_PIN, LOW);
            integral = 0.0f;
            lastError = 0.0f;
            currentState = STATE_LINE_FOLLOW;
            Serial.println("[FSM] Vat can da roi di -> Tiep tuc bam line");
          } else if (now - stateStartTime >= DYNAMIC_WAIT_MS) {
            digitalWrite(BUZZER_PIN, LOW);
            scanStep = 0;
            stateStartTime = now;
            currentState = STATE_SCAN_STATIC;
            Serial.println("[FSM] Qua 5s -> Chuyen sang quet ne vat can tinh");
          }
          break;
        }

        // -----------------------------------------------------------------
        // TRẠNG THÁI 3: QUÉT HAI BÊN TÌM HƯỚNG THOÁNG NÉ VẬT CẢN TĨNH
        // -----------------------------------------------------------------
        case STATE_SCAN_STATIC: {
          if (scanStep == 0) {
            myServo.write(0); // Quay cảm biến sang phải
            stateStartTime = now;
            scanStep = 1;
          } else if (scanStep == 1 && now - stateStartTime >= 400) {
            distRight = readDistance();
            myServo.write(180); // Quay cảm biến sang trái
            stateStartTime = now;
            scanStep = 2;
          } else if (scanStep == 2 && now - stateStartTime >= 400) {
            distLeft = readDistance();

            if (distLeft >= distRight) {
              avoidDir = -1;      // Rẽ trái né hộp -> đặt Servo nhìn sang phải (0 độ) bám hộp
              myServo.write(0);
              Serial.println("[FSM] Chon huong ne ben TRAI");
            } else {
              avoidDir = 1;       // Rẽ phải né hộp -> đặt Servo nhìn sang trái (180 độ) bám hộp
              myServo.write(180);
              Serial.println("[FSM] Chon huong ne ben PHAI");
            }

            stateStartTime = now;
            currentState = STATE_EXIT_LINE;
          }
          break;
        }

        // -----------------------------------------------------------------
        // TRẠNG THÁI 4: XOAY GÓC RỜI KHỎI LINE ĐỂ TRÁNH VẬT CẢN
        // -----------------------------------------------------------------
        case STATE_EXIT_LINE: {
          if (avoidDir == -1) {
            setMotor(-130, 130); // Xoay trái tại chỗ
          } else {
            setMotor(130, -130); // Xoay phải tại chỗ
          }

          if (now - stateStartTime >= 500) {
            stateStartTime = now;
            currentState = STATE_WALL_FOLLOW;
            Serial.println("[FSM] Bat dau bam canh vat can tinh");
          }
          break;
        }

        // -----------------------------------------------------------------
        // TRẠNG THÁI 5: CHẠY SONG SONG BÁM CẠNH VẬT CẢN TĨNH
        // -----------------------------------------------------------------
        case STATE_WALL_FOLLOW: {
          if (now - lastPidTime < PID_INTERVAL_MS) return;
          lastPidTime = now;

          int sideDist = readDistance();
          if (sideDist > 35) {
            // Đã vượt qua chiều dài hộp -> đưa Servo về thẳng và ôm vòng cung tìm line
            myServo.write(90);
            stateStartTime = now;
            currentState = STATE_REACQUIRE_LINE;
            Serial.println("[FSM] Het chieu dai vat can -> Om vong cung bat lai line");
          } else {
            int wallError = sideDist - DIST_WALL_TARGET;
            int adjust = constrain((int)(wallError * 3.0f), -50, 50);

            if (avoidDir == -1) {
              setMotor(130 + adjust, 130 - adjust);
            } else {
              setMotor(130 - adjust, 130 + adjust);
            }
          }
          break;
        }

        // -----------------------------------------------------------------
        // TRẠNG THÁI 6: ÔM VÒNG CUNG BẮT LẠI VẠCH LINE PHÍA SAU VẬT CẢN
        // -----------------------------------------------------------------
        case STATE_REACQUIRE_LINE: {
          if (avoidDir == -1) {
            setMotor(160, 90); // Vòng cung rẽ phải quay lại line
          } else {
            setMotor(90, 160); // Vòng cung rẽ trái quay lại line
          }

          // Chờ tối thiểu 400ms để vượt qua vùng đầu hộp trước khi dò lại vạch
          if (now - stateStartTime >= 400) {
            readLine();
            if (getLineError() != 999) {
              integral = 0.0f;
              lastError = 0.0f;
              myServo.write(90);
              currentState = STATE_LINE_FOLLOW;
              Serial.println("[FSM] Da bat lai line -> Tiep tuc hanh trinh");
            }
          }
          break;
        }
      }
    }
};

RobotFSM robot;

// =========================================================================
// 4. KHỞI TẠO & VÒNG LẶP CHÍNH
// =========================================================================
void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  for (int i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  // Khởi động Servo ở góc nhìn thẳng (90 độ)
  myServo.attach(SERVO_PIN);
  myServo.write(90);
  setMotor(0, 0);
  delay(500);

  Serial.println("=== KHOI DONG HE THONG ROBOT DO LINE & NE VAT CAN ===");
}

void loop() {
  robot.update();
}
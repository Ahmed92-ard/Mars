#include <Arduino.h>

// ================= CONFIG =================
#define BAUDRATE 115200
#define LEFT_PULSE_PIN    2
#define RIGHT_PULSE_PIN   3
#define LEFT_PWM_PIN      9
#define RIGHT_PWM_PIN      10
#define LEFT_DIR_PIN      8
#define RIGHT_DIR_PIN      7
#define LEFT_EN_PIN        6
#define RIGHT_EN_PIN       5

#define MAX_PWM 255
#define MIN_PWM_LEFT   40
#define MIN_PWM_RIGHT  40

#define INVERT_LEFT_MOTOR   false
#define INVERT_RIGHT_MOTOR  true
#define LEFT_MOTOR_SCALE   1.00
#define RIGHT_MOTOR_SCALE  0.94

// PID Timing (Match Xacro loop_rate)
#define PID_RATE 30
const int PID_INTERVAL = 1000 / PID_RATE;
unsigned long nextPID = 0;

// ================= PID STATE =================
int kp = 600, kd = 15, ki = 40, ko = 0; // Defaults
int left_target = 0, right_target = 0;
long left_error_sum = 0, right_error_sum = 0;
int left_prev_error = 0, right_prev_error = 0;
long left_prev_ticks = 0, right_prev_ticks = 0;

// ================= ENCODERS =================
volatile long left_ticks  = 0;
volatile long right_ticks = 0;
volatile int left_dir_sign  = 1;
volatile int right_dir_sign = 1;

char rx_buffer[64];
uint8_t rx_index = 0;

// ================= ISR ===================
void leftEncoderISR()  { left_ticks  += left_dir_sign; }
void rightEncoderISR() { right_ticks += right_dir_sign; }

// ================= FUNCTIONS =================
void applyMotor(int pwm_pin, int dir_pin, int cmd, volatile int *dir_sign, bool invert, int min_pwm, float scale) {
  bool forward = (cmd >= 0);
  int pwm = constrain((int)(abs(cmd) * scale), 0, MAX_PWM);
  if (pwm > 0 && pwm < min_pwm) pwm = min_pwm;
  digitalWrite(dir_pin, (invert ? !forward : forward) ? HIGH : LOW);
  analogWrite(pwm_pin, pwm);
  noInterrupts(); *dir_sign = forward ? 1 : -1; interrupts();
}

void sendEncoders() {
  noInterrupts(); long l = left_ticks, r = right_ticks; interrupts();
  Serial.print(l); Serial.print(" "); Serial.println(r);
}

void handleCommand(const char *cmd) {
  if (cmd[0] == 'm') sscanf(cmd, "m %d %d", &left_target, &right_target);
  else if (cmd[0] == 'u') sscanf(cmd, "u %d:%d:%d:%d", &kp, &kd, &ki, &ko);
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (rx_index) {
        rx_buffer[rx_index] = '\0';
        handleCommand(rx_buffer);
        rx_index = 0;
      }
    } else if (rx_index < sizeof(rx_buffer) - 1) rx_buffer[rx_index++] = c;
  }
}

void updatePID() {
  long lc, rc;
  noInterrupts();
  lc = left_ticks;
  rc = right_ticks;
  interrupts();

  long left_act = lc - left_prev_ticks;
  long right_act = rc - right_prev_ticks;

  int left_err = left_target - left_act;
  int right_err = right_target - right_act;

  left_error_sum = constrain(left_error_sum + left_err, -1000, 1000);
  right_error_sum = constrain(right_error_sum + right_err, -1000, 1000);

  int left_out = (kp * left_err) + (ki * left_error_sum) + (kd * (left_err - left_prev_error));
  int right_out = (kp * right_err) + (ki * right_error_sum) + (kd * (right_err - right_prev_error));

  left_out /= 100;
  right_out /= 100;

  if (left_target != 0) left_out += (left_target > 0 ? ko : -ko);
  else { left_out = 0; left_error_sum = 0; }

  if (right_target != 0) right_out += (right_target > 0 ? ko : -ko);
  else { right_out = 0; right_error_sum = 0; }

  applyMotor(LEFT_PWM_PIN, LEFT_DIR_PIN, left_out, &left_dir_sign, INVERT_LEFT_MOTOR, MIN_PWM_LEFT, LEFT_MOTOR_SCALE);
  applyMotor(RIGHT_PWM_PIN, RIGHT_DIR_PIN, right_out, &right_dir_sign, INVERT_RIGHT_MOTOR, MIN_PWM_RIGHT, RIGHT_MOTOR_SCALE);

  left_prev_ticks = lc; right_prev_ticks = rc;
  left_prev_error = left_err; right_prev_error = right_err;
}

// ================= SETUP =================
void setup() {
  Serial.begin(BAUDRATE);
  pinMode(LEFT_PULSE_PIN, INPUT_PULLUP);
  pinMode(RIGHT_PULSE_PIN, INPUT_PULLUP);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(LEFT_EN_PIN, OUTPUT);
  pinMode(RIGHT_EN_PIN, OUTPUT);
  digitalWrite(LEFT_EN_PIN, HIGH);
  digitalWrite(RIGHT_EN_PIN, HIGH);

  attachInterrupt(digitalPinToInterrupt(LEFT_PULSE_PIN), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_PULSE_PIN), rightEncoderISR, RISING);
}

// ================= LOOP ==================
void loop() {
  readSerial();

  if (millis() >= nextPID) {
    nextPID = millis() + PID_INTERVAL;
    updatePID();
    sendEncoders();
  }
}

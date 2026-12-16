/*
 * PID_GROUP_16 - PID control of an inverted pendulum (Arduino Uno)
 * Lab 14, Group 16 - Automation and Integrated Systems, exercise B (PID)
 *
 * What the program does:
 *   1. Reads the pendulum angle from the motor's quadrature encoder (440 pulses per revolution).
 *   2. Gets from the user (Serial Monitor / logger) the PID gains and the target angle (within +-15 deg).
 *   3. Runs a PID loop at a fixed sample time and drives the DC motor through the H-bridge (PWM).
 *   4. Prints the angle over time (CSV lines starting with "DATA") for performance analysis.
 *
 * Wiring (as in Lab 7, slide 11):
 *   H-bridge ENA (PWM)          -> pin 9  (must be a PWM pin, marked ~)
 *   H-bridge IN1 / IN2          -> pins 10 / 11
 *   Encoder channels A / B      -> pins 2 / 3 (Uno interrupt pins)
 *
 * Integral dead band: errors below half an encoder step (0.41 deg) are not integrated.
 *
 * Gain units (identical to the theoretical part, so values can be compared directly):
 *   Kp [V/rad], Ki [V/(rad*s)], Kd [V*s/rad]. The controller output is a voltage that is
 *   converted to PWM (0-255) using the supply voltage (SUPPLY_VOLTAGE, command "v").
 *
 * Zero position: the encoder counts from 0 when the board starts. Hold the rod vertically
 * UP and press the Arduino RESET button (or send "z" while the motor is stopped).
 *
 * Serial commands (115200 baud, line ending "Newline"):
 *   p <val>  set Kp            i <val>  set Ki          d <val>  set Kd
 *   t <deg>  set target angle (-15..15)                 v <volt> set supply voltage
 *   s        start control + logging                    x        stop motor
 *   z        zero the encoder (only when stopped)       r        reverse motor direction
 *   ?        print current settings
 */

#include <Encoder.h>   // Paul Stoffregen Encoder library (Lab 7, slide 12)

/******************** libraries / pin definitions ********************/
#define ENCODER_A      2
#define ENCODER_B      3
#define MOTOR_PWM_PIN  9    // ENA of the H-bridge
#define MOTOR_CW       10   // IN1
#define MOTOR_CCW      11   // IN2

/******************** constants ********************/
const float TICKS_PER_REV      = 440.0;   // encoder pulses per full revolution (Lab 7)
const unsigned long SAMPLE_MS  = 5;       // control period [ms]
const float DT                 = SAMPLE_MS / 1000.0;  // control period [s]
const float MAX_TARGET_DEG     = 15.0;    // target angle limit from the exercise
const float SAFETY_ANGLE_DEG   = 60.0;    // motor is cut if |angle| exceeds this
const float DERIV_FILTER_TAU   = 0.01;    // low-pass time constant for the D term [s]
const float INTEGRAL_DEADBAND_DEG = 180.0 / TICKS_PER_REV; // half an encoder step (0.41 deg):
                                          // smaller errors are not integrated (prevents hunting
                                          // between the two encoder steps around the target)
const int   PWM_MAX            = 255;

/******************** variables ********************/
Encoder pendulumEncoder(ENCODER_B, ENCODER_A);  // same order as the course example

float Kp = 0.0, Ki = 0.0, Kd = 0.0;   // controller gains (theoretical units)
float targetDeg      = 0.0;           // desired angle [deg]
float supplyVoltage  = 9.0;           // supply voltage of the H-bridge [V] (kit adapter: 9 V DC) - "v" changes it
int   motorDirection = 1;             // +1 or -1, toggled with "r"

bool  running        = false;         // is the control loop active
float integralTerm   = 0.0;           // integral of the error [rad*s]
float prevError      = 0.0;           // previous error [rad]
float filteredDeriv  = 0.0;           // filtered derivative of the error [rad/s]
unsigned long lastSampleMs = 0;
unsigned long startMs      = 0;

char  inputLine[24];                  // buffer for one serial command
byte  inputLen = 0;

/******************** function prototypes (top-down structure) ********************/
float readAngleDeg();
float computePID(float setpointDeg, float angleDeg);
int   driveMotor(float voltage);
void  stopMotor();
void  startControl();
void  stopControl();
void  logSample(unsigned long tMs, float angleDeg, float voltage, int pwm);
void  printSettings();
void  readSerialCommands();
void  handleCommand(char *line);

/******************** setup ********************/
void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  pinMode(MOTOR_CW, OUTPUT);
  pinMode(MOTOR_CCW, OUTPUT);
  stopMotor();
  Serial.println(F("PID_GROUP_16 ready. Hold rod UP and press RESET to zero. Type ? for help."));
  printSettings();
}

/******************** main loop ********************/
void loop() {
  readSerialCommands();                     // non-blocking: never stops the control loop

  unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_MS) {    // fixed sample time without delay()
    lastSampleMs = now;
    float angleDeg = readAngleDeg();

    if (running) {
      if (fabs(angleDeg) > SAFETY_ANGLE_DEG) {   // safety: rod fell / wrong direction
        stopControl();
        Serial.println(F("SAFETY STOP: angle out of range"));
        return;
      }
      float voltage = computePID(targetDeg, angleDeg);
      int pwm = driveMotor(voltage);
      logSample(now - startMs, angleDeg, voltage, pwm);
    }
  }
}

/******************** sensor ********************/
// Returns the pendulum angle in degrees (0 = vertical up, set at reset).
float readAngleDeg() {
  long ticks = pendulumEncoder.read();
  return ticks * 360.0 / TICKS_PER_REV;
}

/******************** controller ********************/
// Discrete PID: u = Kp*e + Ki*integral(e) + Kd*de/dt, error in radians, output in volts.
float computePID(float setpointDeg, float angleDeg) {
  float error = (setpointDeg - angleDeg) * DEG_TO_RAD;

  // integral with dead band and anti-windup: errors smaller than half an encoder step
  // cannot be measured reliably, so they are not integrated; the I term alone may not
  // exceed the supply voltage
  if (fabs(error) > INTEGRAL_DEADBAND_DEG * DEG_TO_RAD) {
    integralTerm += error * DT;
  }
  if (Ki > 0.0) {
    float limit = supplyVoltage / Ki;
    integralTerm = constrain(integralTerm, -limit, limit);
  }

  // derivative of the error with a first-order low-pass filter (encoder is quantized)
  float rawDeriv = (error - prevError) / DT;
  float alpha = DT / (DERIV_FILTER_TAU + DT);
  filteredDeriv += alpha * (rawDeriv - filteredDeriv);
  prevError = error;

  return Kp * error + Ki * integralTerm + Kd * filteredDeriv;
}

/******************** actuator ********************/
// Converts a voltage command to direction + PWM and writes it to the H-bridge.
int driveMotor(float voltage) {
  float v = voltage * motorDirection;
  int pwm = (int)(fabs(v) / supplyVoltage * PWM_MAX + 0.5);
  pwm = constrain(pwm, 0, PWM_MAX);
  if (v >= 0) { digitalWrite(MOTOR_CW, HIGH); digitalWrite(MOTOR_CCW, LOW); }
  else        { digitalWrite(MOTOR_CW, LOW);  digitalWrite(MOTOR_CCW, HIGH); }
  analogWrite(MOTOR_PWM_PIN, pwm);
  return (v >= 0) ? pwm : -pwm;
}

void stopMotor() {
  analogWrite(MOTOR_PWM_PIN, 0);
  digitalWrite(MOTOR_CW, LOW);
  digitalWrite(MOTOR_CCW, LOW);
}

/******************** start / stop ********************/
void startControl() {
  integralTerm = 0.0;
  filteredDeriv = 0.0;
  prevError = (targetDeg - readAngleDeg()) * DEG_TO_RAD;
  startMs = millis();
  running = true;
  Serial.println(F("DATA_HEADER,t_ms,target_deg,angle_deg,u_volt,pwm"));
}

void stopControl() {
  running = false;
  stopMotor();
  Serial.println(F("STOPPED"));
}

/******************** output ********************/
// One CSV line per sample, used for the graphs in the report.
void logSample(unsigned long tMs, float angleDeg, float voltage, int pwm) {
  Serial.print(F("DATA,"));
  Serial.print(tMs);            Serial.print(',');
  Serial.print(targetDeg, 2);   Serial.print(',');
  Serial.print(angleDeg, 2);    Serial.print(',');
  Serial.print(voltage, 3);     Serial.print(',');
  Serial.println(pwm);
}

void printSettings() {
  Serial.print(F("SET,Kp=")); Serial.print(Kp, 4);
  Serial.print(F(",Ki="));    Serial.print(Ki, 4);
  Serial.print(F(",Kd="));    Serial.print(Kd, 5);
  Serial.print(F(",target_deg=")); Serial.print(targetDeg, 2);
  Serial.print(F(",supply_V="));   Serial.print(supplyVoltage, 2);
  Serial.print(F(",dir="));        Serial.print(motorDirection);
  Serial.print(F(",angle_deg="));  Serial.print(readAngleDeg(), 2);
  Serial.print(F(",running="));    Serial.println(running ? 1 : 0);
}

/******************** user input ********************/
// Collects characters without blocking; handles a command when a newline arrives.
void readSerialCommands() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (inputLen > 0) {
        inputLine[inputLen] = '\0';
        handleCommand(inputLine);
        inputLen = 0;
      }
    } else if (inputLen < sizeof(inputLine) - 1) {
      inputLine[inputLen++] = ch;
    }
  }
}

void handleCommand(char *line) {
  char cmd = tolower(line[0]);
  float value = atof(line + 1);
  switch (cmd) {
    case 'p': Kp = value; break;
    case 'i': Ki = value; integralTerm = 0.0; break;
    case 'd': Kd = value; break;
    case 't':
      if (fabs(value) <= MAX_TARGET_DEG) targetDeg = value;
      else Serial.println(F("ERROR: target must be within -15..15 deg"));
      break;
    case 'v': if (value > 0) supplyVoltage = value; break;
    case 's': startControl(); return;
    case 'x': stopControl(); return;
    case 'r': motorDirection = -motorDirection; break;
    case 'z':
      if (!running) pendulumEncoder.write(0);
      else Serial.println(F("ERROR: stop (x) before zeroing"));
      break;
    case '?': break;
    default: Serial.println(F("ERROR: unknown command")); return;
  }
  printSettings();
}

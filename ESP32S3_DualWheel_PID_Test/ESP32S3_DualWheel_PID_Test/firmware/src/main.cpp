#include <Arduino.h>
#include <esp_arduino_version.h>
#include <driver/pcnt.h>
#include <math.h>

// PIN MAP
constexpr uint8_t L_RPWM = 4;
constexpr uint8_t L_LPWM = 5;
constexpr uint8_t L_REN  = 6;
constexpr uint8_t L_LEN  = 7;
constexpr uint8_t L_ENC_A = 8;
constexpr uint8_t L_ENC_B = 9;

constexpr uint8_t R_ENC_A = 10;
constexpr uint8_t R_ENC_B = 11;
constexpr uint8_t R_RPWM = 15;
constexpr uint8_t R_LPWM = 16;
constexpr uint8_t R_REN  = 17;
constexpr uint8_t R_LEN  = 18;

constexpr bool LEFT_MOTOR_INVERT  = false;
constexpr bool RIGHT_MOTOR_INVERT = false;
constexpr bool LEFT_ENC_INVERT    = true; 
constexpr bool RIGHT_ENC_INVERT   = true;  // Đảo pha để đếm dương (+) khi chạy tiến

constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t PWM_RES = 8;
constexpr uint8_t PWM_MAX = 255;
constexpr float PWM_MIN_RUNNING = 25.0f;

#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t CH_L_RPWM = 0;
constexpr uint8_t CH_L_LPWM = 1;
constexpr uint8_t CH_R_RPWM = 2;
constexpr uint8_t CH_R_LPWM = 3;
#endif

constexpr uint32_t CONTROL_PERIOD_MS = 50;    // 20 Hz
constexpr uint32_t TELEMETRY_PERIOD_MS = 200; // 5 Hz
constexpr uint32_t COMMS_TIMEOUT_MS = 1500;
constexpr float RPM_FILTER_ALPHA = 0.50f;
constexpr float INTEGRAL_TERM_MAX = 255.0f; // Mở rộng trần tích phân để đạt đủ 255 PWM ở tốc độ cao (130 RPM)

int64_t leftTotalCount = 0;
int64_t rightTotalCount = 0;

struct WheelController {
    float targetRPM = 0.0f;
    float rawRPM = 0.0f;
    float filteredRPM = 0.0f;
    float error = 0.0f;
    float kp = 1.8f;
    float ki = 3.0f;
    float kd = 0.02f;
    float cpr = 1967.10f;

    float integralTerm = 0.0f;
    float prevMeasurement = 0.0f;
    float pwm = 0.0f;

    bool enabled = false;
    bool openLoop = false;
    int64_t prevCount = 0;
};

WheelController leftCtl;
WheelController rightCtl;

uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastCommsMs = 0;

void initHardwareEncoder(pcnt_unit_t unit, int pinA, int pinB, bool invertDir) {
    pinMode(pinA, INPUT_PULLUP);
    pinMode(pinB, INPUT_PULLUP);

    int gpioA = invertDir ? pinB : pinA;
    int gpioB = invertDir ? pinA : pinB;

    pcnt_config_t ch0 = {};
    ch0.pulse_gpio_num = gpioA;
    ch0.ctrl_gpio_num  = gpioB;
    ch0.unit           = unit;
    ch0.channel        = PCNT_CHANNEL_0;
    ch0.pos_mode       = PCNT_COUNT_INC;
    ch0.neg_mode       = PCNT_COUNT_DEC;
    ch0.lctrl_mode     = PCNT_MODE_KEEP;
    ch0.hctrl_mode     = PCNT_MODE_REVERSE;
    ch0.counter_h_lim  = 30000;
    ch0.counter_l_lim  = -30000;
    pcnt_unit_config(&ch0);

    pcnt_config_t ch1 = {};
    ch1.pulse_gpio_num = gpioB;
    ch1.ctrl_gpio_num  = gpioA;
    ch1.unit           = unit;
    ch1.channel        = PCNT_CHANNEL_1;
    ch1.pos_mode       = PCNT_COUNT_INC;
    ch1.neg_mode       = PCNT_COUNT_DEC;
    ch1.lctrl_mode     = PCNT_MODE_REVERSE;
    ch1.hctrl_mode     = PCNT_MODE_KEEP;
    ch1.counter_h_lim  = 30000;
    ch1.counter_l_lim  = -30000;
    pcnt_unit_config(&ch1);

    pcnt_set_filter_value(unit, 200);
    pcnt_filter_enable(unit);

    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

void pollHardwareEncoders() {
    int16_t cntL = 0;
    if (pcnt_get_counter_value(PCNT_UNIT_0, &cntL) == ESP_OK && cntL != 0) {
        pcnt_counter_clear(PCNT_UNIT_0);
        leftTotalCount += cntL;
    }

    int16_t cntR = 0;
    if (pcnt_get_counter_value(PCNT_UNIT_1, &cntR) == ESP_OK && cntR != 0) {
        pcnt_counter_clear(PCNT_UNIT_1);
        rightTotalCount += cntR;
    }
}

int64_t readLeftCount() {
    pollHardwareEncoders();
    return leftTotalCount;
}

int64_t readRightCount() {
    pollHardwareEncoders();
    return rightTotalCount;
}

void zeroLeftCount() {
    pcnt_counter_clear(PCNT_UNIT_0);
    leftTotalCount = 0;
    leftCtl.prevCount = 0;
}

void zeroRightCount() {
    pcnt_counter_clear(PCNT_UNIT_1);
    rightTotalCount = 0;
    rightCtl.prevCount = 0;
}

void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(L_RPWM, PWM_FREQ, PWM_RES);
    ledcAttach(L_LPWM, PWM_FREQ, PWM_RES);
    ledcAttach(R_RPWM, PWM_FREQ, PWM_RES);
    ledcAttach(R_LPWM, PWM_FREQ, PWM_RES);
    ledcWrite(L_RPWM, 0); ledcWrite(L_LPWM, 0);
    ledcWrite(R_RPWM, 0); ledcWrite(R_LPWM, 0);
#else
    ledcSetup(CH_L_RPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_L_LPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_R_RPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_R_LPWM, PWM_FREQ, PWM_RES);
    ledcAttachPin(L_RPWM, CH_L_RPWM);
    ledcAttachPin(L_LPWM, CH_L_LPWM);
    ledcAttachPin(R_RPWM, CH_R_RPWM);
    ledcAttachPin(R_LPWM, CH_R_LPWM);
#endif
}

void pwmWritePin(uint8_t pin, uint8_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    if (pin == L_RPWM) ledcWrite(CH_L_RPWM, duty);
    else if (pin == L_LPWM) ledcWrite(CH_L_LPWM, duty);
    else if (pin == R_RPWM) ledcWrite(CH_R_RPWM, duty);
    else if (pin == R_LPWM) ledcWrite(CH_R_LPWM, duty);
#endif
}

void driveLeft(float signedTarget, uint8_t pwm) {
    bool forward = signedTarget >= 0.0f;
    if (LEFT_MOTOR_INVERT) forward = !forward;
    if (forward) {
        pwmWritePin(L_LPWM, 0);
        pwmWritePin(L_RPWM, pwm);
    } else {
        pwmWritePin(L_RPWM, 0);
        pwmWritePin(L_LPWM, pwm);
    }
}

void driveRight(float signedTarget, uint8_t pwm) {
    bool forward = signedTarget >= 0.0f;
    if (RIGHT_MOTOR_INVERT) forward = !forward;
    if (forward) {
        pwmWritePin(R_LPWM, 0);
        pwmWritePin(R_RPWM, pwm);
    } else {
        pwmWritePin(R_RPWM, 0);
        pwmWritePin(R_LPWM, pwm);
    }
}

void stopLeft() {
    leftCtl.enabled = false;
    leftCtl.openLoop = false;
    leftCtl.pwm = 0;
    leftCtl.integralTerm = 0;
    leftCtl.prevMeasurement = 0;
    leftCtl.error = 0;
    pwmWritePin(L_RPWM, 0);
    pwmWritePin(L_LPWM, 0);
}

void stopRight() {
    rightCtl.enabled = false;
    rightCtl.openLoop = false;
    rightCtl.pwm = 0;
    rightCtl.integralTerm = 0;
    rightCtl.prevMeasurement = 0;
    rightCtl.error = 0;
    pwmWritePin(R_RPWM, 0);
    pwmWritePin(R_LPWM, 0);
}

void stopBoth() {
    stopLeft();
    stopRight();
}

void resetController(WheelController &c, int64_t count) {
    c.integralTerm = 0.0f;
    c.prevMeasurement = 0.0f;
    c.pwm = 0.0f;
    c.error = 0.0f;
    c.prevCount = count;
}

void updateOnePID(
    WheelController &c,
    int64_t currentCount,
    float dt,
    bool isLeft
) {
    int64_t delta = currentCount - c.prevCount;
    c.prevCount = currentCount;

    float signedRev = (float)delta / max(c.cpr, 1.0f);
    c.rawRPM = (signedRev / dt) * 60.0f;
    c.filteredRPM = RPM_FILTER_ALPHA * c.rawRPM
                  + (1.0f - RPM_FILTER_ALPHA) * c.filteredRPM;

    if (!c.enabled) {
        c.error = 0.0f;
        c.pwm = 0.0f;
        c.integralTerm = 0.0f;
        c.prevMeasurement = c.filteredRPM;
        if (isLeft) { pwmWritePin(L_RPWM, 0); pwmWritePin(L_LPWM, 0); }
        else { pwmWritePin(R_RPWM, 0); pwmWritePin(R_LPWM, 0); }
        return;
    }

    if (c.openLoop) {
        if (isLeft) driveLeft(c.targetRPM, (uint8_t)lroundf(c.pwm));
        else driveRight(c.targetRPM, (uint8_t)lroundf(c.pwm));
        return;
    }

    float targetMag = fabs(c.targetRPM);
    float actualMag = fabs(c.filteredRPM);
    c.error = targetMag - actualMag;

    float dInput = (actualMag - c.prevMeasurement) / dt;
    c.prevMeasurement = actualMag;

    float newIntegral = c.integralTerm + c.ki * c.error * dt;
    newIntegral = constrain(newIntegral, -INTEGRAL_TERM_MAX, INTEGRAL_TERM_MAX);

    float rawOut = c.kp * c.error + newIntegral - c.kd * dInput;

    if ((rawOut < (float)PWM_MAX || c.error < 0.0f) && (rawOut > 0.0f || c.error > 0.0f)) {
        c.integralTerm = newIntegral;
    }

    float out = constrain(rawOut, 0.0f, (float)PWM_MAX);

    if (out > 0.0f && out < PWM_MIN_RUNNING && targetMag > 1.0f) {
        out = PWM_MIN_RUNNING;
    }

    c.pwm = out;

    if (isLeft) driveLeft(c.targetRPM, (uint8_t)lroundf(c.pwm));
    else driveRight(c.targetRPM, (uint8_t)lroundf(c.pwm));
}

void updateControllers() {
    uint32_t now = millis();
    if (now - lastControlMs < CONTROL_PERIOD_MS) return;

    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    pollHardwareEncoders();
    updateOnePID(leftCtl, leftTotalCount, dt, true);
    updateOnePID(rightCtl, rightTotalCount, dt, false);
}

void sendTelemetry() {
    uint32_t now = millis();
    if (now - lastTelemetryMs < TELEMETRY_PERIOD_MS) return;
    lastTelemetryMs = now;

    pollHardwareEncoders();

    float leftActual = (fabs(leftCtl.filteredRPM) < 0.05f) ? 0.0f : leftCtl.filteredRPM;
    float rightActual = (fabs(rightCtl.filteredRPM) < 0.05f) ? 0.0f : rightCtl.filteredRPM;

    Serial.printf(
        "TEL,L,%.2f,%.2f,%.1f,%.2f,%lld,"
        "R,%.2f,%.2f,%.1f,%.2f,%lld\n",
        leftCtl.targetRPM,
        leftActual,
        leftCtl.pwm,
        leftCtl.error,
        (long long)leftTotalCount,

        rightCtl.targetRPM,
        rightActual,
        rightCtl.pwm,
        rightCtl.error,
        (long long)rightTotalCount
    );
}

void sendConfig() {
    Serial.printf(
        "CFG,L,%.2f,%.3f,%.3f,%.3f,%.2f,"
        "R,%.2f,%.3f,%.3f,%.3f,%.2f\n",
        leftCtl.targetRPM, leftCtl.kp, leftCtl.ki, leftCtl.kd, leftCtl.cpr,
        rightCtl.targetRPM, rightCtl.kp, rightCtl.ki, rightCtl.kd, rightCtl.cpr
    );
}

// Chẩn đoán quét logic 4 chân encoder trong 100ms
void runPinDiagnosis() {
    int trans8 = 0, trans9 = 0, trans10 = 0, trans11 = 0;
    int last8 = digitalRead(8), last9 = digitalRead(9);
    int last10 = digitalRead(10), last11 = digitalRead(11);

    uint32_t tStart = millis();
    while (millis() - tStart < 100) {
        int v8 = digitalRead(8), v9 = digitalRead(9);
        int v10 = digitalRead(10), v11 = digitalRead(11);
        if (v8 != last8)   { trans8++;  last8 = v8; }
        if (v9 != last9)   { trans9++;  last9 = v9; }
        if (v10 != last10) { trans10++; last10 = v10; }
        if (v11 != last11) { trans11++; last11 = v11; }
        delayMicroseconds(50);
    }

    Serial.printf("DIAG,L_A8:%d(lvl=%d),L_B9:%d(lvl=%d),R_A10:%d(lvl=%d),R_B11:%d(lvl=%d)\n",
        trans8, last8, trans9, last9, trans10, last10, trans11, last11);
}

bool parseSetCommand(String cmd) {
    char buf[160];
    cmd.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, ",");
    if (!tok || strcmp(tok, "SET") != 0) return false;
    char *side = strtok(nullptr, ",");
    char *sTarget = strtok(nullptr, ",");
    char *sKp = strtok(nullptr, ",");
    char *sKi = strtok(nullptr, ",");
    char *sKd = strtok(nullptr, ",");
    char *sCpr = strtok(nullptr, ",");

    if (!side || !sTarget || !sKp || !sKi || !sKd || !sCpr) {
        Serial.println("ERR,BAD_SET");
        return true;
    }

    WheelController *c = (strcmp(side, "L") == 0) ? &leftCtl : (strcmp(side, "R") == 0) ? &rightCtl : nullptr;
    if (!c) { Serial.println("ERR,BAD_SIDE"); return true; }

    c->openLoop = false;
    c->targetRPM = constrain((float)atof(sTarget), -130.0f, 130.0f);
    c->kp = max(0.0f, (float)atof(sKp));
    c->ki = max(0.0f, (float)atof(sKi));
    c->kd = max(0.0f, (float)atof(sKd));
    c->cpr = max(1.0f, (float)atof(sCpr));
    resetController(*c, (side[0] == 'L') ? readLeftCount() : readRightCount());

    Serial.printf("OK,SET,%s\n", side);
    return true;
}

bool parsePwmCommand(String cmd) {
    char buf[64];
    cmd.toCharArray(buf, sizeof(buf));
    char *tok = strtok(buf, ",");
    if (!tok || strcmp(tok, "PWM") != 0) return false;
    char *side = strtok(nullptr, ",");
    char *sVal = strtok(nullptr, ",");
    if (!side || !sVal) return false;

    float val = constrain((float)atof(sVal), -255.0f, 255.0f);
    if (strcmp(side, "L") == 0 || strcmp(side, "B") == 0) {
        leftCtl.openLoop = true;
        leftCtl.enabled = true;
        leftCtl.targetRPM = (val >= 0) ? 1.0f : -1.0f;
        leftCtl.pwm = fabs(val);
    }
    if (strcmp(side, "R") == 0 || strcmp(side, "B") == 0) {
        rightCtl.openLoop = true;
        rightCtl.enabled = true;
        rightCtl.targetRPM = (val >= 0) ? 1.0f : -1.0f;
        rightCtl.pwm = fabs(val);
    }
    Serial.printf("OK,PWM,%s,%.0f\n", side, val);
    return true;
}

void handleCommand(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    if (cmd.length() == 0) return;
    lastCommsMs = millis();

    if (cmd.startsWith("SET,")) { parseSetCommand(cmd); return; }
    if (cmd.startsWith("PWM,")) { parsePwmCommand(cmd); return; }
    if (cmd == "DIAG")          { runPinDiagnosis(); return; }
    if (cmd == "PING")          { Serial.println("PONG"); return; }
    if (cmd == "GET")           { sendConfig(); return; }

    if (cmd == "RUN,L") { resetController(leftCtl, readLeftCount()); leftCtl.openLoop = false; leftCtl.enabled = true; Serial.println("OK,RUN,L"); return; }
    if (cmd == "RUN,R") { resetController(rightCtl, readRightCount()); rightCtl.openLoop = false; rightCtl.enabled = true; Serial.println("OK,RUN,R"); return; }
    if (cmd == "RUN,B") { resetController(leftCtl, readLeftCount()); resetController(rightCtl, readRightCount()); leftCtl.openLoop = false; rightCtl.openLoop = false; leftCtl.enabled = true; rightCtl.enabled = true; Serial.println("OK,RUN,B"); return; }

    if (cmd == "STOP,L") { stopLeft(); Serial.println("OK,STOP,L"); return; }
    if (cmd == "STOP,R") { stopRight(); Serial.println("OK,STOP,R"); return; }
    if (cmd == "STOP,B") { stopBoth(); Serial.println("OK,STOP,B"); return; }

    if (cmd == "ZERO,L") { zeroLeftCount(); Serial.println("OK,ZERO,L"); return; }
    if (cmd == "ZERO,R") { zeroRightCount(); Serial.println("OK,ZERO,R"); return; }
    if (cmd == "ZERO,B") { zeroLeftCount(); zeroRightCount(); Serial.println("OK,ZERO,B"); return; }

    Serial.println("ERR,UNKNOWN_CMD");
}

void setup() {
    Serial.begin(115200);
    delay(800);

    pinMode(L_REN, OUTPUT); pinMode(L_LEN, OUTPUT);
    pinMode(R_REN, OUTPUT); pinMode(R_LEN, OUTPUT);
    digitalWrite(L_REN, LOW); digitalWrite(L_LEN, LOW);
    digitalWrite(R_REN, LOW); digitalWrite(R_LEN, LOW);

    initHardwareEncoder(PCNT_UNIT_0, L_ENC_A, L_ENC_B, LEFT_ENC_INVERT);
    initHardwareEncoder(PCNT_UNIT_1, R_ENC_A, R_ENC_B, RIGHT_ENC_INVERT);

    pwmInit();

    digitalWrite(L_REN, HIGH); digitalWrite(L_LEN, HIGH);
    digitalWrite(R_REN, HIGH); digitalWrite(R_LEN, HIGH);

    leftCtl.prevCount = readLeftCount();
    rightCtl.prevCount = readRightCount();
    lastControlMs = millis();
    lastCommsMs = millis();
    stopBoth();

    Serial.println("READY,DUAL_PID_DIAG");
}

void loop() {
    pollHardwareEncoders();

    while (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        handleCommand(cmd);
    }

    if ((leftCtl.enabled || rightCtl.enabled) && millis() - lastCommsMs > COMMS_TIMEOUT_MS) {
        stopBoth();
        Serial.println("SAFE_STOP,COMMS_TIMEOUT");
    }

    updateControllers();
    sendTelemetry();
}
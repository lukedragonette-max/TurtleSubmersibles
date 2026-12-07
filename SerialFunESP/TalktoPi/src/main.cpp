#include <Arduino.h>
#include "../../../Position Control System/src/Motor.h"
#include "../../../Position Control System/src/IMU.h"
#include "../../../Position Control System/src/DistanceSensor.h"
#include "SoftwareSerial.h"

// Every response is one line and starts with a stable record type:
//   OK ...       command completed
//   ERR ...      command rejected or hardware read failed
//   DATA ...     sensor/status data
//   INFO ...     human-readable device information
//   HELP ...     command reference
// Output is intended to be readable in Serial Monitor and easy to parse in Python.

const uint32_t SERIAL_BAUD = 115200;
const int LED_PIN = 2;
const uint8_t DEFAULT_SPEED = 180;
const uint8_t MAX_TOKENS = 5;
const size_t SERIAL_LINE_MAX = 96;

const uint32_t SENSOR_STREAM_INTERVAL_MS = 250;
const uint32_t IMU_STREAM_INTERVAL_MS = 250;
const uint32_t MOTOR_MAX_RUNTIME_MS = 10000;

// Auto-depth sequence timing.
const uint32_t AUTODEPTH_SENSOR_INTERVAL_MS = 250;
const uint32_t AUTODEPTH_SENSOR_WAIT_MS = 2000;
const uint32_t AUTODEPTH_DESCEND_MS = 5000;
const uint32_t AUTODEPTH_BOTTOM_WAIT_MS = 3000;
const uint32_t AUTODEPTH_FINAL_MOTOR_MS = 2000;
const uint8_t AUTODEPTH_SPEED = 180;

// Serial input is accumulated until Enter. Backspace and Delete edit the buffer.
String serialLine;
bool serialLineOverflow = false;

// Distance-sensor streaming state. 0 means all sensors.
bool sensorStreamActive = false;
uint8_t sensorStreamNumber = 0;
uint32_t nextSensorStreamMs = 0;

// IMU streaming state. Each sample includes Euler angles and raw accelerometer values.
bool imuStreamActive = false;
uint32_t nextImuStreamMs = 0;

// Motor watchdog state. Any active motor command is stopped after 10 seconds.
bool motorWatchdogActive = false;
uint32_t motorStopDeadlineMs = 0;

// Auto-depth state machine. It remains non-blocking so stop commands still work.
enum AutoDepthState {
    AUTODEPTH_IDLE,
    AUTODEPTH_WAITING_FOR_DISTANCE,
    AUTODEPTH_WAIT_AFTER_DISTANCE,
    AUTODEPTH_DESCENDING,
    AUTODEPTH_WAITING_AT_BOTTOM,
    AUTODEPTH_FINAL_MOTORS,
    AUTODEPTH_COMPLETE
};
AutoDepthState autoDepthState = AUTODEPTH_IDLE;
uint32_t autoDepthStateStartedMs = 0;
uint32_t nextAutoDepthSensorMs = 0;
uint8_t autoDepthDetectedSensor = 0;
uint16_t autoDepthDetectedDistanceMm = 0;

Motor motor1(13, 14, 12, 1);  // right vertical
Motor motor2(25, 27, 26, 2);  // horizontal
Motor motor3(23, 33, 32, 3);  // left vertical
Motor motor4(19, 18, 5, 4);   // left horizontal

IMU imu(20);
float angles[3] = {0.0f, 0.0f, 0.0f};
int rawImuValues[6] = {0, 0, 0, 0, 0, 0};

DistanceSensor sensor1(16, 0, 1);
DistanceSensor sensor2(16, 4, 2);
DistanceSensor sensor3(16, 2, 3);
DistanceSensor* sensors[] = {&sensor1, &sensor2, &sensor3};

String currentMotion = "stop";
uint8_t currentSpeed = 0;
String lastCommand = "none";

void printHelp();
void processCommand(String line);
void readSerialInput();
void stopAllMotors();
void runMotion(const String& motion, uint8_t speed);
void runMotor(uint8_t number, const String& direction, uint8_t speed);
void startMotorWatchdog();
void updateMotorWatchdog();
void updateAutoDepth();
void startAutoDepth();
void stopAutoDepth();
void dance();
void printStatus();
void readOneSensor(uint8_t number);
void readAllSensors();
void updateSensorStream();
void startSensorStream(uint8_t number);
void stopSensorStream();
void printImuSample();
void updateImuStream();
void startImuStream();
void stopImuStream();
void printOk(const String& command, const String& details = "");
void printError(const String& code, const String& message);
void dance();

bool parseSpeed(const String& value, uint8_t& speed) {
    long parsed = value.toInt();
    if (value.length() == 0 || parsed < 0 || parsed > 255) return false;
    speed = static_cast<uint8_t>(parsed);
    return true;
}

uint8_t tokenize(const String& line, String tokens[], uint8_t maxTokens) {
    uint8_t count = 0;
    int start = 0;
    while (start < line.length() && count < maxTokens) {
        while (start < line.length() && line[start] == ' ') start++;
        if (start >= line.length()) break;
        int end = line.indexOf(' ', start);
        if (end < 0) end = line.length();
        tokens[count++] = line.substring(start, end);
        start = end + 1;
    }
    return count;
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(500);

    motor1.begin();
    motor2.begin();
    motor3.begin();
    motor4.begin();
    imu.init();

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    serialLine.reserve(SERIAL_LINE_MAX);
    Serial.println("INFO ready baud=115200 protocol=line-v1");
    Serial.println("INFO type=help_for_commands");
}

void loop() {
    updateMotorWatchdog();
    updateAutoDepth();
    updateSensorStream();
    updateImuStream();
    readSerialInput();
}

void readSerialInput() {
    while (Serial.available() > 0) {
        char incoming = static_cast<char>(Serial.read());

        // Enter submits the command. Supporting both LF and CR keeps this
        // compatible with Serial Monitor and Python serial clients.
        if (incoming == '\n' || incoming == '\r') {
            if (serialLineOverflow) {
                printError("INPUT", "command_too_long");
            } else if (serialLine.length() > 0) {
                digitalWrite(LED_PIN, HIGH);
                processCommand(serialLine);
                digitalWrite(LED_PIN, LOW);
            }
            serialLine = "";
            serialLineOverflow = false;
            continue;
        }

        // Backspace and Delete remove the last buffered character.
        if (incoming == '\b' || incoming == 127) {
            if (serialLine.length() > 0) serialLine.remove(serialLine.length() - 1);
            continue;
        }

        // Ignore other control characters.
        if (incoming < 32) continue;

        if (serialLine.length() < SERIAL_LINE_MAX - 1) {
            serialLine += incoming;
        } else {
            serialLineOverflow = true;
        }
    }
}

void processCommand(String line) {
    line.trim();
    String token[MAX_TOKENS];
    uint8_t count = tokenize(line, token, MAX_TOKENS);
    if (count == 0) return;

    String command = token[0];
    command.toLowerCase();
    lastCommand = line;

    // Short aliases retained for compatibility with the original interface.
    if (count == 1 && command.length() == 1) {
        if (command == "f") { runMotion("forward", DEFAULT_SPEED); return; }
        if (command == "b") { runMotion("backward", DEFAULT_SPEED); return; }
        if (command == "l") { runMotion("left", DEFAULT_SPEED); return; }
        if (command == "r") { runMotion("right", DEFAULT_SPEED); return; }
        if (command == "u") { runMotion("up", DEFAULT_SPEED); return; }
        if (command == "d") { runMotion("down", DEFAULT_SPEED); return; }
        if (command == "s") { stopAllMotors(); stopSensorStream(); stopImuStream(); printOk("stop"); return; }
        if (command == "1") { runMotor(1, "forward", DEFAULT_SPEED); return; }
        if (command == "2") { runMotor(2, "forward", DEFAULT_SPEED); return; }
        if (command == "3") { runMotor(3, "forward", DEFAULT_SPEED); return; }
        if (command == "4") { runMotor(4, "forward", DEFAULT_SPEED); return; }
    }

    // Accept direct direction words as well as the documented "move" form.
    // Examples: "forward", "backward", "left", "right", "up", "down".
    if (count == 1 && (command == "forward" || command == "backward" ||
                       command == "left" || command == "right" ||
                       command == "up" || command == "down")) {
        runMotion(command, DEFAULT_SPEED);
        return;
    }

    // Original command spelling retained as an alias for "all on".
    if (count == 1 && command == "allon") {
        motor1.forward(DEFAULT_SPEED);
        delay(100);
        motor2.forward(DEFAULT_SPEED);
        delay(100);
        motor3.forward(DEFAULT_SPEED);
        delay(100);
        motor4.forward(DEFAULT_SPEED);
        currentMotion = "all_forward";
        currentSpeed = DEFAULT_SPEED;
        startMotorWatchdog();
        printOk("allon", "speed=" + String(DEFAULT_SPEED) + " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
        return;
    }

    if (command == "autodepth") {
        if (count != 1) {
            printError("ARGS", "usage_autodepth");
            return;
        }
        startAutoDepth();
        return;
    }

    if (command == "dance") {
        dance();
        return;
    }

    if (command == "help" || command == "?") {
        printHelp();
        return;
    }
    if (command == "ping") {
        Serial.printf("OK ping uptime_ms=%lu\n", (unsigned long)millis());
        return;
    }
    if (command == "status") {
        printStatus();
        return;
    }
    if (command == "stop") {
        stopAllMotors();
        stopAutoDepth();
        stopSensorStream();
        stopImuStream();
        printOk("stop");
        return;
    }
    if (command == "move") {
        if (count < 2 || count > 3) {
            printError("ARGS", "usage_move_DIRECTION_SPEED");
            return;
        }
        uint8_t speed = DEFAULT_SPEED;
        if (count == 3 && !parseSpeed(token[2], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }
        String direction = token[1];
        direction.toLowerCase();
        runMotion(direction, speed);
        return;
    }
    if (command == "all") {
        if (count < 2 || count > 3) {
            printError("ARGS", "usage_all_ON_OFF_SPEED");
            return;
        }
        String state = token[1];
        state.toLowerCase();
        if (state == "off") {
            stopAllMotors();
            printOk("all_off");
            return;
        }
        if (state == "on") {
            uint8_t speed = DEFAULT_SPEED;
            if (count == 3 && !parseSpeed(token[2], speed)) {
                printError("SPEED", "speed_must_be_0_to_255");
                return;
            }
            motor1.forward(speed);
            delay(100);
            motor2.forward(speed);
            delay(100);
            motor3.forward(speed);
            delay(100);
            motor4.forward(speed);
            currentMotion = "all_forward";
            currentSpeed = speed;
            startMotorWatchdog();
            printOk("all_on", "speed=" + String(speed) + " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
            return;
        }
        printError("VALUE", "all_requires_on_or_off");
        return;
    }
    if (command == "motor") {
        if (count < 3 || count > 4) {
            printError("ARGS", "usage_motor_NUMBER_DIRECTION_SPEED");
            return;
        }
        int number = token[1].toInt();
        uint8_t speed = DEFAULT_SPEED;
        if (count == 4 && !parseSpeed(token[3], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }
        if (number < 1 || number > 4) {
            printError("MOTOR", "motor_must_be_1_to_4");
            return;
        }
        runMotor(number, token[2], speed);
        return;
    }

    // Also accept the compact legacy form: motor1, motor2, motor3, or motor4.
    // Examples: "motor1", "motor1 backward", "motor1 forward 120".
    if (command.length() == 6 && command.startsWith("motor") && command[5] >= '1' && command[5] <= '4') {
        uint8_t number = static_cast<uint8_t>(command[5] - '0');
        String direction = "forward";
        uint8_t speed = DEFAULT_SPEED;
        if (count >= 2) direction = token[1];
        if (count >= 3 && !parseSpeed(token[2], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }
        if (count > 3) {
            printError("ARGS", "usage_motorN_DIRECTION_SPEED");
            return;
        }
        runMotor(number, direction, speed);
        return;
    }
    if (command == "sensor" || command == "ds") {
        if (count != 2) {
            printError("ARGS", "usage_sensor_NUMBER_or_off");
            return;
        }
        String value = token[1];
        value.toLowerCase();
        if (value == "off") {
            stopSensorStream();
            printOk("sensor_stream", "state=off");
            return;
        }
        int number = value.toInt();
        if (number < 1 || number > 3) {
            printError("SENSOR", "sensor_must_be_1_to_3_or_off");
            return;
        }
        startSensorStream(number);
        return;
    }
    if (command == "sensors") {
        if (count == 2) {
            String state = token[1];
            state.toLowerCase();
            if (state == "off") {
                stopSensorStream();
                printOk("sensor_stream", "state=off");
                return;
            }
        }
        if (count != 1) {
            printError("ARGS", "usage_sensors_or_sensors_off");
            return;
        }
        startSensorStream(0);
        return;
    }
    if (command == "imu") {
        if (count == 2) {
            String state = token[1];
            state.toLowerCase();
            if (state == "off") {
                stopImuStream();
                printOk("imu_stream", "state=off");
                return;
            }
            if (state != "on") {
                printError("VALUE", "imu_requires_on_or_off");
                return;
            }
        } else if (count != 1) {
            printError("ARGS", "usage_imu_or_imu_off");
            return;
        }
        startImuStream();
        return;
    }
    if (command == "led") {
        if (count != 2) {
            printError("ARGS", "usage_led_ON_OFF");
            return;
        }
        String state = token[1];
        state.toLowerCase();
        if (state == "on") digitalWrite(LED_PIN, HIGH);
        else if (state == "off") digitalWrite(LED_PIN, LOW);
        else { printError("VALUE", "led_requires_on_or_off"); return; }
        printOk("led", "state=" + state);
        return;
    }

    // Legacy sensor commands: ds1, ds2, ds3. These start continuous streaming.
    if (command == "ds1" || command == "ds2" || command == "ds3") {
        startSensorStream(command.substring(2).toInt());
        return;
    }

    printError("UNKNOWN", "type_help_for_commands");
}

void stopAllMotors() {
    motor1.stop(); motor2.stop(); motor3.stop(); motor4.stop();
    currentMotion = "stop";
    currentSpeed = 0;
    motorWatchdogActive = false;
}

void startMotorWatchdog() {
    motorWatchdogActive = true;
    motorStopDeadlineMs = millis() + MOTOR_MAX_RUNTIME_MS;
}

void updateMotorWatchdog() {
    if (!motorWatchdogActive) return;
    if ((int32_t)(millis() - motorStopDeadlineMs) >= 0) {
        motor1.stop(); motor2.stop(); motor3.stop(); motor4.stop();
        currentMotion = "stop";
        currentSpeed = 0;
        motorWatchdogActive = false;
        Serial.println("ERR MOTOR_TIMEOUT message=motors_stopped_after_10_seconds");
    }
}

void runMotion(const String& motion, uint8_t speed) {
    stopAllMotors();
    String direction = motion;
    direction.toLowerCase();

    if (direction == "forward") {
        motor2.forward(speed);
        delay(100);
        motor4.forward(speed);
    } else if (direction == "backward") {
        motor2.backward(speed);
        delay(100);
        motor4.backward(speed);
    } else if (direction == "left") {
        motor2.forward(speed);
        delay(100);
        motor4.backward(speed);
    } else if (direction == "right") {
        motor2.backward(speed);
        delay(100);
        motor4.forward(speed);
    } else if (direction == "up") {
        motor1.forward(speed);
        delay(100);
        motor3.forward(speed);
    } else if (direction == "down") {
        motor1.backward(speed);
        delay(100);
        motor3.backward(speed);
    } else {
        printError("DIRECTION", "valid_forward_backward_left_right_up_down");
        return;
    }

    currentMotion = direction;
    currentSpeed = speed;
    startMotorWatchdog();
    printOk("move", "direction=" + direction + " speed=" + String(speed) + " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
}

void runMotor(uint8_t number, const String& rawDirection, uint8_t speed) {
    String direction = rawDirection;
    direction.toLowerCase();
    Motor* motor = (number == 1) ? &motor1 : (number == 2) ? &motor2 : (number == 3) ? &motor3 : &motor4;

    if (direction == "forward") motor->forward(speed);
    else if (direction == "backward") motor->backward(speed);
    else if (direction == "stop") {
        motor->stop();
        motorWatchdogActive = false;
        currentMotion = "stop";
        currentSpeed = 0;
    } else {
        printError("DIRECTION", "motor_direction_forward_backward_stop");
        return;
    }

    if (direction == "forward" || direction == "backward") {
        currentMotion = "motor_" + String(number) + "_" + direction;
        currentSpeed = speed;
        startMotorWatchdog();
    }
    printOk("motor", "number=" + String(number) + " direction=" + direction + " speed=" + String(speed) + " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
}

void printStatus() {
    const char* autoDepthName = "idle";
    if (autoDepthState == AUTODEPTH_WAITING_FOR_DISTANCE) autoDepthName = "waiting_for_distance";
    else if (autoDepthState == AUTODEPTH_WAIT_AFTER_DISTANCE) autoDepthName = "waiting_after_distance";
    else if (autoDepthState == AUTODEPTH_DESCENDING) autoDepthName = "descending";
    else if (autoDepthState == AUTODEPTH_WAITING_AT_BOTTOM) autoDepthName = "waiting_at_bottom";
    else if (autoDepthState == AUTODEPTH_FINAL_MOTORS) autoDepthName = "final_motors";
    else if (autoDepthState == AUTODEPTH_COMPLETE) autoDepthName = "complete";

    Serial.printf("DATA status uptime_ms=%lu motion=%s speed=%u motor_watchdog=%s sensor_stream=%s imu_stream=%s autodepth=%s last_command=%s\n",
                  (unsigned long)millis(), currentMotion.c_str(), currentSpeed,
                  motorWatchdogActive ? "on" : "off",
                  sensorStreamActive ? "on" : "off",
                  imuStreamActive ? "on" : "off",
                  autoDepthName, lastCommand.c_str());
}

void startAutoDepth() {
    if (autoDepthState != AUTODEPTH_IDLE && autoDepthState != AUTODEPTH_COMPLETE) {
        printError("BUSY", "autodepth_already_running");
        return;
    }

    stopAllMotors();
    stopSensorStream();
    motorWatchdogActive = false;
    autoDepthDetectedSensor = 0;
    autoDepthDetectedDistanceMm = 0;
    autoDepthState = AUTODEPTH_WAITING_FOR_DISTANCE;
    autoDepthStateStartedMs = millis();
    nextAutoDepthSensorMs = 0;
    printOk("autodepth", "state=waiting_for_nonzero_distance speed=180");
}

void stopAutoDepth() {
    if (autoDepthState != AUTODEPTH_IDLE && autoDepthState != AUTODEPTH_COMPLETE) {
        stopAllMotors();
        Serial.println("OK command=autodepth state=cancelled");
    }
    autoDepthState = AUTODEPTH_IDLE;
    autoDepthDetectedSensor = 0;
    autoDepthDetectedDistanceMm = 0;
}

void updateAutoDepth() {
    if (autoDepthState == AUTODEPTH_IDLE || autoDepthState == AUTODEPTH_COMPLETE) return;

    uint32_t now = millis();

    if (autoDepthState == AUTODEPTH_WAITING_FOR_DISTANCE) {
        if ((int32_t)(now - nextAutoDepthSensorMs) < 0) return;
        nextAutoDepthSensorMs = now + AUTODEPTH_SENSOR_INTERVAL_MS;

        for (uint8_t number = 1; number <= 3; number++) {
            uint16_t distance = 0;
            if (sensors[number - 1]->readSensor(distance, 0) && distance != 0) {
                autoDepthDetectedSensor = number;
                autoDepthDetectedDistanceMm = distance;
                autoDepthState = AUTODEPTH_WAIT_AFTER_DISTANCE;
                autoDepthStateStartedMs = now;
                Serial.printf("DATA autodepth sensor=%u distance_mm=%u state=distance_detected\n",
                              number, distance);
                Serial.printf("INFO autodepth waiting_ms=%lu\n",
                              (unsigned long)AUTODEPTH_SENSOR_WAIT_MS);
                return;
            }
        }
        return;
    }

    if (autoDepthState == AUTODEPTH_WAIT_AFTER_DISTANCE) {
        if ((uint32_t)(now - autoDepthStateStartedMs) < AUTODEPTH_SENSOR_WAIT_MS) return;

        // Start the two vertical motors 100 ms apart, matching the normal
        // directional movement behavior.
        motor1.backward(AUTODEPTH_SPEED);
        delay(100);
        motor3.backward(AUTODEPTH_SPEED);
        autoDepthState = AUTODEPTH_DESCENDING;
        autoDepthStateStartedMs = millis();
        Serial.printf("OK command=autodepth state=descending speed=%u duration_ms=%lu\n",
                      AUTODEPTH_SPEED, (unsigned long)AUTODEPTH_DESCEND_MS);
        return;
    }

    if (autoDepthState == AUTODEPTH_DESCENDING) {
        if ((uint32_t)(now - autoDepthStateStartedMs) < AUTODEPTH_DESCEND_MS) return;
        motor1.stop();
        motor3.stop();
        autoDepthState = AUTODEPTH_WAITING_AT_BOTTOM;
        autoDepthStateStartedMs = now;
        Serial.printf("OK command=autodepth state=bottom_wait duration_ms=%lu\n",
                      (unsigned long)AUTODEPTH_BOTTOM_WAIT_MS);
        return;
    }

    if (autoDepthState == AUTODEPTH_WAITING_AT_BOTTOM) {
        if ((uint32_t)(now - autoDepthStateStartedMs) < AUTODEPTH_BOTTOM_WAIT_MS) return;

        // Run all motors forward at the requested speed. They are started
        // sequentially to preserve the 100 ms motor-start spacing.
        motor1.forward(AUTODEPTH_SPEED);
        delay(100);
        motor2.forward(AUTODEPTH_SPEED);
        delay(100);
        motor3.forward(AUTODEPTH_SPEED);
        delay(100);
        motor4.forward(AUTODEPTH_SPEED);
        autoDepthState = AUTODEPTH_FINAL_MOTORS;
        autoDepthStateStartedMs = millis();
        Serial.printf("OK command=autodepth state=final_motors speed=%u duration_ms=%lu\n",
                      AUTODEPTH_SPEED, (unsigned long)AUTODEPTH_FINAL_MOTOR_MS);
        return;
    }

    if (autoDepthState == AUTODEPTH_FINAL_MOTORS) {
        if ((uint32_t)(now - autoDepthStateStartedMs) < AUTODEPTH_FINAL_MOTOR_MS) return;
        stopAllMotors();
        autoDepthState = AUTODEPTH_COMPLETE;
        Serial.println("OK command=autodepth state=complete");
    }
}

void readOneSensor(uint8_t number) {
    uint16_t distance = 0;
    bool success = sensors[number - 1]->readSensor(distance, 0);
    if (success) {
        Serial.printf("DATA sensor number=%u distance_mm=%u\n", number, distance);
    } else {
        Serial.printf("ERR SENSOR_READ sensor=%u message=read_failed\n", number);
    }
}

void readAllSensors() {
    for (uint8_t number = 1; number <= 3; number++) readOneSensor(number);
}

void startSensorStream(uint8_t number) {
    if (number > 3) {
        printError("SENSOR", "sensor_must_be_1_to_3_or_0_for_all");
        return;
    }
    sensorStreamNumber = number;
    sensorStreamActive = true;
    nextSensorStreamMs = 0;
    Serial.printf("OK command=sensor_stream state=on sensor=%u interval_ms=%lu\n",
                  sensorStreamNumber, (unsigned long)SENSOR_STREAM_INTERVAL_MS);
}

void stopSensorStream() {
    sensorStreamActive = false;
    sensorStreamNumber = 0;
}

void updateSensorStream() {
    if (!sensorStreamActive) return;
    uint32_t now = millis();
    if ((int32_t)(now - nextSensorStreamMs) < 0) return;
    nextSensorStreamMs = now + SENSOR_STREAM_INTERVAL_MS;
    if (sensorStreamNumber == 0) readAllSensors();
    else readOneSensor(sensorStreamNumber);
}

void printImuSample() {
    imu.read_angles(angles);
    imu.read_raw_angles(rawImuValues);
    Serial.printf("DATA imu yaw=%.5f pitch=%.5f roll=%.5f accel_x=%d accel_y=%d accel_z=%d gyro_x=%d gyro_y=%d gyro_z=%d\n",
                  angles[0], angles[1], angles[2],
                  rawImuValues[0], rawImuValues[1], rawImuValues[2],
                  rawImuValues[3], rawImuValues[4], rawImuValues[5]);
}

void startImuStream() {
    imuStreamActive = true;
    nextImuStreamMs = 0;
    Serial.printf("OK command=imu_stream state=on interval_ms=%lu fields=yaw_pitch_roll_accelerometer_gyro\n",
                  (unsigned long)IMU_STREAM_INTERVAL_MS);
}

void stopImuStream() {
    imuStreamActive = false;
}

void updateImuStream() {
    if (!imuStreamActive) return;
    uint32_t now = millis();
    if ((int32_t)(now - nextImuStreamMs) < 0) return;
    nextImuStreamMs = now + IMU_STREAM_INTERVAL_MS;
    printImuSample();
}

void printOk(const String& command, const String& details) {
    Serial.print("OK command=");
    Serial.print(command);
    if (details.length() > 0) {
        Serial.print(" ");
        Serial.print(details);
    }
    Serial.println();
}

void printError(const String& code, const String& message) {
    Serial.print("ERR code=");
    Serial.print(code);
    Serial.print(" message=");
    Serial.println(message);
}

void printHelp() {
    Serial.println("HELP protocol=line-v1 responses=OK_ERR_DATA_INFO_HELP");
    Serial.println("HELP input                         commands_run_when_Enter_is_pressed");
    Serial.println("HELP editing                       Backspace_and_Delete_supported");
    Serial.println("HELP help                          show_this_help");
    Serial.println("HELP status                        show_motion_and_stream_status");
    Serial.println("HELP ping                          check_connection_and_uptime");
    Serial.println("HELP stop                          stop_motors_and_all_streams");
    Serial.println("HELP move DIRECTION [SPEED]        forward_backward_left_right_up_down");
    Serial.println("HELP all on [SPEED]                run_all_motors_forward_max_10_seconds");
    Serial.println("HELP all off                       stop_all_motors");
    Serial.println("HELP motor N DIRECTION [SPEED]     N=1..4_forward_backward_stop");
    Serial.println("HELP motorN [DIRECTION] [SPEED]     legacy_compact_form_motor1_to_motor4");
    Serial.println("HELP sensor N                      stream_sensor_N_until_sensor_off");
    Serial.println("HELP sensor off                    stop_sensor_stream");
    Serial.println("HELP sensors                       stream_all_distance_sensors");
    Serial.println("HELP sensors off                   stop_sensor_stream");
    Serial.println("HELP imu                           stream_angles_raw_accelerometer_and_gyro");
    Serial.println("HELP imu off                       stop_imu_stream");
    Serial.println("HELP led on|off                    control_status_LED");
    Serial.println("HELP aliases                       f_b_l_r_u_d_s_1_2_3_4_allon_ds1_ds2_ds3");
    Serial.println("HELP speed                         PWM_range_0_to_255_default_180");
    Serial.println("HELP motor_safety                  every_motor_command_stops_after_10_seconds");
    Serial.println("HELP autodepth                     wait_for_distance_then_descend_and_run_motors");
    Serial.println("HELP autodepth_sequence            detect_nonzero_wait_2s_down_5s_wait_3s_all_motors_2s");
}

void dance() {
    printOk("DANCE", "put_in_the_water_now");
    delay(7000);
    motor1.backward(250);
    delay(100);
    motor3.backward(250);
    delay(5000);
    motor1.stop();
    motor3.stop();
    delay(5000);
    motor1.forward(DEFAULT_SPEED);
    delay(100);
    motor3.forward(DEFAULT_SPEED);
    delay(1000);
    motor1.stop();
    motor3.stop();
    Serial.println("OK command=dance state=complete");
}

// -----------------------------------------------------------------------------
// Legacy experimental functionality retained for future implementation.
// These blocks are intentionally commented out and do not run.
// -----------------------------------------------------------------------------

// void moveZ(uint16_t target) {
//     bool success = false;
//     while (!success) {
//         // Keep the IMU fresh while controlling vertical position.
//         imu.read_raw_angles(rawImuValues);
//
//         // Collect five valid distance readings and filter them.
//         float avgReading = 0;
//         int goodReadings = 0;
//         uint16_t reading = 0;
//         while (goodReadings < 5) {
//             if (sensor1.readSensor(reading, 0)) {
//                 goodReadings++;
//                 // dsfilter1.addReading(reading);
//             }
//         }
//         // avgReading = dsfilter1.getAverage();
//
//         float error = target - avgReading;
//         if (std::abs(error) <= 15.0f) {
//             motor1.stop();
//             motor3.stop();
//             success = true;
//             break;
//         }
//
//         if (error < 0) {
//             motor1.forward(170);
//             motor3.forward(170);
//         } else {
//             motor1.backward(170);
//             motor3.backward(170);
//         }
//         delay(10);
//     }
// }

// Legacy IMU diagnostic stream retained as comments. The active "imu" command
// now provides a non-blocking version of this behavior.
// if (dataFromPi.equals("pingimu")) {
//     unsigned long start = millis();
//     imu.read_angles(angles);
//     while (millis() - start < 1000000) {
//         imu.read_angles(angles);
//         yawFilter[imuFilterIndex] = angles[0];
//         imuFilterIndex = (imuFilterIndex + 1) % 8;
//         angles[0] = (yawFilter[0] + yawFilter[1] + yawFilter[2] + yawFilter[3] +
//                      yawFilter[4] + yawFilter[5] + yawFilter[6] + yawFilter[7]) / 8.0;
//         imu.printYawPitchRoll(angles);
//     }
// }

// if (dataFromPi.equals("rawimu")) {
//     unsigned long start = millis();
//     while (millis() - start < 100000) {
//         imu.read_raw_angles(rawImuValues);
//         imu.printRawValues(rawImuValues);
//         delay(50);
//     }
// }


#include <Arduino.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

const char *BT_DEVICE_NAME = "EMG-Rover";

const uint8_t IN1_PIN = 25;
const uint8_t IN2_PIN = 26;
const uint8_t IN3_PIN = 33;
const uint8_t IN4_PIN = 27;

const uint32_t HEARTBEAT_TIMEOUT_MS = 1500;

bool armed = false;
uint32_t lastHeartbeat = 0;


void stopMotors() {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
}


void setMotorInputs(
    bool in1,
    bool in2,
    bool in3,
    bool in4
) {
    digitalWrite(IN1_PIN, in1);
    digitalWrite(IN2_PIN, in2);
    digitalWrite(IN3_PIN, in3);
    digitalWrite(IN4_PIN, in4);
}


void moveForward() {
    setMotorInputs(1, 0, 1, 0);
}


void moveReverse() {
    setMotorInputs(0, 1, 0, 1);
}


void turnLeft() {
    setMotorInputs(0, 1, 1, 0);
}


void turnRight() {
    setMotorInputs(1, 0, 0, 1);
}


void disarm() {
    stopMotors();
    armed = false;
    lastHeartbeat = 0;
}


void handleCommand(char command) {

    uint32_t now = millis();

    switch (command) {

        case 'S':
            stopMotors();
            armed = true;
            lastHeartbeat = now;
            break;

        case 'H':
            if (armed) {
                lastHeartbeat = now;
            }
            break;

        case 'F':
        case 'B':
        case 'L':
        case 'R':

            if (!armed) {
                stopMotors();
                return;
            }

            if (now - lastHeartbeat >= HEARTBEAT_TIMEOUT_MS) {
                disarm();
                return;
            }

            lastHeartbeat = now;

            switch (command) {

                case 'F':
                    moveForward();
                    break;

                case 'B':
                    moveReverse();
                    break;

                case 'L':
                    turnLeft();
                    break;

                case 'R':
                    turnRight();
                    break;
            }

            break;

        default:
            break;
    }
}


void setup() {

    Serial.begin(115200);

    pinMode(IN1_PIN, OUTPUT);
    pinMode(IN2_PIN, OUTPUT);
    pinMode(IN3_PIN, OUTPUT);
    pinMode(IN4_PIN, OUTPUT);

    stopMotors();

    if (!SerialBT.begin(BT_DEVICE_NAME)) {
        Serial.println("Bluetooth initialization failed");
        return;
    }

    Serial.println("ESP32 ready");
    Serial.println("Bluetooth started");
    Serial.println(BT_DEVICE_NAME);
}


void loop() {

    if (!SerialBT.hasClient()) {

        if (armed) {
            disarm();
        }

        return;
    }

    while (SerialBT.available()) {

        char command = static_cast<char>(SerialBT.read());

        if (command == '\n' || command == '\r') {
            continue;
        }

        handleCommand(command);
    }

    if (
        armed &&
        millis() - lastHeartbeat >= HEARTBEAT_TIMEOUT_MS
    ) {
        disarm();
        Serial.println("Heartbeat timeout - motors stopped");
    }
}


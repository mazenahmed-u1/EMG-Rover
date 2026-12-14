
#include <Arduino.h>
#include <BluetoothSerial.h>

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled
#endif

#if !defined(CONFIG_BT_SPP_ENABLED)
#error Bluetooth SPP is not enabled
#endif

BluetoothSerial SerialBT;

constexpr char BT_DEVICE_NAME[] = "MyoDrive-ESP32";

constexpr uint32_t SERIAL_BAUDRATE = 115200;
constexpr uint32_t COMMAND_TIMEOUT_MS = 2000;

constexpr uint8_t IN_PINS[4] = {25, 26, 27, 33};

constexpr uint32_t PWM_FREQUENCY = 1000;
constexpr uint8_t PWM_RESOLUTION = 8;

constexpr uint8_t DRIVE_DUTY = 255;
constexpr uint8_t TURN_DUTY = 150;

constexpr uint8_t P_STOP = 0b0000;
constexpr uint8_t P_FORWARD = 0b0101;
constexpr uint8_t P_REVERSE = 0b1010;
constexpr uint8_t P_LEFT = 0b0110;
constexpr uint8_t P_RIGHT = 0b1001;

char currentCommand = 'S';

bool outputsReady = false;
bool wasConnected = false;
bool commandArmed = false;

uint32_t lastHeartbeat = 0;


bool initializeMotorOutputs() {
    for (uint8_t pin : IN_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }

    for (uint8_t pin : IN_PINS) {
        if (!ledcAttach(pin, PWM_FREQUENCY, PWM_RESOLUTION)) {
            Serial.printf("LEDC initialization failed on GPIO %u\n", pin);
            return false;
        }

        ledcWrite(pin, 0);
    }

    outputsReady = true;
    return true;
}


void writePattern(uint8_t pattern, uint8_t duty) {
    if (!outputsReady) {
        return;
    }

    for (uint8_t i = 0; i < 4; i++) {
        bool active = (pattern & (1U << (3U - i))) != 0;

        ledcWrite(
            IN_PINS[i],
            active ? duty : 0
        );
    }
}


void stopMotors() {
    if (outputsReady) {
        writePattern(P_STOP, 0);
    } else {
        for (uint8_t pin : IN_PINS) {
            digitalWrite(pin, LOW);
        }
    }

    currentCommand = 'S';
}


void applyCommand(char command) {
    if (!commandArmed) {
        return;
    }

    if (command == currentCommand) {
        return;
    }

    uint8_t pattern;
    uint8_t duty;

    switch (command) {
        case 'F':
            pattern = P_FORWARD;
            duty = DRIVE_DUTY;
            break;

        case 'B':
            pattern = P_REVERSE;
            duty = DRIVE_DUTY;
            break;

        case 'L':
            pattern = P_LEFT;
            duty = TURN_DUTY;
            break;

        case 'R':
            pattern = P_RIGHT;
            duty = TURN_DUTY;
            break;

        default:
            return;
    }

    writePattern(P_STOP, 0);
    delay(5);

    writePattern(pattern, duty);

    currentCommand = command;

    Serial.printf(
        "Command: %c | IN1..IN4: %d%d%d%d | Duty: %u\n",
        command,
        (pattern >> 3) & 1,
        (pattern >> 2) & 1,
        (pattern >> 1) & 1,
        pattern & 1,
        duty
    );
}


bool isMovementCommand(char command) {
    return command == 'F' ||
           command == 'B' ||
           command == 'L' ||
           command == 'R';
}


void handleCommand(char command) {
    if (command == 'S') {
        stopMotors();

        commandArmed = true;
        lastHeartbeat = millis();

        Serial.println("STOP received - controller armed");
        return;
    }

    if (command == 'H') {
        if (commandArmed) {
            lastHeartbeat = millis();
        }

        return;
    }

    if (!isMovementCommand(command)) {
        return;
    }

    if (!commandArmed) {
        return;
    }

    lastHeartbeat = millis();
    applyCommand(command);
}


void setup() {
    Serial.begin(SERIAL_BAUDRATE);

    Serial.println();
    Serial.println("MyoDrive ESP32 starting...");

    if (!initializeMotorOutputs()) {
        stopMotors();
        Serial.println("Motor output initialization failed!");

        while (true) {
            stopMotors();
            delay(1000);
        }
    }

    stopMotors();

    if (!SerialBT.begin(BT_DEVICE_NAME)) {
        stopMotors();

        Serial.println("Bluetooth initialization failed!");

        while (true) {
            stopMotors();
            delay(1000);
        }
    }

    Serial.println("Bluetooth initialized.");
    Serial.printf("Device name: %s\n", BT_DEVICE_NAME);
    Serial.println("Waiting for Bluetooth connection...");
}


void loop() {
    bool connected = SerialBT.connected();

    if (!connected) {
        if (wasConnected) {
            stopMotors();

            commandArmed = false;
            lastHeartbeat = 0;

            Serial.println("Bluetooth disconnected - STOP");
        }

        wasConnected = false;
        delay(5);
        return;
    }

    if (!wasConnected) {
        stopMotors();

        commandArmed = false;
        lastHeartbeat = 0;

        wasConnected = true;

        Serial.println("Bluetooth connected.");
        Serial.println("Waiting for STOP handshake...");
    }

    while (SerialBT.available()) {
        int incoming = SerialBT.read();

        if (incoming < 0) {
            break;
        }

        char command = static_cast<char>(incoming);

        if (command == '\r' || command == '\n') {
            continue;
        }

        handleCommand(command);
    }

    if (
        commandArmed &&
        millis() - lastHeartbeat > COMMAND_TIMEOUT_MS
    ) {
        stopMotors();
        commandArmed = false;
        lastHeartbeat = 0;

        Serial.println("Heartbeat timeout - STOP - DISARMED");
    }

    delay(2);
}


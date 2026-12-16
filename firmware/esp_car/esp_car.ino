
#include <WiFi.h>

// ============================================================
// MyoDrive - ESP32 Wi-Fi Motor Controller
//
// Communication:
//   Wi-Fi Access Point + TCP Server
//
// Commands:
//   F = Forward
//   B = Backward
//   L = Left
//   R = Right
//   S = Stop
//   H = Heartbeat
//
// TCP:
//   IP   = 192.168.4.1
//   PORT = 3333
// ============================================================


// ======================== Wi-Fi ==============================

const char* WIFI_SSID = "MyoDrive-WiFi";
const char* WIFI_PASSWORD = "MyoDrive2026";

constexpr uint16_t TCP_PORT = 3333;

IPAddress localIP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;


// ======================== Motor Pins =========================
//
// Previous wiring:
//
// PC1 -> L298N IN1 -> GPIO 25
// PC2 -> L298N IN2 -> GPIO 26
// PC4 -> L298N IN3 -> GPIO 33
// PC3 -> L298N IN4 -> GPIO 27
//
// Optocouplers are active HIGH.
// ENA and ENB are permanently connected to 5V.
//

constexpr uint8_t MOTOR_IN1 = 25;
constexpr uint8_t MOTOR_IN2 = 26;
constexpr uint8_t MOTOR_IN3 = 33;
constexpr uint8_t MOTOR_IN4 = 27;


// ======================== Watchdog ===========================

constexpr unsigned long FAILSAFE_TIMEOUT_MS = 1000;

unsigned long lastHeartbeatMs = 0;

bool clientConnected = false;


// ======================== Commands ===========================

enum class MotorCommand : uint8_t {
    STOP,
    FORWARD,
    BACKWARD,
    LEFT,
    RIGHT
};


// ======================== Motor Control ======================

void stopMotors() {

    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, LOW);
    digitalWrite(MOTOR_IN3, LOW);
    digitalWrite(MOTOR_IN4, LOW);
}


void setMotorInputs(
    bool in1,
    bool in2,
    bool in3,
    bool in4
) {

    // Turn everything off before changing direction.
    stopMotors();

    digitalWrite(MOTOR_IN1, in1 ? HIGH : LOW);
    digitalWrite(MOTOR_IN2, in2 ? HIGH : LOW);
    digitalWrite(MOTOR_IN3, in3 ? HIGH : LOW);
    digitalWrite(MOTOR_IN4, in4 ? HIGH : LOW);
}


void executeCommand(MotorCommand command) {

    switch (command) {

        case MotorCommand::FORWARD:

            // IN1 IN2 IN3 IN4 = 1 0 1 0
            setMotorInputs(HIGH, LOW, HIGH, LOW);
            break;


        case MotorCommand::BACKWARD:

            // IN1 IN2 IN3 IN4 = 0 1 0 1
            setMotorInputs(LOW, HIGH, LOW, HIGH);
            break;


        case MotorCommand::LEFT:

            // IN1 IN2 IN3 IN4 = 0 1 1 0
            setMotorInputs(LOW, HIGH, HIGH, LOW);
            break;


        case MotorCommand::RIGHT:

            // IN1 IN2 IN3 IN4 = 1 0 0 1
            setMotorInputs(HIGH, LOW, LOW, HIGH);
            break;


        case MotorCommand::STOP:

        default:

            stopMotors();
            break;
    }
}


// ======================== Command Parser =====================

void processCommand(char command) {

    // Accept lowercase commands too.
    if (command >= 'a' && command <= 'z') {
        command -= ('a' - 'A');
    }

    switch (command) {

        case 'H':

            // Heartbeat only.
            lastHeartbeatMs = millis();
            break;


        case 'F':

            lastHeartbeatMs = millis();
            executeCommand(MotorCommand::FORWARD);

            Serial.println("[WiFi] FORWARD");
            break;


        case 'B':

            lastHeartbeatMs = millis();
            executeCommand(MotorCommand::BACKWARD);

            Serial.println("[WiFi] BACKWARD");
            break;


        case 'L':

            lastHeartbeatMs = millis();
            executeCommand(MotorCommand::LEFT);

            Serial.println("[WiFi] LEFT");
            break;


        case 'R':

            lastHeartbeatMs = millis();
            executeCommand(MotorCommand::RIGHT);

            Serial.println("[WiFi] RIGHT");
            break;


        case 'S':

            lastHeartbeatMs = millis();
            executeCommand(MotorCommand::STOP);

            Serial.println("[WiFi] STOP");
            break;


        // Ignore line endings and unrelated bytes.
        case '\r':
        case '\n':
            break;


        default:

            Serial.print("[WiFi] Unknown command: ");
            Serial.println(command);
            break;
    }
}


// ======================== Wi-Fi Client ========================

void acceptClient() {

    if (clientConnected) {
        return;
    }

    WiFiClient incomingClient = tcpServer.available();

    if (!incomingClient) {
        return;
    }

    tcpClient = incomingClient;
    tcpClient.setNoDelay(true);

    clientConnected = true;

    // Always start safely.
    stopMotors();

    lastHeartbeatMs = millis();

    Serial.println();
    Serial.println("[WiFi] Client connected");
    Serial.print("[WiFi] Client IP: ");
    Serial.println(tcpClient.remoteIP());
}


void disconnectClient() {

    stopMotors();

    if (tcpClient) {
        tcpClient.stop();
    }

    clientConnected = false;

    Serial.println("[WiFi] Client disconnected");
    Serial.println("[WiFi] Motors STOPPED");
}


void receiveCommands() {

    if (!clientConnected) {
        return;
    }

    if (!tcpClient.connected()) {

        disconnectClient();
        return;
    }

    // TCP is a byte stream.
    // Read every available byte, not just one.
    while (tcpClient.available() > 0) {

        char command = static_cast<char>(tcpClient.read());

        processCommand(command);
    }
}


// ======================== Watchdog ============================

void checkWatchdog() {

    if (!clientConnected) {
        return;
    }

    unsigned long currentMs = millis();

    if (currentMs - lastHeartbeatMs > FAILSAFE_TIMEOUT_MS) {

        Serial.println("[Watchdog] Timeout!");
        Serial.println("[Watchdog] Stopping motors");

        disconnectClient();
    }
}


// ======================== Setup ===============================

void setup() {

    Serial.begin(115200);

    // Configure motor pins.
    pinMode(MOTOR_IN1, OUTPUT);
    pinMode(MOTOR_IN2, OUTPUT);
    pinMode(MOTOR_IN3, OUTPUT);
    pinMode(MOTOR_IN4, OUTPUT);

    // Safe initial state.
    stopMotors();

    Serial.println();
    Serial.println("================================");
    Serial.println("       MyoDrive ESP32");
    Serial.println("       Wi-Fi Controller");
    Serial.println("================================");

    // Start Wi-Fi Access Point.
    WiFi.mode(WIFI_AP);

    WiFi.softAPConfig(
        localIP,
        gateway,
        subnet
    );

    bool apStarted = WiFi.softAP(
        WIFI_SSID,
        WIFI_PASSWORD
    );

    if (!apStarted) {

        Serial.println("[WiFi] AP initialization FAILED");

        stopMotors();

        while (true) {
            delay(1000);
        }
    }

    // Start TCP server.
    tcpServer.begin();

    lastHeartbeatMs = millis();

    Serial.println("[WiFi] Access Point started");
    Serial.print("[WiFi] SSID: ");
    Serial.println(WIFI_SSID);

    Serial.print("[WiFi] Password: ");
    Serial.println(WIFI_PASSWORD);

    Serial.print("[WiFi] IP: ");
    Serial.println(WiFi.softAPIP());

    Serial.print("[WiFi] TCP Port: ");
    Serial.println(TCP_PORT);

    Serial.println("[WiFi] Waiting for Python client...");

    Serial.println("================================");
}


// ======================== Main Loop ===========================

void loop() {

    // Accept a new client when disconnected.
    acceptClient();

    // Receive F/B/L/R/S/H commands.
    receiveCommands();

    // Stop on communication timeout.
    checkWatchdog();

    delay(1);
}


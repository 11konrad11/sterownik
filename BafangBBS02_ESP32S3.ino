#include <Arduino.h>
#include <math.h>

// Change these to free GPIO pins on your ESP32-S3 board.
static constexpr int MOTOR_RX_PIN = 17;
static constexpr int MOTOR_TX_PIN = 18;
static constexpr uint32_t MOTOR_BAUD = 1200;

static constexpr size_t BASIC_DATA_LEN = 24;
static constexpr size_t PEDAL_DATA_LEN = 11;
static constexpr size_t THROTTLE_DATA_LEN = 6;
static constexpr size_t INFO_DATA_LEN = 16;

HardwareSerial MotorSerial(1);

uint8_t basicData[BASIC_DATA_LEN];
uint8_t pedalData[PEDAL_DATA_LEN];
uint8_t throttleData[THROTTLE_DATA_LEN];
uint8_t infoData[INFO_DATA_LEN];

bool haveBasic = false;
bool haveInfo = false;
bool havePedal = false;
bool haveThrottle = false;
bool pendingBasicWrite = false;
uint8_t pendingBasic[BASIC_DATA_LEN];

void discardPendingInput() {
    while (MotorSerial.available() > 0) {
        MotorSerial.read();
    }
}

bool readResponse(uint8_t expectedCode, uint8_t *payload,
                  size_t &payloadLength, uint32_t timeoutMs) {
    uint8_t buffer[160];
    size_t used = 0;
    const uint32_t started = millis();

    while (millis() - started < timeoutMs) {
        while (MotorSerial.available() > 0) {
            const int value = MotorSerial.read();
            if (value < 0) {
                break;
            }
            if (used == sizeof(buffer)) {
                memmove(buffer, buffer + 1, sizeof(buffer) - 1);
                --used;
            }
            buffer[used++] = static_cast<uint8_t>(value);

            while (used >= 3) {
                const size_t dataLength = buffer[1];
                if (dataLength > sizeof(buffer) - 3) {
                    memmove(buffer, buffer + 1, --used);
                    continue;
                }

                const size_t frameLength = dataLength + 3;
                if (used < frameLength) {
                    break;
                }

                uint8_t checksum = 0;
                for (size_t i = 0; i < frameLength - 1; ++i) {
                    checksum = static_cast<uint8_t>(checksum + buffer[i]);
                }
                if (checksum != buffer[frameLength - 1]) {
                    memmove(buffer, buffer + 1, --used);
                    continue;
                }

                if (buffer[0] == expectedCode) {
                    payloadLength = dataLength;
                    memcpy(payload, buffer + 2, dataLength);
                    return true;
                }

                used -= frameLength;
                memmove(buffer, buffer + frameLength, used);
            }
        }
        delay(1);
    }
    return false;
}

bool sendReadRequest(const uint8_t *request, size_t requestLength,
                     uint8_t responseCode, uint8_t *payload,
                     size_t expectedLength) {
    discardPendingInput();
    MotorSerial.write(request, requestLength);
    MotorSerial.flush();

    size_t receivedLength = 0;
    if (!readResponse(responseCode, payload, receivedLength, 3000)) {
        return false;
    }
    return receivedLength == expectedLength;
}

bool readWriteAck(uint8_t expectedCode, uint8_t &result,
                  uint32_t timeoutMs) {
    uint8_t buffer[3];
    size_t used = 0;
    const uint32_t started = millis();

    while (millis() - started < timeoutMs) {
        while (MotorSerial.available() > 0) {
            const int value = MotorSerial.read();
            if (value < 0) {
                break;
            }
            buffer[used++] = static_cast<uint8_t>(value);
            if (used == sizeof(buffer)) {
                const uint8_t checksum =
                    static_cast<uint8_t>(buffer[0] + buffer[1]);
                if (buffer[0] == expectedCode &&
                    checksum == buffer[2]) {
                    result = buffer[1];
                    return true;
                }
                buffer[0] = buffer[1];
                buffer[1] = buffer[2];
                used = 2;
            }
        }
        delay(1);
    }
    return false;
}

void printHex(const uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; ++i) {
        if (i != 0) {
            Serial.print(' ');
        }
        if (data[i] < 0x10) {
            Serial.print('0');
        }
        Serial.print(data[i], HEX);
    }
    Serial.println();
}

bool readMotor() {
    const uint8_t infoRequest[] = {0x11, 0x51, 0x04, 0xB0, 0x05};
    const uint8_t basicRequest[] = {0x11, 0x52};
    const uint8_t pedalRequest[] = {0x11, 0x53};
    const uint8_t throttleRequest[] = {0x11, 0x54};

    haveInfo = sendReadRequest(infoRequest, sizeof(infoRequest), 0x51,
                               infoData, INFO_DATA_LEN);
    haveBasic = sendReadRequest(basicRequest, sizeof(basicRequest), 0x52,
                                basicData, BASIC_DATA_LEN);
    havePedal = sendReadRequest(pedalRequest, sizeof(pedalRequest), 0x53,
                                pedalData, PEDAL_DATA_LEN);
    haveThrottle = sendReadRequest(throttleRequest, sizeof(throttleRequest),
                                   0x54, throttleData, THROTTLE_DATA_LEN);

    Serial.println(F("Odczyt:"));
    Serial.print(F("  info: "));
    Serial.println(haveInfo ? F("OK") : F("brak odpowiedzi / zly format"));
    if (haveInfo) {
        Serial.print(F("  producent/model: "));
        Serial.write(infoData, 8);
        Serial.println();
        Serial.print(F("  maks. prad sterownika: "));
        Serial.print(infoData[15]);
        Serial.println(F(" A"));
    }

    Serial.print(F("  parametry podstawowe: "));
    Serial.println(haveBasic ? F("OK") : F("brak odpowiedzi / zly format"));
    if (haveBasic) {
        Serial.print(F("    limit napiecia: "));
        Serial.print(basicData[0]);
        Serial.println(F(" V"));
        Serial.print(F("    limit pradu: "));
        Serial.print(basicData[1]);
        Serial.println(F(" A"));
        Serial.print(F("    kolo: "));
        Serial.print(basicData[22] / 2.0f, 1);
        Serial.println(F(" cala"));
        Serial.println(F("    profile wspomagania [poziom: prad%, predkosc%]:"));
        for (uint8_t level = 0; level < 10; ++level) {
            Serial.printf("      %u: %u%%, %u%%\n", level,
                          basicData[2 + level], basicData[12 + level]);
        }
        Serial.print(F("    dane surowe: "));
        printHex(basicData, BASIC_DATA_LEN);
    }

    Serial.print(F("  parametry PAS: "));
    Serial.println(havePedal ? F("OK") : F("brak odpowiedzi / zly format"));
    if (havePedal) {
        Serial.print(F("    dane surowe: "));
        printHex(pedalData, PEDAL_DATA_LEN);
    }
    Serial.print(F("  parametry manetki: "));
    Serial.println(haveThrottle ? F("OK") : F("brak odpowiedzi / zly format"));
    if (haveThrottle) {
        Serial.print(F("    dane surowe: "));
        printHex(throttleData, THROTTLE_DATA_LEN);
    }
    return haveBasic;
}

void queueBasicWrite(const char *description, const uint8_t *newData) {
    memcpy(pendingBasic, newData, BASIC_DATA_LEN);
    pendingBasicWrite = true;
    Serial.print(F("Do zapisu: "));
    Serial.println(description);
    Serial.println(F("Sprawdz wartosc; wpisz 'confirm' aby zapisac albo 'cancel'."));
}

void setWheel(float inches) {
    if (!haveBasic) {
        Serial.println(F("Najpierw wpisz 'read'."));
        return;
    }
    const float halfInches = inches * 2.0f;
    const int encoded = static_cast<int>(roundf(halfInches));
    if (inches < 1.0f || inches > 50.0f ||
        fabsf(halfInches - encoded) > 0.01f) {
        Serial.println(F("Podaj srednice 1-50 cali, z krokiem 0.5."));
        return;
    }
    uint8_t updated[BASIC_DATA_LEN];
    memcpy(updated, basicData, BASIC_DATA_LEN);
    updated[22] = static_cast<uint8_t>(encoded);
    queueBasicWrite("srednica kola", updated);
}

void setCurrentLimit(int amps) {
    if (!haveBasic || !haveInfo) {
        Serial.println(F("Najpierw wpisz 'read' i sprawdz dane sterownika."));
        return;
    }
    const int hardwareMaximum = infoData[15];
    if (amps < 1 || amps > hardwareMaximum) {
        Serial.printf("Dozwolony zakres w tym firmware: 1-%d A (limit sterownika).\n",
                      hardwareMaximum);
        return;
    }
    uint8_t updated[BASIC_DATA_LEN];
    memcpy(updated, basicData, BASIC_DATA_LEN);
    updated[1] = static_cast<uint8_t>(amps);
    queueBasicWrite("glowny limit pradu", updated);
}

void setAssistProfile(int level, int currentPercent, int speedPercent) {
    if (!haveBasic) {
        Serial.println(F("Najpierw wpisz 'read'."));
        return;
    }
    if (level < 0 || level > 9 ||
        currentPercent < 0 || currentPercent > 100 ||
        speedPercent < 0 || speedPercent > 100) {
        Serial.println(F("Uzycie: set-assist <poziom 0-9> <prad 0-100> <predkosc 0-100>."));
        return;
    }
    if (level == 0 && currentPercent != 0) {
        Serial.println(F("Dla poziomu 0 firmware wymaga pradu 0%."));
        return;
    }
    uint8_t updated[BASIC_DATA_LEN];
    memcpy(updated, basicData, BASIC_DATA_LEN);
    updated[2 + level] = static_cast<uint8_t>(currentPercent);
    updated[12 + level] = static_cast<uint8_t>(speedPercent);
    queueBasicWrite("profil wspomagania", updated);
}

bool writeBasicParameters() {
    uint8_t frame[2 + 1 + BASIC_DATA_LEN + 1];
    frame[0] = 0x16;
    frame[1] = 0x52;
    frame[2] = BASIC_DATA_LEN;
    memcpy(frame + 3, pendingBasic, BASIC_DATA_LEN);

    uint8_t checksum = static_cast<uint8_t>(frame[1] + frame[2]);
    for (size_t i = 0; i < BASIC_DATA_LEN; ++i) {
        checksum = static_cast<uint8_t>(checksum + pendingBasic[i]);
    }
    frame[sizeof(frame) - 1] = checksum;

    discardPendingInput();
    MotorSerial.write(frame, sizeof(frame));
    MotorSerial.flush();

    uint8_t result = 0;
    if (!readWriteAck(0x52, result, 3000)) {
        Serial.println(F("Brak poprawnego potwierdzenia zapisu."));
        return false;
    }
    if (result < BASIC_DATA_LEN) {
        Serial.printf("Sterownik odrzucil parametr o indeksie %u.\n", result);
        return false;
    }
    Serial.println(F("Sterownik potwierdzil zapis. Wpisz 'read' aby sprawdzic."));
    return true;
}

void printHelp() {
    Serial.println(F("Komendy:"));
    Serial.println(F("  read"));
    Serial.println(F("  set-wheel <cale, krok 0.5>"));
    Serial.println(F("  set-current <ampery, nie wiecej niz limit sterownika>"));
    Serial.println(F("  set-assist <poziom 0-9> <prad%> <predkosc%>"));
    Serial.println(F("  confirm"));
    Serial.println(F("  cancel"));
    Serial.println(F("  help"));
}

void handleCommand(String line) {
    line.trim();
    if (line.length() == 0) {
        return;
    }
    if (line == "read") {
        pendingBasicWrite = false;
        readMotor();
        return;
    }
    if (line == "help") {
        printHelp();
        return;
    }
    if (line == "cancel") {
        pendingBasicWrite = false;
        Serial.println(F("Oczekujacy zapis anulowany."));
        return;
    }
    if (line == "confirm") {
        if (!pendingBasicWrite) {
            Serial.println(F("Brak oczekujacej zmiany."));
            return;
        }
        const bool success = writeBasicParameters();
        pendingBasicWrite = false;
        if (success) {
            memcpy(basicData, pendingBasic, BASIC_DATA_LEN);
            haveBasic = true;
        }
        return;
    }

    float inches = 0.0f;
    int amps = 0;
    int level = 0;
    int currentPercent = 0;
    int speedPercent = 0;
    if (sscanf(line.c_str(), "set-wheel %f", &inches) == 1) {
        setWheel(inches);
    } else if (sscanf(line.c_str(), "set-current %d", &amps) == 1) {
        setCurrentLimit(amps);
    } else if (sscanf(line.c_str(), "set-assist %d %d %d",
                      &level, &currentPercent, &speedPercent) == 3) {
        setAssistProfile(level, currentPercent, speedPercent);
    } else {
        Serial.println(F("Nieznana komenda. Wpisz 'help'."));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    MotorSerial.begin(MOTOR_BAUD, SERIAL_8N1, MOTOR_RX_PIN, MOTOR_TX_PIN);
    Serial.println(F("\nBafang BBS UART ESP32-S3"));
    Serial.println(F("Tryb bezpieczny: brak automatycznych zapisow."));
    Serial.println(F("Wpisz 'help' aby zobaczyc komende."));
}

void loop() {
    if (Serial.available() > 0) {
        String line = Serial.readStringUntil('\n');
        handleCommand(line);
    }
}

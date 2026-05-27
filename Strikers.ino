

//
// Created by Raghavasimhan Sankaranarayanan on 03/30/22.
//

#include "src/strikerController.h"
#include "src/logger.h"

StrikerController* pController = nullptr;

String inputString = "";        // To hold incoming serial message
bool stringComplete = false;    // Setting this flag will start processing of received message

void setup() {
    Serial.begin(115200);
    delay(5000);
    Serial.println("RAW A: setup begin"); Serial.flush();

    LOG_LOG("Initializing Shimon's Strikers...");
    inputString.reserve(10);

    Serial.println("RAW B: about to createInstance"); Serial.flush();
    pController = StrikerController::createInstance();
    Serial.println("RAW C: createInstance returned"); Serial.flush();

    Serial.println("RAW D: about to init"); Serial.flush();
    int err = pController->init(MotorSpec::EC45_SLIDER, EC45);
    Serial.print("RAW E: init returned "); Serial.println(err); Serial.flush();
    if (err != 0) {
        LOG_ERROR("Controller Init failed");
        return;
    }

    LOG_LOG("Successfully Initialized! Controller Starting...");
    Serial.println("RAW F: about to start"); Serial.flush();
    pController->start();
    Serial.println("RAW G: start returned"); Serial.flush();
    delay(75);
    LOG_LOG("Listening for commands...");
}

void loop() {
    if (stringComplete) {
        // LOG_LOG("%s", inputString);
        uint8_t idCode;
        uint8_t midiVelocity;
        uint8_t chPressure;
        char cMode;
        Error_t err = parseCommand(inputString, cMode, idCode, midiVelocity, chPressure);
        inputString = "";
        stringComplete = false;

        if (err == kNoError) {
            if (cMode == 'h') {
                LOG_LOG("Homing sliders...");
                pController->homeSliders();
            } else {
                LOG_LOG("mode %c, idCode: %i, velocity: %i, pressure: %i", cMode, idCode, midiVelocity, chPressure);
                pController->executeCommand(idCode, cMode, midiVelocity, chPressure);
            }
        }
    }
}

void serialEvent() {
    while (Serial.available()) {
        char inChar = (char) Serial.read();
        inputString += inChar;
        if (inChar == '\n') {
            stringComplete = true;
        }
    }
}

// Format example to strike using motor 1 with velocity 80: s<SCH>P ... explanation s -> normal strike, <SCH> -> ascii of 0b00000001, P -> ascii of 80
// Pressure is another parameter to map when using choreo
// To stop tremolo, send mode t with velocity 0
Error_t parseCommand(const String& cmd, char& mode, uint8_t& idCode, uint8_t& midiVelocity, uint8_t& channelPressure) {
    if (cmd.length() < 4) return kCorruptedDataError;

    mode = cmd[0];
    idCode = cmd[1];
    midiVelocity = cmd[2];
    if (cmd.length() == 5) {
        channelPressure = cmd[3];
    }

    return kNoError;
}

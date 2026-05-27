//
// Created by Raghavasimhan Sankaranarayanan on 03/30/22.
//

#ifndef STRIKERCONTROLLER_H
#define STRIKERCONTROLLER_H

#include "def.h"
#include "striker.h"
#include "slider.h"
#include <HardwareTimer.h>
#include <ArduinoQueue.h>

class StrikerController {
public:
    static StrikerController* createInstance() {
        static StrikerController instance;   // lives in BSS (~200 KB); avoids the tiny Arduino heap
        pInstance = &instance;
        return pInstance;
    }

    static void destroyInstance() {
        // No-op: the singleton is a static local in createInstance(), not heap-allocated.
        pInstance = nullptr;
    }
    Error_t initMotors(MotorSpec sliderSpec, MotorSpec strikerSpec) {
        //if (m_simulatorMode) return kNoError;

        Serial.println("RAW initMotors: enter"); Serial.flush();

        // Initialize all motors
        // for (int i = 1; i <= NUM_SLIDERS; ++i) m_slider[i].init(i, sliderSpec);   // TEMP: slider init disabled while slider EPOS4s go CAN-passive
        for (int i = NUM_SLIDERS + 1; i <= NUM_MOTORS; ++i) {
            Serial.print("RAW initMotors: about to init striker "); Serial.println(i); Serial.flush();
            m_striker[i].init(i, strikerSpec);
            Serial.print("RAW initMotors: returned from striker "); Serial.println(i); Serial.flush();
        }

        LOG_LOG("Starting Striker Homing...");

        // Sliders are NOT homed automatically. Send a serial homeSliders command
        // to drive them into their left limit.
//        for (int i = NUM_SLIDERS + 1; i <= NUM_MOTORS; ++i) {
//            m_striker[i].home();
//        }

        // Wait for strikers to finish homing
        checkHomingInRange(NUM_SLIDERS + 1, NUM_MOTORS);
        LOG_LOG("Striker Homing Complete. Sliders awaiting serial home command.");
        return kNoError;
    }

    void homeSliders() {
        LOG_LOG("Homing sliders...");
        for (int i = 1; i <= NUM_SLIDERS; ++i) {
            m_slider[i].home(0);   // Set 0 at left limit
        }
        checkHomingInRange(1, NUM_SLIDERS);
        LOG_LOG("Slider homing complete.");
    }


    Error_t init(MotorSpec spec1, MotorSpec spec2, bool bInitCAN = true) {
        int err = 0;
        Serial.println("RAW init: enter"); Serial.flush();

        if (bInitCAN) {
            Serial.println("RAW init: about to CanBus.begin"); Serial.flush();
            if (!CanBus.begin(CAN_BAUD_1000K, CAN_STD_FORMAT)) {
                LOG_ERROR("CAN open failed");
                return kFileOpenError;
            }
            Serial.println("RAW init: CanBus.begin OK"); Serial.flush();

            CanBus.attachRxInterrupt(canRxHandle);
            Serial.println("RAW init: attachRxInterrupt OK"); Serial.flush();
        }

        RPDOTimer.setPeriod(PDO_RATE * 1000);
        RPDOTimer.attachInterrupt(RPDOTimerIRQHandler);
        Serial.println("RAW init: RPDOTimer configured, calling initMotors"); Serial.flush();

        // faultClearTimer.setPeriod(CLEAR_FAULT_TIMER_INTERVAL * 1000);
        // faultClearTimer.attachInterrupt(clearFaultTimerIRQHandler);

        return initMotors(spec1, spec2);
    }

    Error_t initStrikers(MotorSpec spec) {
        m_motorSpec = spec;
        Error_t err = kNoError;
        for (int i = 1; i < NUM_STRIKERS + 1; ++i) {
            err = m_striker[i].init(i, spec);
            if (err != kNoError) {
                LOG_ERROR("Cannot initialize striker with id %i. Error: %i", i, err);
            }
        }

        return kNoError;
    }

    Error_t resetStrikers() {
        enablePDO(false);
        for (int i = 1; i < NUM_STRIKERS + 1; ++i) {
            m_striker[i].reset();
        }
    }

    void reset(bool bTerminateCAN = true) {
        m_bPlaying = false;
        RPDOTimer.stop();
        // faultClearTimer.stop();
        auto err = resetStrikers();
        if (err != kNoError) {
            LOG_ERROR("Cannot reset strikers");
        }
        if (bTerminateCAN)
            CanBus.end();
    }



    Striker::Command getStrikerMode(char mode) {
        switch (mode) {
        case 's':
            return Striker::Command::Normal;
        case 't':
            return Striker::Command::Tremolo;
        case 'r':
            return Striker::Command::Restart;
        case 'q':
            return Striker::Command::Quit;
        case 'c':
            return Striker::Command::Choreo;
        default:
            LOG_ERROR("unknown command : %i", mode);
            return Striker::Command::Normal;
        }
    }

    uint8_t prepare(uint8_t idCode, char mode, uint8_t midiVelocity, uint8_t channelPressure) {
        return prepare(idCode, getStrikerMode(mode), midiVelocity, channelPressure);
    }

    Error_t restart() {
        auto spec = m_motorSpec;
        reset(false);
        Error_t err = init(MotorSpec::EC45_SLIDER, EC45);
        if (err != kNoError) {
            LOG_ERROR("Cannot init controller");
            return err;
        }

        start();

        return kNoError;
    }

    uint8_t prepare(uint8_t idCode, Striker::Command mode, uint8_t midiVelocity, uint8_t channelPressure) {
        uint8_t uiStrike = 0;

        switch (mode) {
        case Striker::Command::Restart:
            restart();
            break;

        case Striker::Command::Quit:
            for (int i = 1; i < NUM_STRIKERS + 1; ++i) {
                m_striker[i].shutdown();
            }
            break;

        default:
            for (int i = NUM_SLIDERS; i < NUM_MOTORS + 1; ++i) {
                if (idCode & (1 << (i - 1))) {
                    bool bStrike = m_striker[i].prepare(mode, midiVelocity, channelPressure);
                    uiStrike += bStrike << (i - 1);
                }
            }
        }

        return uiStrike;
    }

    void executeCommand(uint8_t idCode, char mode, uint8_t midiVelocity, uint8_t channelPressure) {
        uint8_t uiStrike = prepare(idCode, mode, midiVelocity, channelPressure);
        strike(uiStrike);
    }
    void executeSliderMove(uint8_t id, int position, int duration) {
        if (id >= 1 && id <= NUM_SLIDERS) m_slider[id].prepareMove(position, duration);
    }
    void executeStrikerHit(uint8_t id, uint8_t velocity) {
        if (id > NUM_SLIDERS && id <= NUM_MOTORS) {
            if (m_striker[id].prepare(Striker::Command::Normal, velocity, 0)) {
                m_striker[id].strike();
            }
        }
    }

    void executeStrikerTremolo(uint8_t id, uint8_t velocity, int repeats) {
        if (id > NUM_SLIDERS && id <= NUM_MOTORS) {
            if (m_striker[id].prepare(Striker::Command::Tremolo, velocity, 0)) {
                m_striker[id].strike();
            }
        }
    }


    void start() {
        Error_t err = enablePDO();
        if (err != kNoError) {
            LOG_ERROR("cannot enable PDO");
            return;
        }

        err = enableStrikers();
        if (err != kNoError) {
            LOG_ERROR("cannot enable Strikers");
            return;
        }

        m_bPlaying = true;
        RPDOTimer.start();
        // faultClearTimer.start();
    }

    void stop() {
        Error_t err;
        err = enablePDO(false);
        if (err != kNoError) {
            LOG_ERROR("cannot disable PDO");
            return;
        }

        err = enableStrikers(false);
        if (err != kNoError) {
            LOG_ERROR("cannot disable Strikers");
            return;
        }

        m_bPlaying = false;
        RPDOTimer.stop();
        // faultClearTimer.stop();
    }

    Error_t enablePDO(bool bEnable = true) {
        // Sliders: skipped while slider init is disabled (would hang on uninitialized Epos4 with timeout=0)
        // for (int i = 1; i <= NUM_SLIDERS; ++i) m_slider[i].enablePDO(bEnable);
        for (int i = NUM_SLIDERS + 1; i <= NUM_MOTORS; ++i) {
            Error_t e = m_striker[i].enablePDO(bEnable);
            if (e != kNoError) LOG_ERROR("enablePDO striker %i failed: %i", i, e);
        }
        return kNoError;
    }

    Error_t enableStrikers(bool bEnable = true) {
        // Sliders: skipped while slider init is disabled
        // for (int i = 1; i <= NUM_SLIDERS; ++i) m_slider[i].enable(bEnable);
        for (int i = NUM_SLIDERS + 1; i <= NUM_MOTORS; ++i) {
            Error_t e = m_striker[i].enable(bEnable);
            if (e != kNoError) LOG_ERROR("enable striker %i failed: %i", i, e);
        }
        return kNoError;
    }

    int strike(uint8_t idCode) {
        for (int i = NUM_SLIDERS; i < NUM_MOTORS + 1; ++i) {
            if (idCode & (1 << (i - 1))) {
                // LOG_LOG("(idcode: %h) Striking: %i", idCode, i);
                m_striker[i].strike();
            }
        }
    }

private:
    Striker m_striker[NUM_MOTORS + 1]; // 0 is dummy
    Slider m_slider[NUM_SLIDERS + 1];

    static StrikerController* pInstance;
    volatile bool m_bPlaying = false;
    MotorSpec m_motorSpec = MotorSpec::EC60;

    HardwareTimer RPDOTimer;//, faultClearTimer;

    StrikerController(): RPDOTimer(TIMER_CH1) {}
    // , faultClearTimer(TIMER_CH3) {}

    ~StrikerController() {
        reset();
        destroyInstance();
    }

    static void canRxHandle(can_message_t* arg) {
        uint8_t nodeID = 0;

        // SDO Check (0x580 range)
        if ((arg->id & 0x780) == 0x580) {
            nodeID = arg->id - 0x580;
            if (nodeID >= 1 && nodeID <= NUM_SLIDERS) pInstance->m_slider[nodeID].setRxMsg(*arg);
            else if (nodeID > NUM_SLIDERS && nodeID <= NUM_MOTORS) pInstance->m_striker[nodeID].setRxMsg(*arg);
        }
        // PDO Check (0x380 range - TPDO3)
        else if ((arg->id & 0x780) == 0x380) {
            nodeID = arg->id - 0x380;
            if (nodeID > NUM_SLIDERS && nodeID <= NUM_MOTORS) {
                pInstance->m_striker[nodeID].PDO_processMsg(*arg);
            }
        }
    }

    static void RPDOTimerIRQHandler() {
        if (pInstance == nullptr || !pInstance->m_bPlaying) return;
        for (int i = 1; i <= NUM_SLIDERS; ++i) pInstance->m_slider[i].update();
        for (int i = NUM_SLIDERS + 1; i <= NUM_MOTORS; ++i) pInstance->m_striker[i].update();
    }

    // static void clearFaultTimerIRQHandler() {
    //     for (int i = 1; i < NUM_STRIKERS + 1; ++i) {
    //         pInstance->m_striker[i].checkAndRecover();
    //     }
    // }

    int checkHomingInRange(uint8_t start, uint8_t end) {
        ArduinoQueue<uint8_t> q;
        for (uint8_t i = start; i <= end; ++i) q.enqueue(i);
        while (!q.isEmpty()) {
            uint8_t node = q.getHead();
            q.dequeue();

            bool isHoming = (node <= NUM_SLIDERS) ? m_slider[node].homingStatus() : m_striker[node].homingStatus();

            if (isHoming) {
                q.enqueue(node);
            }
            delay(20);
        }
        return 0;
    }
};

StrikerController* StrikerController::pInstance = nullptr;
#endif // STRIKERCONTROLLER_H

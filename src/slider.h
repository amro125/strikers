#ifndef SLIDER_H
#define SLIDER_H

#include "def.h"
#include "epos4/epos4.h"
#include "util.h"
#include "ErrorDef.h"

class Slider {
public:
    enum class Mode { Idle, Homing, Moving, Fault };

    ~Slider() { reset(); }

    Error_t init(int id, MotorSpec spec) {
        m_id = id;
        // Using ENCODER_DIR from def.h
        int err = epos.init(id, spec, 1, 2000);
        if (err != 0) return kSetValueError;

        m_mode = Mode::Idle;
        m_commandedTarget = 0;
        m_iCurrentIdx = MAX_TRAJ_POINTS;
        m_bInitialized = true;
        return kNoError;
    }

    void reset() {
        epos.reset();
        m_mode = Mode::Idle;
        m_iCurrentIdx = MAX_TRAJ_POINTS;
        m_bInitialized = false;
    }

    // Pass the coordinate you want the motor to have when it hits the limit
    void home(int32_t homeTicks) {
        if (!m_bInitialized) return;
        m_mode = Mode::Homing;
        m_commandedTarget = (float)homeTicks;

        // 1. Set OpMode to Homing
        epos.setOpMode(Homing);
        epos.SetHomePosition(homeTicks);
        epos.setHomingMethod(HomingMethod::CurrentThresholdPositive);

        epos.setEnable(true);
        epos.startHoming();
    }

    bool homingStatus() {
        if (m_mode != Mode::Homing) return false;

        HomingStatus status = epos.getHomingStatus();
        if (status == Completed) {
            m_mode = Mode::Idle;
            return false;
        }
        return (status == InProgress);
    }

    void prepareMove(int32_t targetTicks, int duration) {
        if (!m_bInitialized) return;
        if (duration >= MAX_TRAJ_POINTS) duration = MAX_TRAJ_POINTS - 1;
        if (duration < 5) duration = 5;

        if (m_mode == Mode::Moving) epos.PDO_quickStop();

        float q0 = m_commandedTarget;
        float qf = (float)targetTicks;
        Util::interpWithBlend(q0, qf, duration, 0.1f, m_afTraj);

        m_iEndIdx = duration - 1;
        m_iCurrentIdx = 0;
        m_mode = Mode::Moving;
        m_commandedTarget = qf;
    }

    void update() {
        if (!m_bInitialized) return;
        if (!epos.isDeviceReady()) { m_mode = Mode::Fault; return; }
        // During Hardware homing, we do not send PDO positions
        if (m_mode == Mode::Homing) return;


        float target;
        if (m_mode == Mode::Moving) {
            target = m_afTraj[m_iCurrentIdx];
            m_iCurrentIdx++;
            if (m_iCurrentIdx > m_iEndIdx) {
                m_mode = Mode::Idle;
                m_iCurrentIdx = MAX_TRAJ_POINTS;
            }
        } else {
            // When Idle, we command the current commandedTarget.
            // Because we set this in startHome(), it will match the limit coordinate.
            target = m_commandedTarget;
        }

        epos.PDO_setPosition((int32_t)target);
    }

    float getCommandedTarget() { return m_commandedTarget; }
    void enable(bool b) { epos.setEnable(b); }
    void enablePDO(bool b) { epos.setOpMode(CyclicSyncPosition); epos.setNMTState(b ? Operational : PreOperational); }
    void setRxMsg(can_message_t& msg) { epos.setRxMsg(msg); }

private:
    Epos4 epos;
    int m_id;
    bool m_bInitialized = false;
    Mode m_mode = Mode::Idle;
    float m_commandedTarget = 0;
    int m_iCurrentIdx, m_iEndIdx;
    float m_afTraj[MAX_TRAJ_POINTS];
};

#endif
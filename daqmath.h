#ifndef DAQMATH_H
#define DAQMATH_H

#include <QString>
#include <QtGlobal>
#include <algorithm>
#include <cmath>

// Pure helpers behind the DAQ stream handling of XcpPanel (display throttle,
// MF4 time base from the board tick, lost/duplicated sample detection), so
// daq_selfcheck can test them without sockets or widgets.

// Display throttle: true when at least spacingMs have passed since lastMs.
// lastMs < 0 = never shown yet; nowMs < lastMs = the time base restarted (new
// connect), show at once. Logging does not use this: every sample is logged.
inline bool daqDue(qint64 lastMs, qint64 nowMs, qint64 spacingMs)
{
    return lastMs < 0 || nowMs < lastMs || nowMs - lastMs >= spacingMs;
}

// Step between two uint32 board ticks [ms], robust against the wrap at 2^32.
// Returns false when the tick went backwards (board reset, not a wrap): a
// step of 2^31 or more is read as negative.
inline bool daqTickStep(quint32 prev, quint32 cur, quint32 *step)
{
    const quint32 d = cur - prev;       // modulo 2^32
    *step = d;
    return d < 0x80000000u;
}

// Lost / duplicated sample detector on consecutive NavTickMs values. The
// nominal step is learned from the stream (median of the first LEARN positive
// steps: 10 ms on fw >= 1.19.36, 100 ms before), nothing is hard-coded. Until
// it is learned nothing is judged. Step > 1.5 x nominal = gap (the missing
// samples are round(step / nominal) - 1), step 0 = duplicate. A scheduler
// jitter of +-1 ms stays far inside the tolerance (nominal 10: up to 15 ms).
class DaqGapDetector
{
public:
    enum class Kind { None, Gap, Duplicate, Restart };
    struct Result {
        Kind    kind    = Kind::None;
        quint32 step    = 0;
        int     missing = 0;            // Gap only
    };
    static constexpr int LEARN = 5;

    void reset()                        // new DAQ session: forget the tick and the nominal step
    {
        m_have = false;
        m_nLearn = 0;
        m_nominal = 0;
        resetCounts();
    }
    void resetCounts() { m_gaps = m_missing = m_dups = 0; }

    Result feed(quint32 tick)
    {
        Result r;
        if (!m_have) {
            m_have = true;
            m_last = tick;
            return r;
        }
        quint32 step = 0;
        const bool fwd = daqTickStep(m_last, tick, &step);
        m_last = tick;
        r.step = step;
        if (!fwd) {                     // board reset: start learning again
            r.kind = Kind::Restart;
            m_nLearn = 0;
            m_nominal = 0;
            return r;
        }
        if (step == 0) {
            r.kind = Kind::Duplicate;
            ++m_dups;
            return r;
        }
        if (m_nominal == 0) {           // still learning
            m_learn[m_nLearn++] = step;
            if (m_nLearn == LEARN) {
                std::sort(m_learn, m_learn + LEARN);
                m_nominal = m_learn[LEARN / 2];
            }
            return r;
        }
        if (double(step) > 1.5 * double(m_nominal)) {
            r.kind    = Kind::Gap;
            r.missing = std::max(1, int(std::lround(double(step) / double(m_nominal))) - 1);
            ++m_gaps;
            m_missing += r.missing;
        }
        return r;
    }

    quint32 nominal() const { return m_nominal; }   // 0 = not learned yet
    int     gaps()    const { return m_gaps; }
    int     missing() const { return m_missing; }
    int     dups()    const { return m_dups; }

private:
    bool    m_have = false;
    quint32 m_last = 0;
    quint32 m_learn[LEARN] = {};
    int     m_nLearn = 0;
    quint32 m_nominal = 0;
    int     m_gaps = 0, m_missing = 0, m_dups = 0;
};

// Master time of a log row [s], derived from the board tick (NavTickMs) when it
// is available and advancing, else from the PC receive time. Until the tick
// has advanced for the first time the PC receive time is used (the first row is
// 0 either way, so a 10 / 100 Hz stream is consistent from row two on). From
// then on the time is first tick .. current tick, wrap-safe, and a duplicate
// keeps its time. If the tick stops for more than STALL_MS the time follows
// the PC clock from there (never going backwards), so a frozen tick does not
// freeze the file. A tick that goes backwards (board reset) keeps the time.
class DaqLogClock
{
public:
    static constexpr qint64 STALL_MS = 1000;

    void reset() { *this = DaqLogClock(); }
    bool tickMode() const { return m_tickMode; }

    // rxMs = PC receive time [ms] (any monotonic base), tick valid only if haveTick.
    double feed(bool haveTick, quint32 tick, qint64 rxMs)
    {
        if (!m_started) {
            m_started = true;
            m_rx0 = rxMs;
            m_tAdvRx = rxMs;
            if (haveTick) {
                m_haveTick = true;
                m_lastTick = tick;
            }
            return m_t = 0.0;
        }
        bool advanced = false;
        if (haveTick) {
            if (!m_haveTick) {
                m_haveTick = true;
                m_lastTick = tick;
            } else {
                quint32 step = 0;
                const bool fwd = daqTickStep(m_lastTick, tick, &step);
                m_lastTick = tick;
                if (fwd && step > 0) {
                    advanced = true;
                    m_tickMode = true;
                    m_tickMs += step;
                    m_tAdvRx = rxMs;
                    m_tAdv = double(m_tickMs) / 1000.0;
                    m_t = std::max(m_t, m_tAdv);
                }
            }
        }
        if (!m_tickMode) {
            m_t = double(rxMs - m_rx0) / 1000.0;
        } else if (!advanced && rxMs - m_tAdvRx > STALL_MS) {
            m_t = std::max(m_t, m_tAdv + double(rxMs - m_tAdvRx) / 1000.0);
        }
        return m_t;
    }

private:
    bool    m_started = false, m_haveTick = false, m_tickMode = false;
    quint32 m_lastTick = 0;
    quint64 m_tickMs = 0;           // accumulated tick steps since the first sample
    qint64  m_rx0 = 0, m_tAdvRx = 0;
    double  m_t = 0.0, m_tAdv = 0.0;
};

#endif // DAQMATH_H

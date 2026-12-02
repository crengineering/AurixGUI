#ifndef CTRLMATH_H
#define CTRLMATH_H

#include <QByteArray>
#include <QMap>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cstring>
#include "a2lmodel.h"

// Pure helpers behind the flight-controller panel of the Attitude tab (no
// sockets, no widgets), so ctrl_selfcheck can test them. Everything that
// depends on the firmware layout is derived BY NAME from the A2L
// characteristic list; only the semantics documented in the A2L descriptions
// (status bits, yaw "-1 = keep heading", ARMED = EscMotorState 2) are encoded.

inline bool ctrlIsChar(const QString &name)
{
    return name.startsWith(QLatin1String("CAL_ctrl"));
}

// Measurements that are forced into every MF4 log with the controller's own: every Ctrl*
// signal, plus the three the height error needs (NavPosDown, NavVelDown, NavVerticalOk) so it
// is reconstructible from any recording (CtrlAltSpDown is a Ctrl* signal).
inline bool logAlwaysSignal(const QString &name)
{
    return name.startsWith(QLatin1String("Ctrl")) || name == QLatin1String("NavPosDown")
        || name == QLatin1String("NavVelDown") || name == QLatin1String("NavVerticalOk");
}

// One SHORT_UPLOAD window: [lo, lo+len).
struct CtrlWindow {
    quint32 lo  = 0;
    int     len = 0;
};

// The window length of the CAL_ctrl* read-back. Deliberately different from the
// 60 B Calibration-tab chunk, the 56 B logging poll and the CAL_motor* window,
// so a reply is told from the others by (address, length).
constexpr int kCtrlWindowMax = 52;

// Greedy split of a set of characteristics (sorted by address) into windows of
// at most maxLen bytes that never cut a characteristic in two. Gaps between
// characteristics are read along (a window is contiguous).
inline QVector<CtrlWindow> ctrlSplitWindows(QVector<A2lChar> chars, int maxLen)
{
    QVector<CtrlWindow> out;
    std::sort(chars.begin(), chars.end(),
              [](const A2lChar &a, const A2lChar &b) { return a.addr < b.addr; });
    quint32 lo = 0, hi = 0;
    bool open = false;
    for (const A2lChar &c : chars) {
        const quint32 end = c.addr + quint32(a2lTypeSize(c.type));
        if (open && end - lo > quint32(maxLen)) {
            out.append({lo, int(hi - lo)});
            open = false;
        }
        if (!open) {
            lo = c.addr;
            hi = end;
            open = true;
        } else {
            hi = std::max(hi, end);
        }
    }
    if (open)
        out.append({lo, int(hi - lo)});
    return out;
}

// Windows covering every CAL_ctrl* characteristic.
inline QVector<CtrlWindow> ctrlReadWindows(const QVector<A2lChar> &chars)
{
    QVector<A2lChar> sel;
    for (const A2lChar &c : chars)
        if (ctrlIsChar(c.name))
            sel.append(c);
    return ctrlSplitWindows(sel, kCtrlWindowMax);
}

// Calibration-tab read plan: per 0x100 block one chunk list of <= maxLen
// bytes (the cal block grew from 84 to 148 bytes, so one SHORT_UPLOAD of 63 B
// no longer covers it). Same result as the loop it replaced in readCalibration().
inline QVector<CtrlWindow> calReadChunks(const QVector<A2lChar> &chars, int maxLen = 60)
{
    QVector<CtrlWindow> out;
    QVector<quint32> bases;
    for (const A2lChar &c : chars) {
        const quint32 b = c.addr & 0xFFFFFF00u;
        if (!bases.contains(b))
            bases.append(b);
    }
    std::sort(bases.begin(), bases.end());
    for (quint32 base : bases) {
        quint32 lo = 0xFFFFFFFFu, hi = 0;
        for (const A2lChar &c : chars) {
            if ((c.addr & 0xFFFFFF00u) != base)
                continue;
            lo = std::min(lo, c.addr);
            hi = std::max(hi, c.addr + quint32(a2lTypeSize(c.type)));
        }
        for (quint32 a = lo; a < hi; a += quint32(maxLen))
            out.append({a, int(std::min<quint32>(quint32(maxLen), hi - a))});
    }
    return out;
}

inline double ctrlDecodeChar(const A2lChar &c, const uchar *p)
{
    switch (c.type) {
    case A2lType::Float32: { float f; std::memcpy(&f, p, 4); return double(f); }
    case A2lType::Uint32:  return double(qFromLittleEndian<quint32>(p));
    case A2lType::Sint32:  return double(qFromLittleEndian<qint32>(p));
    case A2lType::Uint16:  return double(qFromLittleEndian<quint16>(p));
    case A2lType::Uint8:   return double(*p);
    }
    return qQNaN();
}

// Parse a reply: accepted only if (address, length) equals one of the windows
// exactly (a partial reply is rejected); every CAL_ctrl* char inside is decoded
// by its A2L offset and type.
inline QMap<QString, double> ctrlParseRead(const QVector<A2lChar> &chars,
                                           const QVector<CtrlWindow> &windows,
                                           quint32 address, const QByteArray &data)
{
    QMap<QString, double> values;
    bool known = false;
    for (const CtrlWindow &w : windows)
        if (w.lo == address && w.len == data.size())
            known = true;
    if (!known)
        return values;
    for (const A2lChar &c : chars) {
        if (!ctrlIsChar(c.name) || c.addr < address)
            continue;
        const int off = int(c.addr - address);
        if (off + a2lTypeSize(c.type) > data.size())
            continue;
        values.insert(c.name, ctrlDecodeChar(c, reinterpret_cast<const uchar *>(data.constData()) + off));
    }
    return values;
}

// ---- semantics -----------------------------------------------------------

constexpr int kCtrlArmedState = 2;          // EscMotorState: 0 disarmed, 1 init, 2 armed, 3 failsafe

// CtrlStatus bits (A2L description).
constexpr quint32 kCtrlStDriving = 1u;
constexpr quint32 kCtrlStNavInvalid = 2u;
constexpr quint32 kCtrlStTilt = 4u;
constexpr quint32 kCtrlStCoreSilent = 8u;   // no controller output for 50 ms (fw >= 1.19.35; 5 ms before)
// Height hold (fw >= 1.19.38): height estimate invalid, thrust frozen. Information, NOT a
// fault bit: it is not part of the trip reasons and never turns the status line red.
constexpr quint32 kCtrlStHeightInvalid = 16u;
// Also information (fw >= 1.19.38): value 32 = a height-hold request was REFUSED (the firmware cleared
// CAL_ctrlAltMode itself and keeps this visible for about 300 ms; nothing engages later by itself),
// value 64 = height hold engaged (active). What is in force is decided by value 64, never by the mode word.
constexpr quint32 kCtrlStHeightRefused = 32u;
constexpr quint32 kCtrlStHeightEngaged = 64u;
constexpr quint32 kCtrlStInfoMask = kCtrlStDriving | kCtrlStHeightInvalid | kCtrlStHeightRefused | kCtrlStHeightEngaged;

inline QString ctrlStatusText(quint32 s)
{
    QStringList parts;
    if (s & kCtrlStDriving)    parts << QStringLiteral("driving");
    if (s & kCtrlStNavInvalid) parts << QStringLiteral("navigation estimate invalid");
    if (s & kCtrlStTilt)       parts << QStringLiteral("tilt limit exceeded");
    if (s & kCtrlStCoreSilent) parts << QStringLiteral("flight core silent");
    if (s & kCtrlStHeightInvalid) parts << QStringLiteral("height estimate invalid, thrust frozen");
    if (s & kCtrlStHeightRefused)  parts << QStringLiteral("height hold request refused");
    if (s & kCtrlStHeightEngaged)  parts << QStringLiteral("height hold engaged");
    const quint32 other = s & ~(kCtrlStInfoMask | kCtrlStNavInvalid | kCtrlStTilt | kCtrlStCoreSilent);
    if (other)
        parts << QStringLiteral("unknown bits 0x%1").arg(other, 0, 16);
    return parts.isEmpty() ? QStringLiteral("idle (shadow)") : parts.join(QStringLiteral(", "));
}

// Why the firmware dropped the controller: CtrlTripReason (latched by the
// firmware at the last forced drop, fw >= 1.19.33; same bit values as the fault
// bits of CtrlStatus). 0 = no reason published (older firmware, or none since boot).
inline QString ctrlTripReason(quint32 faultBits)
{
    QStringList parts;
    if (faultBits & kCtrlStNavInvalid) parts << QStringLiteral("navigation estimate invalid");
    if (faultBits & kCtrlStTilt)       parts << QStringLiteral("tilt limit exceeded");
    if (faultBits & kCtrlStCoreSilent) parts << QStringLiteral("flight core silent (no controller output for 50 ms)");
    return parts.isEmpty() ? QStringLiteral("no reason published by the firmware")
                           : parts.join(QStringLiteral(" + "));
}

// Yaw word: 0..360 = heading to hold, anything else = keep the current heading.
inline bool ctrlYawIsHeading(double v) { return std::isfinite(v) && v >= 0.0 && v <= 360.0; }

// Write gates. NaN fails every comparison, so test for finiteness explicitly.
inline bool ctrlTiltWritable(double v, double tiltMax)
{
    return std::isfinite(v) && std::isfinite(tiltMax) && std::fabs(v) <= tiltMax;
}
inline bool ctrlYawWritable(double v) { return ctrlYawIsHeading(v); }
inline bool ctrlThrustWritable(double v, double hi)
{
    return std::isfinite(v) && v >= 0.0 && v <= hi;
}

// Fold an angle difference into [-180, 180).
inline double ctrlWrap180(double d)
{
    if (!std::isfinite(d))
        return d;
    d = std::fmod(d + 180.0, 360.0);
    if (d < 0.0) d += 360.0;
    return d - 180.0;
}

// Read-back equals what was requested (the firmware stores float32; a clamp or a
// reset shows up as a difference).
inline bool ctrlSameValue(double requested, double readBack)
{
    return std::isfinite(requested) && std::isfinite(readBack)
        && std::fabs(requested - readBack) <= 1e-3 + 1e-6 * std::fabs(requested);
}

// Running unwrap for the yaw plot: next unwrapped value after raw sample `raw`,
// given the previous raw and unwrapped values.
inline double ctrlUnwrapNext(double prevRaw, double prevUnwrapped, double raw)
{
    return prevUnwrapped + ctrlWrap180(raw - prevRaw);
}

// ---- height hold (fw >= 1.19.38) ------------------------------------------

constexpr double kCtrlAltNudgeM = 0.1;      // the two nudge buttons [m]

// Everything the engage interlock looks at. -1 / NaN = unknown.
struct CtrlHeightGate {
    bool connected = false;
    bool stale = true;          // no live DAQ samples
    bool armed = false;         // EscMotorState == 2
    bool modeKnown = false;     // CAL_ctrlMode / CtrlMode truth is current
    int  driving = 0;           // controller in Drive (board truth)
    int  manual = -1;           // CAL_motorManual as read back (1 = manual throttle on)
    int  vertOk = -1;           // NavVerticalOk (1 = height estimate valid)
    double handThrust = qQNaN();// CAL_ctrlThrustN as read back [N]: the typed thrust, what flies until engagement
    double hover = qQNaN();     // CAL_ctrlHoverN as read back [N] (NaN / outside 8..16 -> 11.8 assumed)
    double rollDeg = qQNaN();   // AttRoll [deg] of a sample younger than 200 ms (NaN = none)
    double pitchDeg = qQNaN();  // AttPitch [deg], same
    double velDown = qQNaN();   // NavVelDown [m/s], same (down positive)
    bool altKnown = false;      // CAL_ctrlAltMode read-back is current
    int  altMode = 0;           // CAL_ctrlAltMode as read back
    bool engaged = false;       // CtrlStatus value 64 in a live sample
    bool pending = false;       // a height request is waiting for its read-back
    bool thrPending = false;    // a CAL_ctrlThrustN write is waiting for its read-back
};

// The firmware engages only if |hand * tilt - hover| <= 0.2 * hover, tilt = cos(roll) * cos(pitch)
// floored at 0.7, hover = CAL_ctrlHoverN (accepted 8..16 N, else 11.8), and |NavVelDown| <= 0.3 m/s.
// The GUI is tighter (0.18 and 0.25 m/s) so it never allows what the firmware refuses.
constexpr double kCtrlHoverMin = 8.0, kCtrlHoverMax = 16.0, kCtrlHoverDefault = 11.8;
constexpr double kCtrlFwBandFrac = 0.2,  kCtrlFwVelMax = 0.3;
constexpr double kCtrlBandFrac   = 0.18, kCtrlVelMax   = 0.25;
constexpr double kCtrlTiltFloor = 0.7;
struct CtrlHoverBand {
    double hover = kCtrlHoverDefault, lo = 0.0, hi = 0.0;
    bool substituted = false;   // the read-back was missing / outside 8..16
};
inline CtrlHoverBand ctrlHoverBand(double hoverReadBack, double frac = kCtrlBandFrac)
{
    CtrlHoverBand b;
    const bool ok = std::isfinite(hoverReadBack) && hoverReadBack >= kCtrlHoverMin && hoverReadBack <= kCtrlHoverMax;
    b.substituted = !ok;
    b.hover = ok ? hoverReadBack : kCtrlHoverDefault;
    b.lo = b.hover * (1.0 - frac);
    b.hi = b.hover * (1.0 + frac);
    return b;
}
inline bool ctrlInTakeoverBand(double thrust, const CtrlHoverBand &b)
{
    return std::isfinite(thrust) && thrust >= b.lo - 1e-6 && thrust <= b.hi + 1e-6;
}
// cos(roll) * cos(pitch), floored at 0.7 like the firmware; angles in degrees. NaN if either is unknown.
inline double ctrlTilt(double rollDeg, double pitchDeg)
{
    if (!std::isfinite(rollDeg) || !std::isfinite(pitchDeg))
        return qQNaN();
    const double k = 3.14159265358979323846 / 180.0;
    return std::max(std::cos(rollDeg * k) * std::cos(pitchDeg * k), kCtrlTiltFloor);
}

// The hand-over: mean of the per-sample CtrlThrustCmd over the last 200 ms (>= 5 samples), compared with
// the value handed over at a 0.5 N threshold; three rounds, then an explicit "switch anyway".
constexpr double kCtrlHandoverDriftN = 0.5;
constexpr int    kCtrlHandoverRounds = 3;
constexpr int    kCtrlHandoverMaxAgeMs = 200;   // age limit of the samples used (PC receive clock and board clock)
constexpr int    kCtrlHandoverWindowMs = 200;
constexpr int    kCtrlHandoverMinSamples = 5;
inline bool ctrlHandoverDrifted(double handed, double newest)
{
    return !std::isfinite(handed) || !std::isfinite(newest) || std::fabs(newest - handed) > kCtrlHandoverDriftN;
}
struct CtrlTimedValue { qint64 t = 0; double v = 0.0; };   // t in ms (board tick, else PC clock)
// Mean of the samples no older than windowMs relative to the newest one; false with fewer than minSamples.
inline bool ctrlMeanRecent(const QVector<CtrlTimedValue> &h, int windowMs, int minSamples, double *mean)
{
    if (h.isEmpty())
        return false;
    const qint64 newest = h.last().t;
    double sum = 0.0;
    int n = 0;
    for (int i = h.size() - 1; i >= 0 && newest - h[i].t <= windowMs; --i) {
        if (!std::isfinite(h[i].v))
            return false;
        sum += h[i].v;
        ++n;
    }
    if (n < minSamples)
        return false;
    if (mean)
        *mean = sum / n;
    return true;
}

// Empty = height hold may be requested; else the reason, in the words shown to the operator.
// Manual throttle "unknown" is let through (the firmware refuses and the read-back says so),
// every other unknown blocks.
inline QString ctrlHeightEngageReason(const CtrlHeightGate &g)
{
    if (!g.connected)
        return QStringLiteral("Not connected.");
    if (g.stale)
        return QStringLiteral("No live data (stale).");
    if (!g.armed)
        return QStringLiteral("Height hold needs the vehicle ARMED.");
    if (!g.modeKnown)
        return QStringLiteral("Waiting for the controller mode read-back...");
    if (!g.driving)
        return QStringLiteral("Height hold needs the controller in DRIVE (not SHADOW).");
    if (g.manual == 1)
        return QStringLiteral("Manual throttle is ON in the Motors tab; it wins over the controller.");
    if (g.vertOk != 1)
        return g.vertOk == 0 ? QStringLiteral("NavVerticalOk = 0: the height estimate is not valid.")
                             : QStringLiteral("Waiting for NavVerticalOk...");
    if (!std::isfinite(g.handThrust))
        return QStringLiteral("Waiting for the firmware read-back of CAL_ctrlThrustN...");
    if (g.thrPending)
        return QStringLiteral("Waiting for the read-back of the typed thrust...");
    const double tilt = ctrlTilt(g.rollDeg, g.pitchDeg);
    if (!std::isfinite(tilt))
        return QStringLiteral("Waiting for roll / pitch (AttRoll / AttPitch) from a sample younger than 200 ms...");
    if (!std::isfinite(g.velDown))
        return QStringLiteral("Waiting for NavVelDown from a sample younger than 200 ms...");
    if (std::fabs(g.velDown) > kCtrlVelMax)
        return QStringLiteral("Vertical speed %1 m/s is above %2 m/s: engage only in a steady hover.")
            .arg(std::fabs(g.velDown), 0, 'f', 2).arg(kCtrlVelMax, 0, 'f', 2);
    const CtrlHoverBand band = ctrlHoverBand(g.hover);
    const double eff = g.handThrust * tilt;
    if (!ctrlInTakeoverBand(eff, band))
        return QStringLiteral("Typed thrust %1 N x tilt %2 (roll %3, pitch %4 deg) = %5 N is outside hover %6 N +-18 % "
                              "(%7 .. %8 N%9): set the typed thrust to about %10 N first - height hold engages in the air.")
            .arg(g.handThrust, 0, 'f', 1).arg(tilt, 0, 'f', 2).arg(g.rollDeg, 0, 'f', 1).arg(g.pitchDeg, 0, 'f', 1)
            .arg(eff, 0, 'f', 1).arg(band.hover, 0, 'f', 1).arg(band.lo, 0, 'f', 1).arg(band.hi, 0, 'f', 1)
            .arg(band.substituted ? QStringLiteral(", CAL_ctrlHoverN read-back outside 8..16 N so 11.8 N is assumed")
                                  : QString())
            .arg(band.hover / tilt, 0, 'f', 1);
    if (!g.altKnown)
        return QStringLiteral("Waiting for the firmware read-back of CAL_ctrlAltMode...");
    if (g.pending)
        return QStringLiteral("Waiting for the read-back of the height request...");
    if (g.engaged)
        return QStringLiteral("Height hold is already engaged.");
    if (g.altMode == 1)
        return QStringLiteral("Height hold is already requested (mode word 1) but CtrlStatus value 64 is not set: "
                              "use Thrust by hand to clear it.");
    return QString();
}

// Why the firmware may have refused a request, computed from the snapshot taken at the click and with
// the FIRMWARE limits (20 %, 0.3 m/s). Never empty.
inline QString ctrlHeightRefusalReason(const CtrlHeightGate &g)
{
    QStringList why;
    if (!g.driving)
        why << QStringLiteral("the controller is not driving");
    if (g.vertOk != 1)
        why << QStringLiteral("the vertical estimate is not valid (NavVerticalOk)");
    const double tilt = ctrlTilt(g.rollDeg, g.pitchDeg);
    const CtrlHoverBand band = ctrlHoverBand(g.hover, kCtrlFwBandFrac);
    if (std::isfinite(tilt) && std::isfinite(g.handThrust)) {
        const double eff = g.handThrust * tilt;
        if (!ctrlInTakeoverBand(eff, band))
            why << QStringLiteral("typed thrust %1 N x tilt %2 = %3 N is outside hover %4 N +-20 % (%5 .. %6 N)")
                       .arg(g.handThrust, 0, 'f', 1).arg(tilt, 0, 'f', 2).arg(eff, 0, 'f', 1)
                       .arg(band.hover, 0, 'f', 1).arg(band.lo, 0, 'f', 1).arg(band.hi, 0, 'f', 1);
    } else {
        why << QStringLiteral("roll / pitch or the typed thrust were unknown at the click");
    }
    if (std::isfinite(g.velDown) && std::fabs(g.velDown) > kCtrlFwVelMax)
        why << QStringLiteral("vertical speed %1 m/s is above %2 m/s").arg(std::fabs(g.velDown), 0, 'f', 2).arg(kCtrlFwVelMax, 0, 'f', 1);
    if (why.isEmpty())
        why << QStringLiteral("no engage condition was violated at the click (typed thrust %1 N x tilt %2, hover %3 N, "
                              "vertical speed %4 m/s): the situation changed right after it, or the firmware sees "
                              "something the GUI does not, e.g. an unusable attitude estimate")
                   .arg(g.handThrust, 0, 'f', 1).arg(tilt, 0, 'f', 2).arg(band.hover, 0, 'f', 1)
                   .arg(g.velDown, 0, 'f', 2);
    return why.join(QStringLiteral("; "));
}

// The hand thrust to write before leaving height hold: the latest CtrlThrustCmd,
// rounded to 0.1 N and held inside 0..hi. NaN = no usable value (never hand over blind).
inline double ctrlHandoverThrust(double thrustCmd, double hi)
{
    if (!std::isfinite(thrustCmd) || !std::isfinite(hi) || hi < 0.0)
        return qQNaN();
    const double r = std::round(thrustCmd * 10.0) / 10.0;
    return std::min(std::max(r, 0.0), std::floor(hi * 10.0 + 1e-9) / 10.0);
}

// Nudge: the read-back value +- delta, held inside the A2L limits, rounded to 1 mm so
// repeated nudges do not accumulate float noise. NaN when there is no read-back.
inline double ctrlNudgeTarget(double readBack, double delta, double lo, double hi)
{
    if (!std::isfinite(readBack) || !std::isfinite(delta))
        return qQNaN();
    double v = std::round((readBack + delta) * 1000.0) / 1000.0;
    if (std::isfinite(lo)) v = std::max(v, lo);
    if (std::isfinite(hi)) v = std::min(v, hi);
    return v;
}

// Height error as shown: NavPosDown - CtrlAltSpDown (NED, down positive), so positive = too low.
inline double ctrlHeightError(double posDown, double spDown)
{
    return (std::isfinite(posDown) && std::isfinite(spDown)) ? posDown - spDown : qQNaN();
}
// Vertical speed, upward positive.
inline double ctrlClimbRate(double velDown)
{
    return std::isfinite(velDown) ? -velDown : qQNaN();
}

// Returns true if everything holds; appends one line per case to *report.
inline bool ctrlSelfCheck(QString *report)
{
    bool all = true;
    auto check = [&](const char *name, bool ok) {
        if (report)
            report->append(QStringLiteral("[%1] %2\n").arg(ok ? "PASS" : "FAIL", QString::fromLatin1(name)));
        all = all && ok;
    };

    // Layout of the real A2L (Xcp_Cal, 0x70030154..0x70030194).
    QVector<A2lChar> chars;
    auto add = [&](const char *n, quint32 a, A2lType t) {
        A2lChar c; c.name = n; c.addr = a; c.type = t; chars.append(c);
    };
    add("CAL_motorCmd", 0x70030140, A2lType::Uint32);
    add("CAL_motorSpMode", 0x70030152, A2lType::Uint16);
    add("CAL_ctrlMode", 0x70030154, A2lType::Uint32);
    add("CAL_ctrlThrustN", 0x70030158, A2lType::Float32);
    add("CAL_ctrlTiltMaxDeg", 0x7003015C, A2lType::Float32);
    add("CAL_ctrlRpmMin", 0x70030160, A2lType::Float32);
    const char *gains[] = { "CAL_ctrlOmKp_", "CAL_ctrlTauKp_", "CAL_ctrlTauKi_" };
    quint32 a = 0x70030164;
    for (const char *g : gains)
        for (int i = 0; i < 3; ++i, a += 4)
            add(qPrintable(QStringLiteral("%1%2").arg(g).arg(i)), a, A2lType::Float32);
    for (int i = 0; i < 3; ++i, a += 4)
        add(qPrintable(QStringLiteral("CAL_ctrlAttSp_%1").arg(i)), a, A2lType::Float32);

    const QVector<CtrlWindow> w = ctrlReadWindows(chars);
    check("ctrl windows: two, 0x70030154 len 52 + 0x70030188 len 12",
          w.size() == 2 && w[0].lo == 0x70030154u && w[0].len == 52 && w[1].lo == 0x70030188u && w[1].len == 12);
    bool within = true;
    for (const CtrlWindow &x : w) within = within && x.len <= 60;
    check("ctrl windows: each below the 63 B SHORT_UPLOAD cap", within);

    // A reply: window 2 = roll 5.5, pitch -3.25, yaw -1.
    QByteArray reply(12, '\0');
    const float sp[3] = { 5.5f, -3.25f, -1.0f };
    std::memcpy(reply.data(), sp, 12);
    QMap<QString, double> v = ctrlParseRead(chars, w, 0x70030188u, reply);
    check("parse: setpoints decoded by name",
          v.size() == 3 && v["CAL_ctrlAttSp_0"] == 5.5 && v["CAL_ctrlAttSp_1"] == -3.25 && v["CAL_ctrlAttSp_2"] == -1.0);
    check("parse: wrong length rejected", ctrlParseRead(chars, w, 0x70030188u, reply.left(8)).isEmpty());
    check("parse: unknown address rejected", ctrlParseRead(chars, w, 0x70030140u, reply).isEmpty());

    QByteArray head(52, '\0');
    const quint32 mode = 1;
    qToLittleEndian<quint32>(mode, head.data());
    const float thrust = 12.5f;
    std::memcpy(head.data() + 4, &thrust, 4);
    v = ctrlParseRead(chars, w, 0x70030154u, head);
    check("parse: mode as integer, thrust as float, 13 words",
          v.size() == 13 && v["CAL_ctrlMode"] == 1.0 && v["CAL_ctrlThrustN"] == 12.5);

    // Calibration chunks: block 0x70030100 .. 0x70030194 = 148 B -> three <=60 B chunks, none cut.
    QVector<A2lChar> cal = chars;
    A2lChar first; first.name = "CAL_fsVext"; first.addr = 0x7003013C; first.type = A2lType::Float32; cal.append(first);
    const QVector<CtrlWindow> ch = calReadChunks(cal);
    bool covered = true;
    quint32 end = 0;
    for (const A2lChar &c : cal) {
        bool in = false;
        for (const CtrlWindow &x : ch)
            if (c.addr >= x.lo && c.addr + quint32(a2lTypeSize(c.type)) <= x.lo + quint32(x.len)) in = true;
        covered = covered && in;
        end = std::max(end, c.addr + quint32(a2lTypeSize(c.type)));
    }
    check("cal chunks: every characteristic inside one chunk, 0x70030194 reached", covered && end == 0x70030194u);
    bool small = true;
    for (const CtrlWindow &x : ch) small = small && x.len <= 60;
    check("cal chunks: none above 60 B", small);

    check("status 0 -> idle", ctrlStatusText(0) == "idle (shadow)");
    check("status 1 -> driving", ctrlStatusText(1) == "driving");
    check("status 3 -> driving + nav invalid", ctrlStatusText(3) == "driving, navigation estimate invalid");
    check("status 4 -> tilt", ctrlStatusText(4) == "tilt limit exceeded");
    check("trip reason: nav + tilt", ctrlTripReason(6) == "navigation estimate invalid + tilt limit exceeded");
    check("trip reason: core silent", ctrlTripReason(8).contains("flight core silent"));
    check("trip reason: 0 says none published", ctrlTripReason(0).contains("no reason"));
    check("status 8 -> flight core silent", ctrlStatusText(8) == "flight core silent");

    check("yaw: 0 / 359.9 / 360 are headings", ctrlYawIsHeading(0) && ctrlYawIsHeading(359.9) && ctrlYawIsHeading(360));
    check("yaw: -1 / 361 / NaN are not", !ctrlYawIsHeading(-1) && !ctrlYawIsHeading(361) && !ctrlYawIsHeading(qQNaN()));
    check("tilt gate: 30 passes at 30, 30.1 / NaN / inf do not",
          ctrlTiltWritable(30, 30) && ctrlTiltWritable(-30, 30) && !ctrlTiltWritable(30.1, 30)
          && !ctrlTiltWritable(qQNaN(), 30) && !ctrlTiltWritable(5, qQNaN()) && !ctrlTiltWritable(qInf(), 90));
    check("thrust gate: 0 / 40 pass, -0.1 / 40.1 / NaN do not",
          ctrlThrustWritable(0, 40) && ctrlThrustWritable(40, 40) && !ctrlThrustWritable(-0.1, 40)
          && !ctrlThrustWritable(40.1, 40) && !ctrlThrustWritable(qQNaN(), 40));
    check("wrap180: 190 -> -170, -190 -> 170, 359 -> -1, 180 -> -180",
          std::fabs(ctrlWrap180(190) + 170) < 1e-9 && std::fabs(ctrlWrap180(-190) - 170) < 1e-9
          && std::fabs(ctrlWrap180(359) + 1) < 1e-9 && std::fabs(ctrlWrap180(180) + 180) < 1e-9);
    check("same value: float32 5.1 vs 5.1, clamp 30 vs 45 differ, NaN never equal",
          ctrlSameValue(5.1, double(5.1f)) && !ctrlSameValue(45, 30) && !ctrlSameValue(qQNaN(), qQNaN()));
    // yaw unwrap across the +-180 seam stays continuous
    double raw = 170, un = 170;
    bool cont = true;
    for (double r : { 175.0, 179.0, -178.0, -170.0, -175.0, 178.0 }) {
        const double nu = ctrlUnwrapNext(raw, un, r);
        cont = cont && std::fabs(nu - un) < 10.0;
        raw = r; un = nu;
    }
    check("yaw unwrap continuous across the seam", cont && std::fabs(un - 178.0 - 360.0 * std::round((un - 178.0) / 360.0)) < 1e-9);
    // ---- height hold ------------------------------------------------------
    {
        CtrlHeightGate g;
        g.connected = true; g.stale = false; g.armed = true; g.modeKnown = true; g.driving = 1;
        g.manual = 0; g.vertOk = 1; g.altKnown = true; g.altMode = 0; g.handThrust = 11.8; g.hover = 11.8;
        g.rollDeg = 0.0; g.pitchDeg = 0.0; g.velDown = 0.0;
        check("height gate: all conditions met -> may engage", ctrlHeightEngageReason(g).isEmpty());
        CtrlHeightGate x = g; x.connected = false;
        check("height gate: not connected", ctrlHeightEngageReason(x).contains("Not connected"));
        x = g; x.stale = true;
        check("height gate: stale", ctrlHeightEngageReason(x).contains("stale"));
        x = g; x.armed = false;
        check("height gate: not ARMED", ctrlHeightEngageReason(x).contains("ARMED"));
        x = g; x.driving = 0;
        check("height gate: SHADOW", ctrlHeightEngageReason(x).contains("DRIVE"));
        x = g; x.modeKnown = false;
        check("height gate: mode unknown blocks", !ctrlHeightEngageReason(x).isEmpty());
        x = g; x.manual = 1;
        check("height gate: manual throttle ON", ctrlHeightEngageReason(x).contains("Manual throttle"));
        x = g; x.manual = -1;
        check("height gate: manual unknown is let through", ctrlHeightEngageReason(x).isEmpty());
        x = g; x.vertOk = 0;
        check("height gate: NavVerticalOk 0", ctrlHeightEngageReason(x).contains("NavVerticalOk = 0"));
        x = g; x.vertOk = -1;
        check("height gate: NavVerticalOk unknown blocks", ctrlHeightEngageReason(x).contains("Waiting"));
        x = g; x.altKnown = false;
        check("height gate: alt mode unknown blocks", !ctrlHeightEngageReason(x).isEmpty());
        x = g; x.pending = true;
        check("height gate: request pending blocks", !ctrlHeightEngageReason(x).isEmpty());
        x = g; x.thrPending = true;
        check("height gate: a pending CAL_ctrlThrustN write blocks, with the reason",
              ctrlHeightEngageReason(x).contains("read-back of the typed thrust"));
        x = g; x.engaged = true;
        check("height gate: already engaged", ctrlHeightEngageReason(x).contains("already engaged"));
        x = g; x.altMode = 1;
        check("height gate: mode word 1 without value 64 -> already requested, use Thrust by hand",
              ctrlHeightEngageReason(x).contains("already requested") && !ctrlHeightEngageReason(x).contains("engages by itself"));
        // --- the thrust band (GUI: 18 %, firmware: 20 %), applied to hand * tilt
        x = g; x.handThrust = 0.0;
        check("height gate: typed thrust 0 N -> refused, 'set the typed thrust to about 11.8 N first'",
              ctrlHeightEngageReason(x).contains("set the typed thrust to about 11.8 N first"));
        x = g; x.handThrust = 9.6;
        const bool low96 = !ctrlHeightEngageReason(x).isEmpty();
        x.handThrust = 9.7;
        check("height gate: 9.6 N is outside the GUI band (9.68 .. 13.92), 9.7 N inside", low96 && ctrlHeightEngageReason(x).isEmpty());
        x = g; x.handThrust = 13.9;
        const bool hi139 = ctrlHeightEngageReason(x).isEmpty();
        x.handThrust = 14.0;
        check("height gate: 13.9 N inside, 14.0 N outside (the firmware would still take 14.16)",
              hi139 && !ctrlHeightEngageReason(x).isEmpty());
        x = g; x.handThrust = qQNaN();
        check("height gate: no thrust read-back blocks", ctrlHeightEngageReason(x).contains("CAL_ctrlThrustN"));
        x = g; x.hover = 14.0; x.handThrust = 12.0;
        check("height gate: band follows the hover read-back (14 N -> 11.48 .. 16.52, 12 N inside)", ctrlHeightEngageReason(x).isEmpty());
        x = g; x.hover = 5.0; x.handThrust = 0.0;
        check("height gate: hover outside 8..16 -> 11.8 assumed and said so", ctrlHeightEngageReason(x).contains("11.8 N is assumed"));
        // --- tilt
        x = g; x.rollDeg = 30.0; x.handThrust = 11.8;     // cos 30 = 0.866: 10.2 N effective, inside
        check("height gate: roll 30 deg: 11.8 x 0.866 = 10.2 N is inside", ctrlHeightEngageReason(x).isEmpty());
        x.handThrust = 11.0;                              // 9.53 N effective: outside, and the text shows the tilt
        check("height gate: roll 30 deg: 11.0 x 0.866 = 9.5 N is outside, reason names tilt and the corrected target",
              ctrlHeightEngageReason(x).contains("x tilt 0.87") && ctrlHeightEngageReason(x).contains("about 13.6 N first"));
        x = g; x.rollDeg = 60.0; x.handThrust = 11.8 / 0.7;   // tilt floored at 0.7, not 0.5: 16.86 N x 0.7 = 11.8 N
        check("height gate: tilt floor 0.7 (roll 60 deg counts as 0.7)",
              std::fabs(ctrlTilt(60.0, 0.0) - 0.7) < 1e-12 && ctrlHeightEngageReason(x).isEmpty());
        x = g; x.rollDeg = qQNaN();
        check("height gate: unknown roll blocks", ctrlHeightEngageReason(x).contains("roll / pitch"));
        check("tilt: level = 1, NaN in -> NaN, 20/20 deg = 0.883",
              ctrlTilt(0, 0) == 1.0 && std::isnan(ctrlTilt(qQNaN(), 0)) && std::fabs(ctrlTilt(20, 20) - 0.8830) < 1e-3);
        // --- vertical speed (GUI 0.25, firmware 0.3), either sign
        x = g; x.velDown = 0.25;
        const bool v25 = ctrlHeightEngageReason(x).isEmpty();
        x.velDown = 0.26;
        const bool v26 = !ctrlHeightEngageReason(x).isEmpty();
        x.velDown = -0.26;
        check("height gate: vertical speed 0.25 m/s allowed, 0.26 refused in either direction, text names the limit",
              v25 && v26 && ctrlHeightEngageReason(x).contains("above 0.25 m/s") && ctrlHeightEngageReason(x).contains("steady hover"));
        x = g; x.velDown = qQNaN();
        check("height gate: unknown vertical speed blocks", ctrlHeightEngageReason(x).contains("NavVelDown"));
        check("hover band: 11.8 -> 9.676 .. 13.924 (GUI), 9.44 .. 14.16 (firmware); 20 N is substituted",
              std::fabs(ctrlHoverBand(11.8).lo - 9.676) < 1e-9 && std::fabs(ctrlHoverBand(11.8).hi - 13.924) < 1e-9
              && std::fabs(ctrlHoverBand(11.8, kCtrlFwBandFrac).lo - 9.44) < 1e-9
              && std::fabs(ctrlHoverBand(11.8, kCtrlFwBandFrac).hi - 14.16) < 1e-9
              && ctrlHoverBand(20.0).substituted && ctrlHoverBand(20.0).hover == 11.8
              && ctrlHoverBand(qQNaN()).substituted && !ctrlHoverBand(8.0).substituted && !ctrlHoverBand(16.0).substituted);
        check("hand-over drift: 0.49 N is fine, 0.51 N is not, NaN is",
              !ctrlHandoverDrifted(11.8, 12.29) && ctrlHandoverDrifted(11.8, 12.31) && ctrlHandoverDrifted(11.8, qQNaN()));
        // --- the refusal text from the snapshot (firmware limits)
        x = g; x.handThrust = 5.0;
        check("refusal reason: typed thrust outside the band, with the band shown",
              ctrlHeightRefusalReason(x).contains("typed thrust 5.0 N x tilt 1.00 = 5.0 N is outside hover 11.8 N +-20 % (9.4 .. 14.2 N)"));
        x = g; x.velDown = 0.4;
        check("refusal reason: vertical speed above 0.3 m/s", ctrlHeightRefusalReason(x).contains("vertical speed 0.40 m/s is above 0.3 m/s"));
        x = g; x.rollDeg = 40.0; x.handThrust = 11.0;
        check("refusal reason: tilt shown (11.0 x 0.77 = 8.4 N)", ctrlHeightRefusalReason(x).contains("x tilt 0.77 = 8.4 N"));
        x = g; x.vertOk = 0;
        check("refusal reason: vertical estimate not valid", ctrlHeightRefusalReason(x).contains("vertical estimate is not valid"));
        x = g; x.driving = 0;
        check("refusal reason: not driving", ctrlHeightRefusalReason(x).contains("not driving"));
        check("refusal reason: nothing violated -> says so, never empty",
              ctrlHeightRefusalReason(g).contains("no engage condition was violated"));
        // --- mean of the per-sample thrust
        {
            QVector<CtrlTimedValue> h;
            for (int i = 0; i < 4; ++i) h.append({ qint64(i) * 10, 12.0 });
            double m = 0.0;
            check("mean: 4 samples are too few (need 5)", !ctrlMeanRecent(h, 200, 5, &m));
            h.append({ 40, 12.5 });
            check("mean: 5 samples -> mean 12.1", ctrlMeanRecent(h, 200, 5, &m) && std::fabs(m - 12.1) < 1e-9);
            h.append({ 1000, 10.0 });
            check("mean: old samples fall out of the 200 ms window (only 1 left -> refused)", !ctrlMeanRecent(h, 200, 5, &m));
            h.last().v = qQNaN();
            check("mean: a NaN sample in the window refuses", !ctrlMeanRecent(h, 200, 1, &m));
        }
    }
    check("hand-over thrust: 11.84 -> 11.8, 11.86 -> 11.9",
          std::fabs(ctrlHandoverThrust(11.84, 40) - 11.8) < 1e-9 && std::fabs(ctrlHandoverThrust(11.86, 40) - 11.9) < 1e-9);
    check("hand-over thrust: clamped to 0..hi, -0.2 -> 0, 41 -> 40",
          ctrlHandoverThrust(-0.2, 40) == 0.0 && std::fabs(ctrlHandoverThrust(41.0, 40) - 40.0) < 1e-9);
    check("hand-over thrust: NaN / inf / bad limit -> NaN",
          std::isnan(ctrlHandoverThrust(qQNaN(), 40)) && std::isnan(ctrlHandoverThrust(qInf(), 40))
          && std::isnan(ctrlHandoverThrust(5, qQNaN())));
    check("nudge: 0.3 + 0.1 = 0.4 exactly (no float noise), 0.3 - 0.1 = 0.2",
          ctrlNudgeTarget(double(0.3f), 0.1, -2, 3) == 0.4 && ctrlNudgeTarget(double(0.3f), -0.1, -2, 3) == 0.2);
    check("nudge: held at the A2L limits",
          ctrlNudgeTarget(2.95, 0.1, -2, 3) == 3.0 && ctrlNudgeTarget(-1.95, -0.1, -2, 3) == -2.0);
    check("nudge: no read-back -> NaN", std::isnan(ctrlNudgeTarget(qQNaN(), 0.1, -2, 3)));
    check("height error: down 5.2 vs target 5.0 = +0.2 (too low); climb rate = -velDown",
          std::fabs(ctrlHeightError(5.2, 5.0) - 0.2) < 1e-9 && ctrlClimbRate(-0.3) == 0.3 && std::isnan(ctrlHeightError(qQNaN(), 1)));
    check("status 16 -> height estimate invalid, thrust frozen; not a fault bit",
          ctrlStatusText(16) == "height estimate invalid, thrust frozen"
          && ctrlStatusText(17) == "driving, height estimate invalid, thrust frozen"
          && ctrlTripReason(16).contains("no reason") && kCtrlStHeightInvalid == 16u);
    check("status 128 -> unknown bit shown", ctrlStatusText(128).contains("0x80"));
    check("status 32 / 64 decode, information only", ctrlStatusText(32) == "height hold request refused" && ctrlStatusText(64 | 1) == "driving, height hold engaged" && ctrlTripReason(32 | 64).contains("no reason"));
    check("log always: Ctrl*, CtrlAltSpDown, NavPosDown, NavVelDown, NavVerticalOk; not AttRoll",
          logAlwaysSignal("CtrlStatus") && logAlwaysSignal("CtrlAltSpDown") && logAlwaysSignal("CtrlThrustCmd")
          && logAlwaysSignal("NavPosDown") && logAlwaysSignal("NavVelDown") && logAlwaysSignal("NavVerticalOk")
          && !logAlwaysSignal("AttRoll") && !logAlwaysSignal("NavPosNorth"));
    check("ctrlIsChar covers the height words incl. CAL_ctrlHoverN",
          ctrlIsChar("CAL_ctrlAltMode") && ctrlIsChar("CAL_ctrlAltSpM") && ctrlIsChar("CAL_ctrlAltKp")
          && ctrlIsChar("CAL_ctrlAltKd") && ctrlIsChar("CAL_ctrlAltKi") && ctrlIsChar("CAL_ctrlHoverN"));
    {
        // the read windows still split cleanly with six more words (16 + 6 words = 88 B)
        QVector<A2lChar> big = chars;
        quint32 ba = 0x70030194;
        for (const char *n : { "CAL_ctrlAltMode", "CAL_ctrlAltSpM", "CAL_ctrlAltKp", "CAL_ctrlAltKd", "CAL_ctrlAltKi", "CAL_ctrlHoverN" }) {
            A2lChar c; c.name = n; c.addr = ba; c.type = QLatin1String(n) == QLatin1String("CAL_ctrlAltMode") ? A2lType::Uint32 : A2lType::Float32;
            big.append(c); ba += 4;
        }
        const QVector<CtrlWindow> bw = ctrlReadWindows(big);
        bool ok = bw.size() >= 2 && bw.size() <= 3;
        int covered = 0;
        for (const CtrlWindow &x : bw) { ok = ok && x.len <= kCtrlWindowMax; covered += x.len; }
        check("ctrl windows with the height words: <= 3 windows, each <= 52 B, 88 B read", ok && covered == 88);
    }
    return all;
}

#endif // CTRLMATH_H

// Headless widget-level self-check of the flight-controller panel (Attitude
// tab): CtrlView on the offscreen platform with a synthetic A2L and synthetic
// samples / read-backs. Asserts what it may and may not write, that the values
// shown are the read-back, and that trips / drops are reported. No XCP, no board.
// Built and run by build.bat and CI; any [FAIL] line = non-zero exit.
#include "ctrlview.h"
#include "ctrlmath.h"

#include <QApplication>
#include <QCoreApplication>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QEventLoop>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTimer>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QtEndian>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cmath>

namespace {

int g_fail = 0;
QString g_dialogText;     // text of the last modal question box we answered
void check(const char *name, bool ok)
{
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_fail;
}

void wait(int ms)
{
    QEventLoop l;
    QTimer::singleShot(ms, &l, &QEventLoop::quit);
    l.exec();
}

// Synthetic measurement block at 0x1000.
constexpr quint32 kBase = 0x1000;
constexpr int kOffState = 0x00, kOffStatus = 0x04, kOffTrips = 0x08, kOffRoll = 0x0C, kOffSp0 = 0x10,
          kOffMode = 0x14, kOffReason = 0x18,
          kOffThrCmd = 0x20, kOffSpDown = 0x24, kOffPosDown = 0x28, kOffVelDown = 0x2C, kOffVertOk = 0x30, kOffTick = 0x34, kOffPitch = 0x38;

struct Rig {
    CtrlView view;
    QVector<QPair<QString, double>> writes;
    int readBacks = 0;
    quint32 curMode = 0;     // what the board's CtrlMode measurement shows (follows readBack())
    QString lastLog;
    bool height = true;      // the A2L has the fw 1.19.38 height-hold names
    // height-hold stimulus: DAQ values of the next sample() and the read-back of the next readBack()
    float thrCmd = 11.8f, spDown = -1.0f, posDown = -1.0f, velDown = 0.0f;
    quint8 vertOk = 1;
    double altMode = 0, altSp = 0;
    float pitch = 0.0f;          // AttPitch [deg] of the next sample()
    quint32 tick = 1000, tickStep = 10;   // NavTickMs [ms]: advances by tickStep per sample (0 = the board repeats itself)
    quint32 extraStatus = 0;     // CtrlStatus bits OR-ed into every sample (value 64 = height hold engaged)
    double handThrust = 0;       // CAL_ctrlThrustN of readBack() unless an explicit value is given
    double hoverWord = 11.8;     // CAL_ctrlHoverN of readBack()

    explicit Rig(bool withHeight = true)
        : height(withHeight)
    {
        QVector<A2lMeas> meas;
        auto m = [&](const char *n, int off, A2lType t) {
            A2lMeas x; x.name = n; x.addr = kBase + quint32(off); x.type = t; meas.append(x);
        };
        m("EscMotorState", kOffState, A2lType::Uint8);
        m("NavTickMs", kOffTick, A2lType::Uint32);
        m("AttPitch", kOffPitch, A2lType::Float32);
        m("CtrlStatus", kOffStatus, A2lType::Uint32);
        m("CtrlTrips", kOffTrips, A2lType::Uint32);
        m("AttRoll", kOffRoll, A2lType::Float32);
        m("CtrlAttSp_0", kOffSp0, A2lType::Float32);
        m("CtrlMode", kOffMode, A2lType::Uint32);
        m("CtrlTripReason", kOffReason, A2lType::Uint32);
        if (height) {
            m("CtrlThrustCmd", kOffThrCmd, A2lType::Float32);
            m("CtrlAltSpDown", kOffSpDown, A2lType::Float32);
            m("NavPosDown", kOffPosDown, A2lType::Float32);
            m("NavVelDown", kOffVelDown, A2lType::Float32);
            m("NavVerticalOk", kOffVertOk, A2lType::Uint8);
        }
        view.setAvailable(meas);

        QVector<A2lChar> chars;
        auto c = [&](const char *n, quint32 a, A2lType t, double lo, double hi) {
            A2lChar x; x.name = n; x.addr = a; x.type = t; x.lo = lo; x.hi = hi; chars.append(x);
        };
        c("CAL_ctrlMode", 0x2154, A2lType::Uint32, 0, 1);
        c("CAL_ctrlThrustN", 0x2158, A2lType::Float32, 0, 40);
        c("CAL_ctrlTiltMaxDeg", 0x215C, A2lType::Float32, 0, 90);
        c("CAL_ctrlRpmMin", 0x2160, A2lType::Float32, 0, 3000);
        c("CAL_ctrlAttSp_0", 0x2188, A2lType::Float32, -90, 360);
        c("CAL_ctrlAttSp_1", 0x218C, A2lType::Float32, -90, 360);
        c("CAL_ctrlAttSp_2", 0x2190, A2lType::Float32, -90, 360);
        if (height) {
            c("CAL_ctrlAltMode", 0x21B0, A2lType::Uint32, 0, 1);
            c("CAL_ctrlAltSpM", 0x21B4, A2lType::Float32, -2, 3);
            c("CAL_ctrlAltKp", 0x21B8, A2lType::Float32, 0, 20);
            c("CAL_ctrlAltKd", 0x21BC, A2lType::Float32, 0, 20);
            c("CAL_ctrlAltKi", 0x21C0, A2lType::Float32, 0, 20);
            c("CAL_ctrlHoverN", 0x21C4, A2lType::Float32, 0, 40);
        }
        view.setCharsAvailable(chars);

        QObject::connect(&view, &CtrlView::writeCharRequested, &view,
                         [this](const QString &n, double v) { writes.append({n, v}); });
        QObject::connect(&view, &CtrlView::readBackRequested, &view, [this]() { ++readBacks; });
        QObject::connect(&view, &CtrlView::logMessage, &view, [this](const QString &t) { lastLog = t; });
    }

    void sample(int state, quint32 status = 0, quint32 trips = 0, float roll = 0.0f, float sp0 = 0.0f,
                quint32 reason = 0)
    {
        QByteArray b(0x40, '\0');
        b[kOffState] = char(state);
        qToLittleEndian<quint32>(status | extraStatus, b.data() + kOffStatus);
        qToLittleEndian<quint32>(trips, b.data() + kOffTrips);
        std::memcpy(b.data() + kOffRoll, &roll, 4);
        std::memcpy(b.data() + kOffSp0, &sp0, 4);
        qToLittleEndian<quint32>(curMode, b.data() + kOffMode);
        qToLittleEndian<quint32>(reason, b.data() + kOffReason);
        std::memcpy(b.data() + kOffThrCmd, &thrCmd, 4);
        std::memcpy(b.data() + kOffSpDown, &spDown, 4);
        std::memcpy(b.data() + kOffPosDown, &posDown, 4);
        std::memcpy(b.data() + kOffVelDown, &velDown, 4);
        b[kOffVertOk] = char(vertOk);
        tick += tickStep;
        qToLittleEndian<quint32>(tick, b.data() + kOffTick);
        std::memcpy(b.data() + kOffPitch, &pitch, 4);
        XcpClient::Measurements mm;
        mm.blockBase = { kBase };
        mm.blockRaw = { b };
        view.noteSample(mm);        // XcpPanel::onMeasurements: every valid sample ...
        view.feedSample(mm);        // ... and the display feed (here: every sample as well)
    }
    // n samples with the current stimulus (default: 250 ms of the 100 Hz board stream)
    void burst(int n = 25)
    {
        for (int i = 0; i < n; ++i)
            sample(2);
    }
    // a sample seen only by the per-sample path (the 10 Hz display feed does not get it)
    void noteOnly(quint32 status)
    {
        QByteArray b(0x40, '\0');
        b[kOffState] = char(2);
        qToLittleEndian<quint32>(status | extraStatus, b.data() + kOffStatus);
        tick += tickStep;
        qToLittleEndian<quint32>(tick, b.data() + kOffTick);
        std::memcpy(b.data() + kOffThrCmd, &thrCmd, 4);
        XcpClient::Measurements mm;
        mm.blockBase = { kBase };
        mm.blockRaw = { b };
        view.noteSample(mm);
    }
    bool shown(const QString &needle)
    {
        for (QLabel *l : view.findChildren<QLabel *>())
            if (!l->isHidden() && l->text().contains(needle))
                return true;
        return false;
    }
    void readBack(double mode, double r = 0, double p = 0, double y = -1, double thrust = -1,
                  double tilt = 30, bool fresh = true)
    {
        curMode = mode != 0.0 ? 1u : 0u;
        QMap<QString, double> v;
        v["CAL_ctrlMode"] = mode;
        v["CAL_ctrlThrustN"] = thrust < 0 ? handThrust : thrust;
        v["CAL_ctrlTiltMaxDeg"] = tilt;
        v["CAL_ctrlRpmMin"] = 1300;
        if (height) {
            v["CAL_ctrlAltMode"] = altMode;
            v["CAL_ctrlAltSpM"] = altSp;
            v["CAL_ctrlAltKp"] = 2.7;
            v["CAL_ctrlAltKd"] = 2.5;
            v["CAL_ctrlAltKi"] = 0.5;
            v["CAL_ctrlHoverN"] = hoverWord;
        }
        view.onCharsRead(v, fresh);
        QMap<QString, double> s;
        s["CAL_ctrlAttSp_0"] = r;
        s["CAL_ctrlAttSp_1"] = p;
        s["CAL_ctrlAttSp_2"] = y;
        view.onCharsRead(s, fresh);
    }
    QPushButton *button(const QString &prefix)
    {
        for (QPushButton *b : view.findChildren<QPushButton *>())
            if (b->text().startsWith(prefix))
                return b;
        return nullptr;
    }
    bool hasText(const QString &needle)
    {
        for (QLabel *l : view.findChildren<QLabel *>())
            if (l->text().contains(needle))
                return true;
        return false;
    }
    bool bannerVisibleWith(const QString &needle)
    {
        for (QLabel *l : view.findChildren<QLabel *>())
            if (!l->isHidden() && l->text().contains(needle) && l->styleSheet().contains("c0392b"))
                return true;
        return false;
    }
    QPushButton *buttonN(const QString &prefix, int n)   // n-th button (creation order) with that prefix
    {
        int k = 0;
        for (QPushButton *b : view.findChildren<QPushButton *>())
            if (b->text().startsWith(prefix) && k++ == n)
                return b;
        return nullptr;
    }
    void answerDialogYes()
    {
        QTimer::singleShot(150, []() {
            if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
                g_dialogText = box->text();
                box->button(QMessageBox::Yes)->click();
            }
        });
    }
    // drive the rig into height hold: ARMED, Drive, vertical estimate ok, firmware reads mode 1
    void inHold()
    {
        handThrust = 11.8;          // inside the take-over band
        view.setConnected(true);
        sample(2);
        readBack(0);
        answerDialogYes();
        button("Drive")->click();
        readBack(1);
        sample(2);
        button("Height hold")->click();
        altMode = 1;
        readBack(1);
        extraStatus = 64;           // the firmware reports it engaged
        burst();
        writes.clear();
    }
    QDoubleSpinBox *spin(int i) { return view.findChildren<QDoubleSpinBox *>().value(i); }
    int nWrites(const char *name)
    {
        int n = 0;
        for (const auto &w : writes) if (w.first == name) ++n;
        return n;
    }
    // arm the rig: connected, ARMED, firmware read-back shadow / 0 0 -1
    void armed()
    {
        view.setConnected(true);
        sample(2);
        readBack(0);
    }
};

// Answer the next modal QMessageBox with Yes or No.
void answerDialog(bool yes)
{
    QTimer::singleShot(150, [yes]() {
        if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
            g_dialogText = box->text();
            box->button(yes ? QMessageBox::Yes : QMessageBox::No)->click();
        }
    });
}

// Height hold engaged, then three hand-over rounds that keep drifting: ends with the abort notice and the
// "Switch anyway" offer (thrust command 13.6 N at the end).
void driftAbort(Rig &r)
{
    r.inHold();
    r.button("Thrust by hand")->click();
    float t = 11.8f;
    for (int i = 0; i < 3; ++i) {
        t += 0.6f;
        r.thrCmd = t;
        r.burst();
        r.readBack(1, 0, 0, -1, r.writes.last().second);
    }
}

} // namespace

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);

    // 1. disconnected / disarmed: nothing can be written, reason visible
    {
        Rig r;
        r.sample(2);   // ignored: not connected
        check("disconnected: Apply, Level and Drive disabled",
              !r.button("Apply")->isEnabled() && !r.button("Level")->isEnabled() && !r.button("Drive")->isEnabled());
        check("disconnected: Shadow disabled (no link)", !r.button("Shadow")->isEnabled());
        r.view.setConnected(true);
        r.sample(0);
        r.readBack(0);
        check("DISARMED: entry disabled with the state named", !r.button("Apply")->isEnabled() && r.hasText("DISARMED"));
        r.button("Apply")->click();
        r.button("Level")->click();
        check("DISARMED: clicks write nothing", r.writes.isEmpty());
        check("DISARMED: Drive disabled", !r.button("Drive")->isEnabled());
    }

    // 2. ARMED: Apply writes three words, confirmed only by a FRESH read-back
    {
        Rig r;
        r.armed();
        check("ARMED + read-back: entry and Drive enabled", r.button("Apply")->isEnabled() && r.button("Drive")->isEnabled());
        r.spin(0)->setValue(10.0);
        r.spin(1)->setValue(-5.0);
        r.button("Apply")->click();
        check("Apply: roll, pitch, yaw(-1 = hold) written in that order",
              r.writes.size() == 3 && r.writes[0] == qMakePair(QString("CAL_ctrlAttSp_0"), 10.0)
              && r.writes[1] == qMakePair(QString("CAL_ctrlAttSp_1"), -5.0)
              && r.writes[2] == qMakePair(QString("CAL_ctrlAttSp_2"), -1.0));
        check("Apply: shows pending, not the typed value, and locks the entry",
              r.hasText("pending...") && !r.button("Apply")->isEnabled());
        r.readBack(0, 0, 0, -1, 0, 30, /*fresh=*/false);
        check("stale read-back does not confirm", r.hasText("pending..."));
        r.readBack(0, 10, -5, -1);
        check("fresh read-back confirms: 'in force' shows the read-back",
              !r.hasText("pending...") && r.hasText("in force: 10.0 deg") && r.hasText("in force: -5.0 deg")
              && r.hasText("in force: hold") && r.button("Apply")->isEnabled());
    }

    // 3. gates and clamps are explained, never silent
    {
        Rig r;
        r.armed();
        r.spin(0)->setValue(45.0);   // firmware limit 30
        r.button("Apply")->click();
        check("roll above the tilt limit: nothing sent, message names the limit",
              r.writes.isEmpty() && r.bannerVisibleWith("tilt limit of +-30.0"));
        r.spin(0)->setValue(20.0);
        r.button("Apply")->click();
        check("within the limit: sent", r.writes.size() == 3);
        r.readBack(0, 15, 0, -1);   // firmware clamped
        check("read-back differs from the request: reported",
              r.bannerVisibleWith("not in force as typed") && r.hasText("in force: 15.0 deg"));
    }

    // 4. Level, explicit heading
    {
        Rig r;
        r.armed();
        r.spin(0)->setValue(12.0);
        r.button("Level")->click();
        check("Level writes 0 / 0 / -1",
              r.writes.size() == 3 && r.writes[0].second == 0.0 && r.writes[1].second == 0.0 && r.writes[2].second == -1.0);
        Rig q;
        q.armed();
        QCheckBox *hold = q.view.findChild<QCheckBox *>();
        hold->setChecked(false);
        q.spin(2)->setValue(270.0);
        q.button("Apply")->click();
        check("explicit heading 270 written as 270", q.writes.size() == 3 && q.writes[2].second == 270.0);
    }

    // 5. Drive: confirmation, read-back, firmware refusal
    {
        Rig r;
        r.armed();
        answerDialog(false);
        r.button("Drive")->click();
        check("Drive declined: nothing written", r.writes.isEmpty());
        answerDialog(true);
        r.button("Drive")->click();
        check("Drive confirmed: CAL_ctrlMode = 1 written", r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlMode"), 1.0));
        check("Drive pending: mode label says pending, not DRIVE", r.hasText("CAL_ctrlMode): pending"));
        r.readBack(1);
        check("fresh read-back 1: label DRIVE, Drive button checked", r.hasText("CAL_ctrlMode): DRIVE") && r.button("Drive")->isChecked());
    }
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        r.readBack(0);   // firmware refused
        check("Drive refused by the firmware: reported, label stays SHADOW",
              r.bannerVisibleWith("Drive was not accepted") && r.hasText("CAL_ctrlMode): SHADOW"));
    }

    // 6. Shadow is always available with a link and writes mode 0
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        r.readBack(1);
        r.writes.clear();
        check("driving: Shadow enabled", r.button("Shadow")->isEnabled());
        r.button("Shadow")->click();
        check("Shadow writes CAL_ctrlMode = 0", r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlMode"), 0.0));
        r.readBack(0);
        check("Shadow confirmed without a drop notice", r.hasText("CAL_ctrlMode): SHADOW") && !r.bannerVisibleWith("went back"));
    }

    // 7. manual throttle wins: Drive refused with the reason
    {
        Rig r;
        r.armed();
        QMap<QString, quint32> mv;
        mv["CAL_motorManual"] = 1;
        r.view.onMotorCharsRead(mv, true);
        check("manual ON: Drive disabled, reason shown", !r.button("Drive")->isEnabled() && r.hasText("Manual throttle is ON"));
    }

    // 8. trips and drops
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2, 1, 0);
        r.sample(2, 1 | 2, 0);          // nav estimate invalid
        r.sample(2, 0, 1, 0.0f, 0.0f, 2);   // trip counted, bits gone again; firmware latched reason 2
        check("trip: banner names the trip and the fault bit seen",
              r.bannerVisibleWith("dropped the controller to SHADOW") && r.bannerVisibleWith("navigation estimate invalid"));
        check("trip: counter shown", r.hasText("Trips since boot: 1"));
        r.readBack(0);
        check("trip: the mode read-back drop adds no second notice", !r.bannerVisibleWith("went back"));
    }
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(0);                    // DISARM
        check("leaving ARMED: read-back requested at once, entry disabled",
              r.readBacks > 0 && !r.button("Apply")->isEnabled());
        r.readBack(0);
        check("drop on disarm explained", r.bannerVisibleWith("left ARMED"));
    }

    // 8b. fw 1.19.33: CtrlMode at DAQ rate, CtrlTripReason, thrust only while ARMED
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        r.readBack(1);
        r.curMode = 0;                  // the board drops the mode; no cal read-back yet
        r.sample(2, 8, 1, 0.0f, 0.0f, 8);
        check("DAQ CtrlMode 0: mode label SHADOW at sample rate, reason from CtrlTripReason",
              r.hasText("CAL_ctrlMode): SHADOW") && r.bannerVisibleWith("flight core silent"));
        check("status bit 8 decoded", r.hasText("flight core silent"));
    }
    {
        Rig r;
        r.view.setConnected(true);
        r.sample(0);
        r.readBack(0);
        check("DISARMED: thrust entry disabled with the reason",
              !r.button("Set")->isEnabled() && r.hasText("keeps thrust only while ARMED"));
        r.button("Set")->click();
        check("DISARMED: Set thrust writes nothing", r.writes.isEmpty());
    }
    {
        Rig r;
        r.armed();
        check("ARMED: thrust entry enabled", r.button("Set")->isEnabled());
        r.button("Set")->click();       // 0 N is the normal start
        check("thrust 0 written", r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlThrustN"), 0.0));
        r.readBack(0, 0, 0, -1, 0);
        check("thrust confirmed by read-back", !r.hasText("pending...") && r.hasText("in force: 0.00 N"));
        r.readBack(0, 0, 0, -1, 4.0);   // raised by someone else / earlier
        r.sample(0);
        r.readBack(0, 0, 0, -1, 0);     // disarm reset it
        check("thrust reset by the firmware is reported, not an error",
              r.bannerVisibleWith("Thrust was reset from 4.00 N to 0"));
    }

    // 9. stale link: entry disabled, numbers greyed, Shadow still there
    {
        Rig r;
        r.armed();
        r.sample(2, 0, 0, 3.5f, 3.5f);
        check("live: setpoint and actual shown", r.hasText("+3.50"));
        wait(2200);
        check("stale: entry disabled, STALE shown, numbers dashed",
              !r.button("Apply")->isEnabled() && r.hasText("STALE") && !r.hasText("+3.50"));
        check("stale: Shadow still reachable", r.button("Shadow")->isEnabled() || r.button("Shadow")->isChecked());
    }

    // 10. an unconfirmed write is given up, with a message
    {
        Rig r;
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        wait(1700);
        r.sample(2);
        check("unconfirmed Drive: notice, mode shown is the DAQ CtrlMode truth (shadow)",
              r.hasText("CAL_ctrlMode): SHADOW") && r.bannerVisibleWith("not confirmed"));
    }

    // 12. height hold: interlocks, each with its reason
    {
        Rig r;
        r.handThrust = 11.8;
        r.view.setConnected(true);
        r.sample(0);
        r.readBack(0);
        check("height: DISARMED -> Height hold disabled, reason names ARMED",
              !r.button("Height hold")->isEnabled() && r.hasText("Height hold needs the vehicle ARMED"));
        r.button("Height hold")->click();
        check("height: disabled click writes nothing", r.writes.isEmpty());
        r.sample(2);
        r.readBack(0);
        check("height: ARMED but SHADOW -> disabled, reason names DRIVE",
              !r.button("Height hold")->isEnabled() && r.hasText("needs the controller in DRIVE"));
        check("height: setpoint entry and nudges disabled while not engaged",
              !r.buttonN("Set", 1)->isEnabled() && !r.button("+0.1")->isEnabled() && !r.button("-0.1")->isEnabled()
              && !r.spin(4)->isEnabled());
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        check("height: ARMED + DRIVE + steady hover + typed thrust near hover -> Height hold enabled",
              r.button("Height hold")->isEnabled());
        r.vertOk = 0;
        r.sample(2);
        check("height: NavVerticalOk 0 -> disabled with the reason",
              !r.button("Height hold")->isEnabled() && r.hasText("NavVerticalOk = 0"));
        r.vertOk = 1;
        r.sample(2);
        QMap<QString, quint32> mv;
        mv["CAL_motorManual"] = 1;
        r.view.onMotorCharsRead(mv, true);
        check("height: manual throttle ON -> disabled with the reason",
              !r.button("Height hold")->isEnabled() && r.hasText("Manual throttle is ON in the Motors tab"));
    }
    {
        Rig r;                      // thrust band (GUI 18 %), from the hover read-back
        r.handThrust = 0.0;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        check("height: typed thrust 0 N -> refused live, with the numbers and the band",
              !r.button("Height hold")->isEnabled() && r.hasText("set the typed thrust to about 11.8 N first")
              && r.hasText("9.7 .. 13.9 N"));
        r.writes.clear();
        r.button("Height hold")->click();
        check("height: refused engage writes nothing", r.writes.isEmpty());
        for (const double th : { 11.8, 13.9, 9.7 }) {
            r.handThrust = th;
            r.readBack(1);
            check(qPrintable(QString("height: typed thrust %1 N inside the band -> enabled").arg(th)),
                  r.button("Height hold")->isEnabled());
        }
        for (const double th : { 14.0, 9.6 }) {
            r.handThrust = th;
            r.readBack(1);
            check(qPrintable(QString("height: typed thrust %1 N outside the band -> disabled").arg(th)),
                  !r.button("Height hold")->isEnabled());
        }
        r.hoverWord = 5.0;          // outside the accepted 8..16 N: 11.8 N is assumed, and said
        r.handThrust = 0.0;
        r.readBack(1);
        check("height: hover word outside 8..16 -> 11.8 N assumed for the band and the reason says so",
              !r.button("Height hold")->isEnabled() && r.hasText("11.8 N is assumed"));
    }
    {
        Rig r;                      // tilt (roll / pitch of the stream, deg) and vertical speed (NavVelDown, m/s)
        r.handThrust = 11.0;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2, 0, 0, 30.0f);
        check("height: roll 30 deg: 11.0 N x 0.87 = 9.5 N is outside -> disabled, reason names the tilt",
              !r.button("Height hold")->isEnabled() && r.hasText("x tilt 0.87"));
        r.handThrust = 11.8;
        r.readBack(1);
        check("height: roll 30 deg: 11.8 N x 0.87 = 10.2 N is inside -> enabled", r.button("Height hold")->isEnabled());
        r.pitch = 60.0f;            // cos 30 x cos 60 = 0.43, floored at 0.7: 11.8 x 0.7 = 8.3 N outside
        r.sample(2, 0, 0, 30.0f);
        check("height: tilt is floored at 0.7 like the firmware (8.3 N outside)",
              !r.button("Height hold")->isEnabled() && r.hasText("x tilt 0.70"));
        r.pitch = 0.0f;
        r.velDown = 0.26f;
        r.sample(2, 0, 0, 30.0f);
        check("height: vertical speed 0.26 m/s -> disabled, 'steady hover' and the limit named",
              !r.button("Height hold")->isEnabled() && r.hasText("above 0.25 m/s") && r.hasText("steady hover"));
        r.velDown = -0.3f;
        r.sample(2, 0, 0, 30.0f);
        check("height: climbing at 0.3 m/s is refused as well", !r.button("Height hold")->isEnabled());
        r.velDown = 0.25f;
        r.sample(2, 0, 0, 30.0f);
        check("height: 0.25 m/s is allowed", r.button("Height hold")->isEnabled());
        wait(700);                  // no new sample: roll / pitch / speed are older than 200 ms
        check("height: no sample younger than 200 ms -> disabled, 'waiting for roll / pitch'",
              !r.button("Height hold")->isEnabled() && r.hasText("Waiting for roll / pitch"));
    }
    {
        Rig r;                      // a pending CAL_ctrlThrustN write blocks the engage click
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.writes.clear();
        r.button("Set")->click();   // the typed-thrust Set: its read-back is outstanding
        check("height: pending thrust write -> Height hold disabled with the reason",
              !r.button("Height hold")->isEnabled() && r.hasText("read-back of the typed thrust"));
        r.button("Height hold")->click();
        check("height: the click is ignored (mode word not written)", r.nWrites("CAL_ctrlAltMode") == 0);
        r.readBack(1);
        check("height: after the read-back it is enabled again", r.button("Height hold")->isEnabled());
    }

    // 13. engage: request -> pending -> read-back; engaged = status value 64; a refusal is a notice
    {
        Rig r;
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.writes.clear();
        r.button("Height hold")->click();
        check("height: engage writes CAL_ctrlAltMode = 1 and nothing else",
              r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlAltMode"), 1.0));
        check("height: label says pending, typed thrust waits for the confirmation",
              r.hasText("CAL_ctrlAltMode): pending") && !r.button("Height hold")->isEnabled()
              && !r.button("Set")->isEnabled() && r.hasText("Waiting for the height request to be confirmed"));
        r.altMode = 1;
        r.readBack(1, 0, 0, -1, -1, 30, /*fresh=*/false);
        check("height: stale read-back does not confirm", r.hasText("CAL_ctrlAltMode): pending"));
        r.readBack(1);
        check("height: mode word 1 without value 64 is NOT 'engaged': defensive display, typed thrust still enabled",
              r.hasText("requested - not confirmed") && !r.hasText("ENGAGED (CtrlStatus value 64)") && r.button("Set")->isEnabled()
              && !r.hasText("engages by itself") && !r.hasText("waiting:"));
        check("height: setpoint entry stays disabled until value 64", !r.buttonN("Set", 1)->isEnabled());
        r.extraStatus = 64;
        r.sample(2, 1);
        check("height: status value 64 -> ENGAGED from the live status, typed thrust disabled",
              r.hasText("CAL_ctrlAltMode): ENGAGED (CtrlStatus value 64)") && r.hasText("Status: driving, height hold engaged")
              && !r.button("Set")->isEnabled() && r.buttonN("Set", 1)->isEnabled() && r.button("Height hold")->isChecked());
        r.burst();
        check("height: hand-over value shown while engaged", r.hasText("Hand-over thrust: 11.8 N"));
    }
    {
        Rig r;                      // refused: the firmware cleared the mode word (read-back 0), no value 32 seen
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.altMode = 0;
        r.readBack(1);
        check("refusal via read-back: 'Height hold refused:' with the values at the click, typed thrust stays",
              r.shown("Height hold refused:") && r.shown("Nothing changed - the typed thrust stays in force")
              && r.hasText("CAL_ctrlAltMode): BY HAND") && r.button("Set")->isEnabled());
        check("refusal: when nothing violated at the click it says so",
              r.hasText("no engage condition was violated at the click (typed thrust 11.8 N x tilt 1.00, hover 11.8 N"));
        r.sample(2);
        r.sample(2, 1);
        r.readBack(1);
        check("refusal: the notice stays (not wiped by later samples or read-backs)", r.shown("Height hold refused:"));
        r.button("Dismiss")->click();
        check("refusal: dismissable", !r.shown("Height hold refused:"));
    }
    {
        Rig r;                      // refused: value 32 in the PER-SAMPLE path only (a 300 ms flag the display feed can miss)
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.noteOnly(32);             // not shown by the 10 Hz display feed, only seen by the per-sample dispatch
        check("refusal via per-sample value 32: notice shown before any read-back, request closed",
              r.shown("Height hold refused:") && !r.hasText("CAL_ctrlAltMode): pending"));
        r.readBack(1);
        int n = 0;
        for (QLabel *l : r.view.findChildren<QLabel *>())
            if (!l->isHidden() && l->text().contains("Height hold refused:"))
                ++n;
        check("refusal: one notice, not two, when the read-back follows", n == 1);
        r.writes.clear();
        r.button("Height hold")->click();
        r.altMode = 1;
        r.readBack(1);
        r.extraStatus = 64;
        r.sample(2, 1);
        check("refusal: a later successful engagement replaces (hides) it", !r.shown("Height hold refused:"));
    }
    {
        Rig r;                      // value 32 without a recent request of ours is only a status text
        r.handThrust = 11.8;
        r.armed();
        r.sample(2, 32);
        check("value 32 without a request: no refusal notice, status text decodes it",
              !r.shown("Height hold refused:") && r.hasText("height hold request refused"));
    }

    // 14. setpoint entry and nudges
    {
        Rig r;
        r.inHold();
        r.spin(4)->setValue(0.5);
        r.buttonN("Set", 1)->click();
        check("height: Set writes CAL_ctrlAltSpM = 0.5",
              r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlAltSpM"), 0.5));
        check("height: setpoint pending, not the typed value", r.hasText("setpoint in force: pending"));
        r.button("+0.1")->click();
        check("height: a nudge click while a setpoint write is pending is ignored", r.writes.size() == 1);
        check("height: the panel says so next to the nudge buttons", r.hasText("A click while a setpoint write is pending is ignored"));
        r.altSp = 0.5;
        r.readBack(1);
        check("height: fresh read-back shows the setpoint in force", r.hasText("setpoint in force: 0.50 m"));
        r.writes.clear();
        r.spin(4)->setValue(2.0);   // stale typed text must not be what a nudge starts from
        r.button("+0.1")->click();
        check("height: +0.1 writes read-back + 0.1 = 0.6 (not the typed 2.0)",
              r.writes.size() == 1 && r.writes[0].first == "CAL_ctrlAltSpM" && std::fabs(r.writes[0].second - 0.6) < 1e-9);
        r.altSp = 0.6;
        r.readBack(1);
        r.writes.clear();
        r.button("-0.1")->click();
        check("height: -0.1 writes 0.5", r.writes.size() == 1 && std::fabs(r.writes[0].second - 0.5) < 1e-9);
        r.altSp = 3.0;              // at the upper A2L limit
        r.readBack(1);
        r.writes.clear();
        r.button("+0.1")->click();
        check("height: nudge at the limit sends nothing and says so",
              r.writes.isEmpty() && r.bannerVisibleWith("already at its limit"));
        check("height: spin range follows the A2L limits -2 .. 3",
              r.spin(4)->minimum() == -2.0 && r.spin(4)->maximum() == 3.0);
    }
    {
        Rig r;
        r.inHold();
        r.spin(4)->setValue(1.0);
        r.buttonN("Set", 1)->click();
        r.altSp = 0.0;              // firmware did not take it
        r.readBack(1);
        check("height: setpoint not in force as typed is reported, with the firmware rule",
              r.bannerVisibleWith("not in force") && r.bannerVisibleWith("zeroes it whenever CAL_ctrlAltMode is not 1"));
    }

    // 15. hand-over back to thrust by hand: two steps, the thrust first, from the mean of the last 200 ms
    {
        Rig r;
        r.inHold();
        r.thrCmd = 11.84f;
        r.burst();
        r.button("Thrust by hand")->click();
        check("hand-over step 1: only CAL_ctrlThrustN = 11.8 (mean, 0.1 N rounding) is written, mode untouched",
              r.writes.size() == 1 && r.writes[0].first == "CAL_ctrlThrustN" && std::fabs(r.writes[0].second - 11.8) < 1e-9);
        check("hand-over: label names the value being handed over", r.hasText("handing over 11.8 N"));
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over step 2: after the thrust read-back CAL_ctrlAltMode = 0 is written",
              r.writes.size() == 2 && r.writes[1] == qMakePair(QString("CAL_ctrlAltMode"), 0.0));
        r.altMode = 0;
        r.extraStatus = 0;
        r.readBack(1, 0, 0, -1, 11.8);
        r.sample(2);
        check("hand-over: fresh read-back 0 -> BY HAND, no reset notice",
              r.hasText("CAL_ctrlAltMode): BY HAND") && !r.bannerVisibleWith("ended"));
    }
    {
        Rig r;                      // one noisy sample does not decide: the value is the mean of the window
        r.inHold();
        r.thrCmd = 12.6f;
        r.sample(2);
        r.thrCmd = 11.8f;
        r.burst(5);
        r.button("Thrust by hand")->click();
        check("hand-over: a single outlier sample moves the mean by < 0.05 N (11.8 written, not 12.6)",
              r.writes.size() == 1 && std::fabs(r.writes[0].second - 11.8) < 1e-9);
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over: ... and does not make the drift check abort", r.nWrites("CAL_ctrlAltMode") == 1);
    }
    {
        Rig r;                      // the final mode-0 write is not confirmed in time
        r.inHold();
        r.button("Thrust by hand")->click();
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over: mode 0 written after the thrust confirmation", r.nWrites("CAL_ctrlAltMode") == 1);
        wait(1700);
        check("hand-over: unconfirmed mode-0 write -> notice that the mode is unknown",
              r.bannerVisibleWith("CAL_ctrlAltMode = 0 was not confirmed"));
    }
    {
        Rig r;                      // the thrust write is not confirmed in time
        r.inHold();
        r.button("Thrust by hand")->click();
        wait(1700);
        r.sample(2);
        check("hand-over unconfirmed: CAL_ctrlAltMode is NOT written, operator told, still in hold",
              r.nWrites("CAL_ctrlAltMode") == 0 && r.bannerVisibleWith("Not switched to thrust by hand")
              && r.bannerVisibleWith("Height hold stays in force"));
    }
    {
        Rig r;                      // read-back differs (clamped / reset)
        r.inHold();
        r.button("Thrust by hand")->click();
        r.readBack(1, 0, 0, -1, 0.0);
        check("hand-over: thrust read back differently -> aborted, mode never written",
              r.nWrites("CAL_ctrlAltMode") == 0 && r.bannerVisibleWith("Not switched to thrust by hand"));
    }
    {
        Rig r;                      // an OLD read-back must never confirm the hand-over
        r.inHold();
        r.button("Thrust by hand")->click();
        r.readBack(1, 0, 0, -1, 11.8, 30, /*fresh=*/false);   // carries exactly the awaited value, but is not fresh
        check("hand-over: a non-fresh read-back with the awaited value does NOT confirm (mode not written)",
              r.nWrites("CAL_ctrlAltMode") == 0 && r.hasText("handing over 11.8 N"));
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over: the fresh read-back then does", r.nWrites("CAL_ctrlAltMode") == 1);
    }
    {
        Rig r;                      // no usable CtrlThrustCmd: no blind hand-over
        r.inHold();
        r.thrCmd = std::nanf("");
        r.sample(2);
        check("hand-over: NaN CtrlThrustCmd -> button disabled with the reason",
              !r.button("Thrust by hand")->isEnabled() && r.hasText("No usable CtrlThrustCmd"));
    }
    {
        Rig r;                      // PC clock: the newest sample must be younger than 200 ms
        r.inHold();
        wait(700);                  // no new sample; the stale timer refreshes the controls at 500 ms
        check("hand-over: CtrlThrustCmd older than 200 ms -> refused with the age and the limit",
              !r.button("Thrust by hand")->isEnabled() && r.hasText("limit 200 ms"));
        r.writes.clear();
        r.button("Thrust by hand")->click();
        check("hand-over: refusal writes nothing", r.writes.isEmpty());
        r.burst();
        check("hand-over: fresh samples make it available again", r.button("Thrust by hand")->isEnabled());
    }
    {
        Rig r;                      // board clock: the same NavTickMs again is not a new sample
        r.inHold();
        r.tickStep = 0;
        wait(300);
        r.sample(2);                // repeats the board tick: age keeps growing although the PC receives data
        check("hand-over: samples with a repeating NavTickMs do not refresh the age -> refused",
              !r.button("Thrust by hand")->isEnabled() && r.hasText("limit 200 ms"));
    }
    {
        Rig r;                      // fewer than 5 samples in the last 200 ms of the board clock
        r.inHold();
        r.tick += 1000;             // the newest sample is 1 s ahead of everything before it
        r.sample(2);
        check("hand-over: fewer than 5 samples in the window -> refused with the reason",
              !r.button("Thrust by hand")->isEnabled() && r.hasText("Fewer than 5 CtrlThrustCmd samples in the last 200 ms"));
    }
    {
        Rig r;                      // the thrust moved by more than 0.5 N while the write was on its way: re-write
        r.inHold();
        r.button("Thrust by hand")->click();
        r.thrCmd = 12.4f;
        r.burst();
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over drift: moved by 0.6 N (> 0.5) -> the new mean 12.4 is written, mode NOT yet",
              r.nWrites("CAL_ctrlThrustN") == 2 && std::fabs(r.writes.last().second - 12.4) < 1e-9
              && r.nWrites("CAL_ctrlAltMode") == 0);
        r.readBack(1, 0, 0, -1, 12.4);
        check("hand-over drift: settled -> CAL_ctrlAltMode = 0 written after the second confirmation",
              r.nWrites("CAL_ctrlAltMode") == 1 && r.writes.last().first == "CAL_ctrlAltMode");
    }
    {
        Rig r;                      // 0.4 N is inside the 0.5 N threshold: no re-write
        r.inHold();
        r.button("Thrust by hand")->click();
        r.thrCmd = 12.2f;
        r.burst();
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over drift: 0.4 N is within the threshold -> straight to the mode write",
              r.nWrites("CAL_ctrlThrustN") == 1 && r.nWrites("CAL_ctrlAltMode") == 1);
    }
    {
        Rig r;                      // keeps drifting: three rounds, then abort + an explicit "switch anyway"
        r.inHold();
        r.button("Thrust by hand")->click();
        float t = 11.8f;
        for (int i = 0; i < 3; ++i) {
            t += 0.6f;
            r.thrCmd = t;
            r.burst();
            r.readBack(1, 0, 0, -1, r.writes.last().second);
        }
        check("hand-over drift: three thrust writes, then abort - the mode is never written",
              r.nWrites("CAL_ctrlThrustN") == 3 && r.nWrites("CAL_ctrlAltMode") == 0);
        check("hand-over drift: abort says what happened and that height hold stays",
              r.bannerVisibleWith("kept moving by more than 0.5 N during 3 attempts")
              && r.bannerVisibleWith("Height hold stays in force"));
        check("hand-over drift: a 'Switch anyway' button appears, its label carries no (stale) number",
              !r.button("Switch anyway")->isHidden() && r.button("Switch anyway")->text() == "Switch anyway (current thrust)");
        r.thrCmd = 15.0f;           // keeps moving: the value is taken at the click, and the forced switch must not check drift
        r.burst();
        r.button("Switch anyway")->click();
        check("switch anyway: writes the CURRENT mean 15.0 N (not the 13.6 N of the offer), mode not yet",
              r.nWrites("CAL_ctrlThrustN") == 4 && std::fabs(r.writes.last().second - 15.0) < 1e-9
              && r.nWrites("CAL_ctrlAltMode") == 0 && r.button("Switch anyway")->isHidden());
        r.readBack(1, 0, 0, -1, 15.0);
        check("switch anyway: after the read-back the mode is written without a drift check",
              r.nWrites("CAL_ctrlAltMode") == 1 && r.writes.last() == qMakePair(QString("CAL_ctrlAltMode"), 0.0));
    }
    {
        Rig r;                      // the offer is gone on any state change (disarm)
        r.inHold();
        r.button("Thrust by hand")->click();
        float t = 11.8f;
        for (int i = 0; i < 3; ++i) {
            t += 0.6f;
            r.thrCmd = t;
            r.burst();
            r.readBack(1, 0, 0, -1, r.writes.last().second);
        }
        const bool offered = !r.button("Switch anyway")->isHidden();
        r.extraStatus = 0;
        r.sample(0);
        check("switch anyway: offered after the abort, gone after a disarm", offered && r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;                      // ... and after 5 s (height hold itself lasts: samples and read-backs keep coming)
        r.inHold();
        r.button("Thrust by hand")->click();
        float t = 11.8f;
        for (int i = 0; i < 3; ++i) {
            t += 0.6f;
            r.thrCmd = t;
            r.burst();
            r.readBack(1, 0, 0, -1, r.writes.last().second);
        }
        const bool offered = !r.button("Switch anyway")->isHidden();
        for (int i = 0; i < 27; ++i) {
            wait(200);
            r.burst(2);
            r.readBack(1, 0, 0, -1, 11.8);
        }
        check("switch anyway: gone after 5 s while height hold is still in force",
              offered && r.button("Switch anyway")->isHidden() && r.hasText("CAL_ctrlAltMode): ENGAGED"));
    }
    {
        Rig r;                      // Shadow during the hand-over
        r.inHold();
        r.button("Thrust by hand")->click();
        r.button("Shadow")->click();
        r.altMode = 0;
        r.extraStatus = 0;
        r.readBack(0, 0, 0, -1, 11.8);
        wait(1700);
        r.sample(2);
        check("hand-over + Shadow: mode word never written, no 'stays in force', no 'not switched' notice",
              r.nWrites("CAL_ctrlAltMode") == 0 && !r.bannerVisibleWith("stays in force")
              && !r.bannerVisibleWith("Not switched"));
    }
    {
        Rig r;                      // disarm during the hand-over
        r.inHold();
        r.button("Thrust by hand")->click();
        r.extraStatus = 0;
        r.sample(0);
        r.altMode = 0;
        r.readBack(0, 0, 0, -1, 11.8);
        wait(1700);
        check("hand-over + disarm: mode word never written, no 'stays in force', no 'not switched' notice",
              r.nWrites("CAL_ctrlAltMode") == 0 && !r.bannerVisibleWith("stays in force")
              && !r.bannerVisibleWith("Not switched"));
    }
    {
        Rig r;                      // trip during the hand-over: the trip banner stays
        r.inHold();
        r.button("Thrust by hand")->click();
        r.curMode = 0;              // the board drops the mode
        r.extraStatus = 0;
        r.sample(2, 8, 1, 0.0f, 0.0f, 8);
        check("hand-over + trip: trip banner shown", r.bannerVisibleWith("dropped the controller to SHADOW"));
        r.altMode = 0;
        r.readBack(0, 0, 0, -1, 11.8);
        wait(1700);
        r.sample(2, 0, 1);
        check("hand-over + trip: banner not replaced, no 'stays in force', mode word never written",
              r.bannerVisibleWith("dropped the controller to SHADOW") && !r.bannerVisibleWith("stays in force")
              && !r.bannerVisibleWith("Not switched") && r.nWrites("CAL_ctrlAltMode") == 0);
    }

    // 16. the typed-thrust entry: closed while ENGAGED (value 64), open otherwise
    {
        Rig r;
        r.inHold();                 // engaged (status value 64)
        r.thrCmd = 12.34f;
        r.burst();
        check("thrust box engaged: entry and Set disabled, with the reason",
              !r.button("Set")->isEnabled() && !r.spin(3)->isEnabled()
              && r.hasText("Height hold is in force - thrust is set by the height controller; use Thrust by hand first"));
        r.writes.clear();
        r.button("Set")->click();
        check("thrust box engaged: Set writes nothing", r.writes.isEmpty());
        check("thrust box engaged: the typed word is shown as NOT in force, the real thrust as in force",
              r.hasText("hand value (not in force): 11.80 N") && r.hasText("in force: 12.34 N (CtrlThrustCmd)"));
        r.extraStatus = 0;
        r.sample(2);                // the mode word still reads 1, value 64 is gone
        check("thrust box with mode word 1 but no value 64: the hand word flies, entry enabled",
              r.button("Set")->isEnabled() && !r.hasText("hand value (not in force)") && r.hasText("in force: 11.80 N"));
    }

    // 17. Shadow from height hold, and a hold the firmware ends on its own
    {
        Rig r;
        r.inHold();
        r.button("Shadow")->click();
        r.altMode = 0;
        r.extraStatus = 0;
        r.readBack(0);
        r.sample(2);
        check("Shadow from height hold: 'Shadow: height hold cleared, motors get nothing', not 'ended by the firmware'",
              r.bannerVisibleWith("Shadow: height hold cleared, motors get nothing") && !r.bannerVisibleWith("ended by the firmware")
              && r.hasText("CAL_ctrlAltMode): BY HAND") && r.hasText("CAL_ctrlMode): SHADOW"));
    }
    {
        Rig r;                      // mode word 1 -> 0 although value 64 was never seen
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.altMode = 1;
        r.readBack(1);
        r.altMode = 0;
        r.readBack(1);
        r.sample(2);
        check("height: mode word 1 -> 0 without value 64 ever seen: refusal wording, not 'ended by the firmware'",
              r.bannerVisibleWith("Height hold was not engaged (request refused or cleared by the firmware). The typed thrust "
                                  "stays in force.") && !r.bannerVisibleWith("ended by the firmware")
              && r.hasText("CAL_ctrlAltMode): BY HAND"));
    }
    {
        Rig r;
        r.inHold();
        r.sample(0);                // disarm
        r.altMode = 0;
        r.readBack(0);
        check("height: reset on disarm names the state", r.bannerVisibleWith("Height hold ended: the vehicle left ARMED"));
    }


    // 23. the third review's probes
    {
        Rig r;                      // P1: per-sample 32, then a read-back that still says 1, then 0
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.noteOnly(32);
        r.altMode = 1;
        r.readBack(1);              // lands inside the firmware's window before it clears the word
        check("P1: the read-back that still says 1 does not show 'requested - not confirmed'",
              !r.hasText("requested - not confirmed") && r.shown("Height hold refused:"));
        r.altMode = 0;
        r.readBack(1);
        check("P1: ... and the 1 -> 0 afterwards adds no 'ended by the firmware' (refusal notice only)",
              !r.bannerVisibleWith("ended by the firmware") && !r.hasText("requested - not confirmed")
              && !r.bannerVisibleWith("LOST") && r.shown("Height hold refused:") && r.hasText("CAL_ctrlAltMode): BY HAND"));
    }
    {
        Rig r;                      // P2: engaged, then the stream stalls for 1.8 s
        r.inHold();
        wait(1800);
        r.readBack(1);              // the 2 Hz read-back still arrives and says 1
        check("P2: stale stream while engaged: mode, thrust, hover, setpoint and height read 'unknown (data stale)'",
              r.hasText("Height mode (CAL_ctrlAltMode): unknown (data stale)") && r.hasText("in force: unknown (data stale)")
              && r.hasText("setpoint in force: unknown (data stale)"));
        int unknown = 0;
        for (QLabel *l : r.view.findChildren<QLabel *>())
            if (l->text() == "unknown (data stale)")
                ++unknown;
        check("P2: height error, climb rate, thrust and hover cells all say so (4 cells)", unknown >= 4);
        check("P2: nothing claims the typed thrust is in force",
              !r.hasText("in force: 11.80") && !r.hasText("requested - not confirmed") && !r.hasText("BY HAND")
              && !r.hasText("ENGAGED (CtrlStatus") && r.hasText("hand value (not in force): 11.80 N"));
        check("P2: typed thrust stays locked (last known state engaged), reason says so; hand-over refused for lack of samples",
              !r.button("Set")->isEnabled() && r.hasText("height hold was engaged at the last sample")
              && !r.button("Thrust by hand")->isEnabled() && r.hasText("No live data (stale): the thrust to hand over is not known"));
        check("P2: Shadow stays available", r.button("Shadow")->isEnabled());
        r.burst();
        check("P2: data back -> engaged again", r.hasText("CAL_ctrlAltMode): ENGAGED") && r.hasText("in force: 11.80 N (CtrlThrustCmd)"));
    }
    {
        Rig r;                      // P3: engaged, then 64 disappears with 32 appearing and the mode word reading 0
        r.inHold();
        r.extraStatus = 0;
        r.sample(2, 32);
        check("P3: one sample without value 64 is not yet LOST", !r.bannerVisibleWith("LOST"));
        r.sample(2, 32);
        check("P3: 'Height hold LOST - the typed thrust is in force now: 11.8 N'",
              r.bannerVisibleWith("Height hold LOST - the typed thrust is in force now: 11.8 N"));
        check("P3: typed entry enabled within one display tick", r.button("Set")->isEnabled() && r.spin(3)->isEnabled());
        r.altMode = 0;
        r.readBack(1);
        check("P3: the later 1 -> 0 read-back adds no second notice; not a refusal either",
              r.bannerVisibleWith("LOST") && !r.bannerVisibleWith("ended by the firmware") && !r.shown("Height hold refused:"));
    }
    {
        Rig r;                      // a disarm / trip is not a LOST hold
        r.inHold();
        r.extraStatus = 0;
        r.sample(0);
        check("no LOST on a disarm (value 64 goes with the state)", !r.bannerVisibleWith("LOST"));
        Rig q;
        q.inHold();
        q.curMode = 0;
        q.extraStatus = 0;
        q.sample(2, 8, 1, 0.0f, 0.0f, 8);
        check("no LOST on a trip: the trip banner stays", !q.bannerVisibleWith("LOST") && q.bannerVisibleWith("dropped the controller"));
        Rig u;
        u.inHold();
        u.button("Shadow")->click();
        u.extraStatus = 0;
        u.sample(2);
        check("no LOST after the operator's Shadow", !u.bannerVisibleWith("LOST"));
    }
    {
        Rig r;                      // an old value-32 flag must not refuse a NEW request
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.noteOnly(32);
        r.button("Dismiss")->click();
        r.altMode = 0;
        r.readBack(1);
        wait(30);
        r.button("Height hold")->click();       // second request inside the tail of the first refusal
        r.noteOnly(32);                         // the same flag, still set (no new onset)
        check("second request: the old value-32 flag does not refuse it (still pending, no notice)",
              !r.shown("Height hold refused:") && r.hasText("CAL_ctrlAltMode): pending"));
    }
    {
        Rig r;                      // hover latch: refreshed from the read-back right after engagement
        r.handThrust = 11.8;
        r.armed();
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.altMode = 1;
        r.readBack(1);
        const int before = r.readBacks;
        r.hoverWord = 12.5;
        r.extraStatus = 64;
        r.burst(3);
        check("hover latch: a fresh read-back is requested when value 64 first appears", r.readBacks > before);
        r.readBack(1);
        r.hoverWord = 14.0;
        r.readBack(1);
        check("hover latch: takes the newest read-back (12.50), and later word changes do not move it",
              r.hasText("12.50 (latched)") && !r.hasText("14.00"));
    }

    {
        Rig r;                      // a 64 that flickers is not a lost hold; one that returns takes the notice back
        r.inHold();
        r.extraStatus = 0;
        r.sample(2);
        r.extraStatus = 64;
        r.sample(2);
        check("one sample without value 64, then 64 again: no LOST", !r.bannerVisibleWith("LOST"));
        r.extraStatus = 0;
        r.sample(2);
        r.sample(2);
        const bool up = r.bannerVisibleWith("LOST");
        r.extraStatus = 64;
        r.sample(2);
        check("LOST posted after two samples, taken back when 64 returns", up && !r.bannerVisibleWith("LOST"));
    }
    {
        Rig r;                      // stale stream, the firmware trips: read-backs go to 0 (mode, AltMode, thrust)
        r.inHold();
        wait(1800);
        r.altMode = 0;
        r.readBack(0, 0, 0, -1, 0.0);
        check("stale + read-backs AltMode 0 / CAL_ctrlMode 0 / thrust 0: 'Controller is in SHADOW', never 'in force'",
              r.bannerVisibleWith("Controller is in SHADOW - motors get nothing") && !r.hasText("typed thrust is in force")
              && !r.hasText("stays in force"));
        Rig q;                      // stale stream, only the height word returns to 0: no claim at all
        q.inHold();
        wait(1800);
        q.altMode = 0;
        q.readBack(1);
        check("stale + only AltMode 0: no notice claims anything is in force",
              !q.hasText("typed thrust is in force") && !q.bannerVisibleWith("stays in force")
              && !q.bannerVisibleWith("ended by the firmware"));
    }

    // 24. "Switch anyway": the value is taken at the click and the offer follows the state
    {
        Rig r;
        driftAbort(r);
        wait(700);                  // no fresh samples: the offer is still there (engaged, not stale), the click refuses
        const int thrustWrites = r.nWrites("CAL_ctrlThrustN");
        const bool offered = !r.button("Switch anyway")->isHidden();
        r.button("Switch anyway")->click();
        check("switch anyway without fresh samples: refused with a message, nothing written",
              offered && r.nWrites("CAL_ctrlThrustN") == thrustWrites && r.bannerVisibleWith("Not switched to thrust by hand")
              && r.bannerVisibleWith("limit 200 ms") && r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        const bool offered = !r.button("Switch anyway")->isHidden();
        wait(2100);                 // the stream stalls: the offer goes (the 500 ms stale timer refreshes it)
        check("switch anyway: cleared when the data goes stale", offered && r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        r.extraStatus = 0;
        r.sample(2);
        check("switch anyway: cleared when value 64 disappears", r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        r.curMode = 0;
        r.extraStatus = 0;
        r.sample(2, 8, 1, 0.0f, 0.0f, 8);
        check("switch anyway: cleared on a trip", r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        r.button("Shadow")->click();
        check("switch anyway: cleared on Shadow", r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        r.curMode = 0;              // the controller leaves Drive (CtrlMode 0 in the stream)
        r.sample(2);
        check("switch anyway: cleared when the controller leaves Drive", r.button("Switch anyway")->isHidden());
    }
    {
        Rig r;
        driftAbort(r);
        r.sample(2, 16);            // value 16: frozen estimate - the offer stays, it is the right thing to do
        const bool kept = !r.button("Switch anyway")->isHidden();
        r.thrCmd = 14.0f;
        r.burst();
        r.button("Switch anyway")->click();
        check("switch anyway: kept when value 16 appears, and then writes the CURRENT mean 14.0 N",
              kept && r.nWrites("CAL_ctrlThrustN") == 4 && std::fabs(r.writes.last().second - 14.0) < 1e-9);
    }

    // 18. read-outs, hover latch and the status-value-16 warning
    {
        Rig r;
        r.inHold();
        r.posDown = 5.2f; r.spDown = 5.0f; r.velDown = -0.3f; r.thrCmd = 12.34f;
        r.sample(2);
        check("height read-outs: error +0.20 (positive = too low), climb +0.30, thrust 12.34, hover latched 11.80, NavVerticalOk valid",
              r.hasText("+0.20") && r.hasText("+0.30") && r.hasText("12.34") && r.hasText("11.80 (latched)") && r.hasText("1 (valid)"));
        r.readBack(1);              // the read-back requested at engagement (hover still 11.8)
        r.hoverWord = 14.0;
        r.readBack(1);
        check("hover cell: while engaged it keeps the value latched at engagement, not the live word",
              r.hasText("11.80 (latched)") && !r.hasText("14.00"));
        check("height read-outs: gains from read-back", r.hasText("Kp 2.70 N/m  Kd 2.50 N/(m/s)  Ki 0.50 N/(m s)"));
        auto warnShown = [&]() {
            for (QLabel *l : r.view.findChildren<QLabel *>())
                if (!l->isHidden() && l->text().contains("Height estimate invalid - thrust frozen"))
                    return true;
            return false;
        };
        check("value 16 clear: no warning line", !warnShown());
        r.sample(2, 1 | 16);
        check("value 16 set: warning line shown, worded as 'CtrlStatus value 16'",
              warnShown() && r.hasText("CtrlStatus value 16") && !r.hasText("bit 16"));
        check("value 16 set: not a trip banner", !r.bannerVisibleWith("Height estimate") && !r.bannerVisibleWith("dropped"));
        check("value 16 set: status text decodes it", r.hasText("height estimate invalid, thrust frozen"));
        r.sample(2, 1);
        check("value 16 cleared: warning gone", !warnShown());
        r.extraStatus = 0;
        r.sample(2);
        check("not engaged: height error is dashed (no 0.00 / +0.20 without a target), hover shows the live word",
              !r.hasText("+0.20") && r.hasText("14.00") && !r.hasText("(latched)"));
        r.posDown = std::nanf("");
        r.sample(2);
        check("NaN NavPosDown: no crash, error dashed", !r.hasText("+0.20"));
        r.hoverWord = 5.0;
        r.readBack(1);
        check("hover word outside 8..16: the read-out shows the value in force (11.80 assumed)", r.hasText("11.80 (assumed)"));
    }

    // 19. an A2L without the height names: the group says so and stays inert
    {
        Rig r(false);
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
        check("Drive dialog without the height names: no height text", !g_dialogText.contains("Height mode after this"));
        r.readBack(1);
        r.sample(2);
        check("no height names: Height hold / Thrust by hand / Set / nudges all disabled",
              !r.button("Height hold")->isEnabled() && !r.button("Thrust by hand")->isEnabled()
              && !r.buttonN("Set", 1)->isEnabled() && !r.button("+0.1")->isEnabled());
        check("no height names: says what is missing and which firmware",
              r.hasText("CAL_ctrlAltMode") && r.hasText("needs fw 1.19.38"));
        check("no height names: the rest of the panel is unchanged (Apply, Shadow, thrust Set)",
              r.button("Apply")->isEnabled() && r.button("Shadow")->isEnabled() && r.button("Set")->isEnabled());
        r.button("Height hold")->click();
        r.button("+0.1")->click();
        check("no height names: clicks write nothing height-related",
              r.nWrites("CAL_ctrlAltMode") == 0 && r.nWrites("CAL_ctrlAltSpM") == 0);
    }

    // 20. the Drive confirmation names the height mode that will be in force
    {
        Rig r;
        r.armed();
        g_dialogText.clear();
        answerDialog(false);
        r.button("Drive")->click();
        check("Drive dialog: states 'Height mode after this: BY HAND', the steady-hover condition and the band",
              g_dialogText.contains("Height mode after this: BY HAND") && g_dialogText.contains("9.7 .. 13.9 N")
              && g_dialogText.contains("clears it on every Shadow") && g_dialogText.contains("0.25 m/s")
              && !g_dialogText.contains("engages by itself"));
    }

    // 21. the REAL firmware A2L (found relative to the source dir, not the working directory); CI has none: skipped
    {
        const QStringList cands = {
            qEnvironmentVariable("AURIX_A2L"),
            QString::fromLatin1(AURIXGUI_SOURCE_DIR) + "/../AurixTricore/docs/AurixTricore.a2l",
            QCoreApplication::applicationDirPath() + "/../../AurixTricore/docs/AurixTricore.a2l",
        };
        QString path;
        for (const QString &c : cands)
            if (!c.isEmpty() && QFileInfo::exists(c)) {
                path = c;
                break;
            }
        if (path.isEmpty()) {
            std::printf("[SKIP] real A2L: AurixTricore/docs/AurixTricore.a2l not found next to the source dir (set AURIX_A2L)\n");
        } else {
            const QVector<A2lChar> chars = A2lModel::parseFile(path);
            const QVector<A2lMeas> meas = A2lModel::parseMeasurements(path);
            auto fc = [&](const char *n) -> const A2lChar * {
                for (const A2lChar &c : chars) if (c.name == QLatin1String(n)) return &c;
                return nullptr;
            };
            auto fm = [&](const char *n) -> const A2lMeas * {
                for (const A2lMeas &m : meas) if (m.name == QLatin1String(n)) return &m;
                return nullptr;
            };
            QStringList missing;
            for (const char *n : { "CAL_ctrlAltMode", "CAL_ctrlAltSpM", "CAL_ctrlAltKp", "CAL_ctrlAltKd", "CAL_ctrlAltKi",
                                   "CAL_ctrlHoverN", "CAL_ctrlThrustN" })
                if (!fc(n)) missing << n;
            for (const char *n : { "CtrlThrustCmd", "CtrlAltSpDown", "NavPosDown", "NavVelDown", "NavVerticalOk", "CtrlStatus",
                                   "AttRoll", "AttPitch" })
                if (!fm(n)) missing << n;
            if (!missing.isEmpty()) {
                std::printf("[SKIP] real A2L %s lacks: %s (firmware height hold not in this A2L yet)\n",
                            qPrintable(path), qPrintable(missing.join(", ")));
            } else {
                check("real A2L: CAL_ctrlAltMode uint32, CAL_ctrlAltSpM float32 limits -2 .. 3",
                      fc("CAL_ctrlAltMode")->type == A2lType::Uint32 && fc("CAL_ctrlAltSpM")->type == A2lType::Float32
                      && fc("CAL_ctrlAltSpM")->lo == -2.0 && fc("CAL_ctrlAltSpM")->hi == 3.0);
                check("real A2L: CAL_ctrlAltKp/Kd/Ki float32",
                      fc("CAL_ctrlAltKp")->type == A2lType::Float32 && fc("CAL_ctrlAltKd")->type == A2lType::Float32
                      && fc("CAL_ctrlAltKi")->type == A2lType::Float32);
                check("real A2L: CAL_ctrlHoverN float32 limits 8 .. 16 (the band the GUI computes from)",
                      fc("CAL_ctrlHoverN")->type == A2lType::Float32 && fc("CAL_ctrlHoverN")->lo == kCtrlHoverMin
                      && fc("CAL_ctrlHoverN")->hi == kCtrlHoverMax);
                check("real A2L: CtrlThrustCmd / CtrlAltSpDown / NavPosDown / NavVelDown float32, AttRoll / AttPitch present",
                      fm("CtrlThrustCmd")->type == A2lType::Float32 && fm("CtrlAltSpDown")->type == A2lType::Float32
                      && fm("NavPosDown")->type == A2lType::Float32 && fm("NavVelDown")->type == A2lType::Float32);
                CtrlView real;
                real.setAvailable(meas);
                real.setCharsAvailable(chars);
                bool inert = false;
                for (QLabel *l : real.findChildren<QLabel *>())
                    if (l->text().contains("Height hold is not part of the loaded A2L"))
                        inert = true;
                check("real A2L: the Height group resolves every name (not inert)", !inert);
            }
        }
    }

    // 22. the per-sample wiring: XcpPanel::onMeasurements must hand EVERY valid sample to CtrlView::noteSample
    // (the hand-over, the engage gate and the 300 ms refusal flag depend on it). XcpPanel needs a whole window
    // and a UDP socket, so this reads the source: deleting the call, or moving it under the 10 Hz display
    // branch, fails here.
    {
        QFile f(QString::fromLatin1(AURIXGUI_SOURCE_DIR) + "/xcppanel.cpp");
        bool ok = f.open(QIODevice::ReadOnly);
        check("wiring: xcppanel.cpp readable from the source dir", ok);
        if (ok) {
            const QString src = QString::fromUtf8(f.readAll());
            const int a = src.indexOf("void XcpPanel::onMeasurements(");
            const int b = a >= 0 ? src.indexOf("\nvoid XcpPanel::", a + 10) : -1;
            const QString body = (a >= 0 && b > a) ? src.mid(a, b - a) : QString();
            const int c = body.indexOf("m_ctrlView->noteSample(m)");
            check("wiring: onMeasurements calls m_ctrlView->noteSample(m)", c >= 0);
            if (c >= 0) {
                int depth = 0;
                for (int i = 0; i < c; ++i)
                    depth += (body[i] == QLatin1Char('{')) - (body[i] == QLatin1Char('}'));
                const QRegularExpression underShow(QStringLiteral("if \\(show\\)\\s*\\{?\\s*(if \\(m_ctrlView\\)\\s*)?$"));
                const int ls = body.lastIndexOf(QLatin1Char(0x0A), c) + 1;
                const bool live = body.mid(ls, c - ls).trimmed().isEmpty() || body.mid(ls, c - ls).trimmed() == QLatin1String("if (m_ctrlView)");
                check("wiring: the call is not commented out", live);
                check("wiring: the call is in the function body (not inside a block), after the validity check",
                      depth == 1 && c > body.indexOf("const bool show") && c > body.indexOf("if (!m.valid)"));
                check("wiring: the call is not under the 10 Hz display branch (if (show))",
                      !underShow.match(body.left(c)).hasMatch());
            }
        }
    }

    // 11. an A2L without the controller: inert, says why
    {
        CtrlView v;
        v.setAvailable({});
        v.setCharsAvailable({});
        v.setConnected(true);
        bool any = false;
        for (QPushButton *b : v.findChildren<QPushButton *>())
            any = any || b->isEnabled();
        check("no controller in the A2L: every button disabled", !any);
    }

    // Optional: CTRL_VIEW_SHOT=<file.png> renders a driving panel with a few seconds of
    // synthetic data (layout inspection without a board).
    if (const QByteArray shot = qgetenv("CTRL_VIEW_SHOT"); !shot.isEmpty()) {
        Rig r;
        r.armed();
        r.view.resize(1100, 520);
        r.view.show();
        for (int i = 0; i < 60; ++i) {
            const float t = float(i) * 0.1f;
            r.sample(2, 1, 0, 8.0f * std::sin(t), 5.0f);
            wait(5);
        }
        r.readBack(1, 5, 0, -1, 12.0);
        r.view.grab().save(QString::fromLocal8Bit(shot));
    }

    std::printf("%s\n", g_fail == 0 ? "[ctrl_view_selfcheck] PASS" : "[ctrl_view_selfcheck] FAIL");
    return g_fail == 0 ? 0 : 1;
}

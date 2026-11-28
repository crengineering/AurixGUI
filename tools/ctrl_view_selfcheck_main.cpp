// Headless widget-level self-check of the flight-controller panel (Attitude
// tab): CtrlView on the offscreen platform with a synthetic A2L and synthetic
// samples / read-backs. Asserts what it may and may not write, that the values
// shown are the read-back, and that trips / drops are reported. No XCP, no board.
// Built and run by build.bat and CI; any [FAIL] line = non-zero exit.
#include "ctrlview.h"

#include <QApplication>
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
          kOffThrCmd = 0x20, kOffSpDown = 0x24, kOffPosDown = 0x28, kOffVelDown = 0x2C, kOffVertOk = 0x30;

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

    explicit Rig(bool withHeight = true)
        : height(withHeight)
    {
        QVector<A2lMeas> meas;
        auto m = [&](const char *n, int off, A2lType t) {
            A2lMeas x; x.name = n; x.addr = kBase + quint32(off); x.type = t; meas.append(x);
        };
        m("EscMotorState", kOffState, A2lType::Uint8);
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
        qToLittleEndian<quint32>(status, b.data() + kOffStatus);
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
        XcpClient::Measurements mm;
        mm.blockBase = { kBase };
        mm.blockRaw = { b };
        view.feedSample(mm);
    }
    void readBack(double mode, double r = 0, double p = 0, double y = -1, double thrust = 0,
                  double tilt = 30, bool fresh = true)
    {
        curMode = mode != 0.0 ? 1u : 0u;
        QMap<QString, double> v;
        v["CAL_ctrlMode"] = mode;
        v["CAL_ctrlThrustN"] = thrust;
        v["CAL_ctrlTiltMaxDeg"] = tilt;
        v["CAL_ctrlRpmMin"] = 1300;
        if (height) {
            v["CAL_ctrlAltMode"] = altMode;
            v["CAL_ctrlAltSpM"] = altSp;
            v["CAL_ctrlAltKp"] = 2.7;
            v["CAL_ctrlAltKd"] = 2.5;
            v["CAL_ctrlAltKi"] = 0.5;
            v["CAL_ctrlHoverN"] = 11.8;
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
            if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
                box->button(QMessageBox::Yes)->click();
        });
    }
    // drive the rig into height hold: ARMED, Drive, vertical estimate ok, firmware reads mode 1
    void inHold()
    {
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
        sample(2);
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
        if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
            box->button(yes ? QMessageBox::Yes : QMessageBox::No)->click();
    });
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
        check("height: setpoint entry and nudges disabled while not in height hold",
              !r.buttonN("Set", 1)->isEnabled() && !r.button("+0.1")->isEnabled() && !r.button("-0.1")->isEnabled()
              && !r.spin(4)->isEnabled());
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        check("height: ARMED + DRIVE + NavVerticalOk -> Height hold enabled", r.button("Height hold")->isEnabled());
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

    // 13. engage: request -> pending -> confirmed only by a FRESH read-back
    {
        Rig r;
        r.view.setConnected(true);
        r.sample(2);
        r.readBack(0);
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.writes.clear();
        r.button("Height hold")->click();
        check("height: engage writes CAL_ctrlAltMode = 1 and nothing else",
              r.writes.size() == 1 && r.writes[0] == qMakePair(QString("CAL_ctrlAltMode"), 1.0));
        check("height: label says pending, not HEIGHT HOLD",
              r.hasText("CAL_ctrlAltMode): pending") && !r.button("Height hold")->isEnabled());
        r.altMode = 1;
        r.readBack(1, 0, 0, -1, 0, 30, /*fresh=*/false);
        check("height: stale read-back does not confirm", r.hasText("CAL_ctrlAltMode): pending"));
        r.readBack(1);
        check("height: fresh read-back -> HEIGHT HOLD, setpoint entry and nudges enabled",
              r.hasText("CAL_ctrlAltMode): HEIGHT HOLD") && r.button("Height hold")->isChecked()
              && r.buttonN("Set", 1)->isEnabled() && r.button("+0.1")->isEnabled() && r.spin(4)->isEnabled());
        check("height: hand-over value shown while in hold", r.hasText("Hand-over thrust: 11.8 N"));
    }
    {
        Rig r;                      // the firmware refuses (reads 0 back)
        r.view.setConnected(true);
        r.sample(2);
        r.readBack(0);
        r.answerDialogYes();
        r.button("Drive")->click();
        r.readBack(1);
        r.sample(2);
        r.button("Height hold")->click();
        r.altMode = 0;
        r.readBack(1);
        check("height: refusal reported, label stays BY HAND",
              r.bannerVisibleWith("Height hold was not accepted") && r.hasText("CAL_ctrlAltMode): BY HAND"));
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
        check("height: setpoint not in force as typed is reported", r.bannerVisibleWith("not in force"));
    }

    // 15. hand-over back to thrust by hand: two steps, the thrust first
    {
        Rig r;
        r.inHold();
        r.thrCmd = 11.84f;
        r.sample(2);
        r.button("Thrust by hand")->click();
        check("hand-over step 1: only CAL_ctrlThrustN = 11.8 (0.1 N rounding) is written, mode untouched",
              r.writes.size() == 1 && r.writes[0].first == "CAL_ctrlThrustN" && std::fabs(r.writes[0].second - 11.8) < 1e-9);
        check("hand-over: label names the value being handed over", r.hasText("handing over 11.8 N"));
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over step 2: after the thrust read-back CAL_ctrlAltMode = 0 is written",
              r.writes.size() == 2 && r.writes[1] == qMakePair(QString("CAL_ctrlAltMode"), 0.0));
        r.altMode = 0;
        r.readBack(1, 0, 0, -1, 11.8);
        check("hand-over: fresh read-back 0 -> BY HAND, no reset notice",
              r.hasText("CAL_ctrlAltMode): BY HAND") && !r.bannerVisibleWith("ended"));
    }
    {
        Rig r;                      // the thrust write is not confirmed in time
        r.inHold();
        r.button("Thrust by hand")->click();
        wait(1700);
        r.sample(2);
        check("hand-over unconfirmed: CAL_ctrlAltMode is NOT written, operator told, still in hold",
              r.nWrites("CAL_ctrlAltMode") == 0 && r.bannerVisibleWith("Not switched to thrust by hand"));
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
        Rig r;                      // no usable CtrlThrustCmd: no blind hand-over
        r.inHold();
        r.thrCmd = std::nanf("");
        r.sample(2);
        check("hand-over: NaN CtrlThrustCmd -> button disabled with the reason",
              !r.button("Thrust by hand")->isEnabled() && r.hasText("No usable CtrlThrustCmd"));
    }

    // 16. the firmware ends height hold on its own
    {
        Rig r;
        r.inHold();
        r.altMode = 0;
        r.readBack(1);
        check("height: firmware reset (armed, no request) reported",
              r.bannerVisibleWith("Height hold was ended by the firmware") && r.hasText("CAL_ctrlAltMode): BY HAND"));
    }
    {
        Rig r;
        r.inHold();
        r.sample(0);                // disarm
        r.altMode = 0;
        r.readBack(0);
        check("height: reset on disarm names the state", r.bannerVisibleWith("Height hold ended: the vehicle left ARMED"));
    }

    // 17. read-outs and the bit-16 warning
    {
        Rig r;
        r.inHold();
        r.posDown = 5.2f; r.spDown = 5.0f; r.velDown = -0.3f; r.thrCmd = 12.34f;
        r.sample(2);
        check("height read-outs: error +0.20 (positive = too low), climb +0.30, thrust 12.34, hover 11.80, NavVerticalOk valid",
              r.hasText("+0.20") && r.hasText("+0.30") && r.hasText("12.34") && r.hasText("11.80") && r.hasText("1 (valid)"));
        check("height read-outs: gains from read-back", r.hasText("Kp 2.70 N/m  Kd 2.50 N/(m/s)  Ki 0.50 N/(m s)"));
        auto warnShown = [&]() {
            for (QLabel *l : r.view.findChildren<QLabel *>())
                if (!l->isHidden() && l->text().contains("Height estimate invalid - thrust frozen"))
                    return true;
            return false;
        };
        check("bit 16 clear: no warning line", !warnShown());
        r.sample(2, 1 | 16);
        check("bit 16 set: warning line shown", warnShown());
        check("bit 16 set: not a trip banner", !r.bannerVisibleWith("Height estimate") && !r.bannerVisibleWith("dropped"));
        check("bit 16 set: status text decodes it", r.hasText("Status: driving, height estimate invalid, thrust frozen"));
        r.sample(2, 1);
        check("bit 16 cleared: warning gone", !warnShown());
        r.posDown = std::nanf("");
        r.sample(2);
        check("NaN NavPosDown: height error dashed, no crash", !r.hasText("+0.20"));
    }

    // 18. an A2L without the height names: the group says so and stays inert
    {
        Rig r(false);
        r.armed();
        answerDialog(true);
        r.button("Drive")->click();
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

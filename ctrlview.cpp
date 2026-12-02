#include "ctrlview.h"
#include "ctrlmath.h"
#include "motormath.h"
#include "plotwidget.h"

#include <QLabel>
#include <QPushButton>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QGridLayout>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QMessageBox>
#include <QKeyEvent>
#include <QFocusEvent>
#include <QLineEdit>
#include <QSignalBlocker>
#include <QFont>
#include <cmath>
#include <functional>

namespace {

constexpr int kStaleMs    = 1500;   // DAQ runs at 10 ms (fw >= 1.19.36) or 100 ms; >1.5 s without a sample = stale
constexpr int kCalStaleMs = 3000;   // CAL_ctrl* read-back polled at 2 Hz; >3 s old = unknown
constexpr int kConfirmMs  = 1500;   // an unconfirmed write is given up after this
constexpr double kPlotWindowS = 10.0;

const QColor kColLive(46, 158, 62);
const QColor kColGrey(127, 140, 141);
const QColor kColAmber(185, 119, 14);
const QColor kColRed(192, 57, 43);

int indexOfMeas(const QVector<A2lMeas> &meas, const QString &name)
{
    for (int i = 0; i < meas.size(); ++i)
        if (meas[i].name == name)
            return i;
    return -1;
}

const A2lChar *findChar(const QVector<A2lChar> &chars, const char *name)
{
    for (const A2lChar &c : chars)
        if (c.name == QLatin1String(name))
            return &c;
    return nullptr;
}

QString css(const QColor &c, bool bold = false)
{
    return QStringLiteral("QLabel { color: %1;%2 }").arg(c.name(), bold ? QStringLiteral(" font-weight: bold;") : QString());
}

// Entry field: commits ONLY on Enter/Return (then calls onEnter), never on
// focus-out or the wheel; same behaviour as the Motors tab's entry.
class EntrySpin : public QDoubleSpinBox
{
public:
    using QDoubleSpinBox::QDoubleSpinBox;
    std::function<void()> onEnter;
protected:
    void wheelEvent(QWheelEvent *e) override { e->ignore(); }
    void keyPressEvent(QKeyEvent *e) override
    {
        if (e->key() == Qt::Key_PageUp || e->key() == Qt::Key_PageDown) {
            e->accept();
            return;
        }
        QDoubleSpinBox::keyPressEvent(e);
        if ((e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) && onEnter)
            onEnter();
    }
    void focusOutEvent(QFocusEvent *e) override
    {
        lineEdit()->setText(prefix() + textFromValue(value()) + suffix());   // revert uncommitted text
        QDoubleSpinBox::focusOutEvent(e);
    }
};

} // namespace

CtrlView::CtrlView(QWidget *parent)
    : QWidget(parent)
{
    buildUi();

    for (QTimer *t : { &m_modeTimer, &m_spTimer, &m_thrTimer })
        t->setSingleShot(true);
    connect(&m_modeTimer, &QTimer::timeout, this, [this]() {
        if (m_modeReq < 0)
            return;
        setNotice(m_idxMode >= 0
                      ? tr("CAL_ctrlMode = %1 was not confirmed by read-back within 1.5 s - the mode shown is the CtrlMode measurement.").arg(m_modeReq)
                      : tr("CAL_ctrlMode = %1 was not confirmed by read-back within 1.5 s - the controller mode in force is unknown.").arg(m_modeReq));
        m_modeReq = -1;
        m_cal.remove(QStringLiteral("CAL_ctrlMode"));
        m_prevMode = -1;
        updateInForce();
        updateControls();
        emit readBackRequested();
    });
    connect(&m_spTimer, &QTimer::timeout, this, [this]() {
        if (!m_spPending)
            return;
        setNotice(tr("The attitude setpoint was not confirmed by read-back within 1.5 s - the setpoint in force is unknown."));
        m_spPending = false;
        updateInForce();
        updateControls();
        emit readBackRequested();
    });
    for (QTimer *t : { &m_altModeTimer, &m_altSpTimer, &m_forceTimer })
        t->setSingleShot(true);
    m_pcClock.start();
    connect(&m_forceTimer, &QTimer::timeout, this, [this]() {
        m_forceThr = qQNaN();
        updateAlt();
    });
    connect(&m_altModeTimer, &QTimer::timeout, this, [this]() {
        if (m_altModeReq < 0)
            return;
        setNotice(tr("CAL_ctrlAltMode = %1 was not confirmed by read-back within 1.5 s - the height mode in force is unknown.")
                      .arg(m_altModeReq));
        m_altModeReq = -1;
        m_cal.remove(QStringLiteral("CAL_ctrlAltMode"));
        m_prevAltMode = -1;
        updateInForce();
        updateControls();
        emit readBackRequested();
    });
    connect(&m_altSpTimer, &QTimer::timeout, this, [this]() {
        if (std::isnan(m_altSpReq))
            return;
        setNotice(tr("CAL_ctrlAltSpM = %1 m was not confirmed by read-back within 1.5 s - the height setpoint in force is unknown.")
                      .arg(m_altSpReq, 0, 'f', 2));
        m_altSpReq = qQNaN();
        m_cal.remove(QStringLiteral("CAL_ctrlAltSpM"));
        updateInForce();
        updateControls();
        emit readBackRequested();
    });
    connect(&m_thrTimer, &QTimer::timeout, this, [this]() {
        if (std::isnan(m_thrReq))
            return;
        if (m_handover) {
            if (!checkHandoverAlive()) {      // disarm / trip / Shadow meanwhile: their own notices say it
                updateInForce();
                updateControls();
                return;
            }
            // Nothing was switched: height hold stays in force, the operator is told.
            const double req = m_thrReq;
            m_thrReq = qQNaN();
            abortHandover(tr("Not switched to thrust by hand: the hand thrust %1 N was not confirmed by read-back within 1.5 s. "
                             "Height hold stays in force; try again, or use Shadow / DISARM.").arg(req, 0, 'f', 1));
            updateInForce();
            updateControls();
            emit readBackRequested();
            return;
        }
        setNotice(tr("CAL_ctrlThrustN = %1 N was not confirmed by read-back within 1.5 s - the thrust in force is unknown.").arg(m_thrReq, 0, 'f', 2));
        m_thrReq = qQNaN();
        updateInForce();
        updateControls();
        emit readBackRequested();
    });

    m_staleTimer.setInterval(500);
    connect(&m_staleTimer, &QTimer::timeout, this, &CtrlView::checkStale);
    m_staleTimer.start();
    m_plotClock.start();

    setAvailable({});
    setCharsAvailable({});
    showReadoutsStale();
    updateInForce();
    updateControls();
}

// ---------------------------------------------------------------------------
// layout
// ---------------------------------------------------------------------------

void CtrlView::buildUi()
{
    QFont mono("Consolas");
    mono.setStyleHint(QFont::Monospace);
    QFont bigMono = mono;
    bigMono.setPointSize(mono.pointSize() + 1);

    m_banner = new QLabel;
    m_banner->setWordWrap(true);
    m_banner->setStyleSheet("QLabel { color: white; background: #c0392b; font-weight: bold; padding: 4px; }");
    m_banner->setVisible(false);
    m_bindLbl = new QLabel;
    m_bindLbl->setWordWrap(true);
    m_bindLbl->setStyleSheet(css(kColRed, true));
    m_bindLbl->setVisible(false);

    // ---- column 1: controls ----------------------------------------------
    m_stateLbl = new QLabel("Vehicle: --");
    m_stateLbl->setFont(bigMono);

    // setpoint
    m_spBox = new QGroupBox(tr("Attitude setpoint"));
    auto *spGrid = new QGridLayout(m_spBox);
    const char *axisName[3] = { "Roll", "Pitch", "Yaw" };
    for (int i = 0; i < 3; ++i) {
        auto *spin = new EntrySpin;
        spin->setDecimals(1);
        spin->setSingleStep(1.0);
        spin->setSuffix(" deg");
        spin->setKeyboardTracking(false);
        spin->setAlignment(Qt::AlignRight);
        spin->setFont(bigMono);
        spin->setMinimumWidth(110);
        spin->setFocusPolicy(Qt::ClickFocus);
        spin->setStyleSheet("QDoubleSpinBox { border: 1px solid #8a8a8a; border-radius: 3px; padding: 2px 6px; }"
                            "QDoubleSpinBox:focus { border: 2px solid #2e86de; }");
        spin->setToolTip(tr("Type the setpoint, then press Enter or Apply. The field is yours: the firmware "
                            "read-back does not overwrite it while you are editing."));
        spin->onEnter = [this]() { onApply(); };
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this](double) { m_entryDirty = true; });
        m_spin[i] = spin;
        m_inForce[i] = new QLabel("--");
        m_inForce[i]->setFont(mono);
        spGrid->addWidget(new QLabel(tr(axisName[i]) + ":"), i, 0);
        spGrid->addWidget(spin, i, 1);
        spGrid->addWidget(m_inForce[i], i, 2);
    }
    spGrid->setColumnStretch(2, 1);
    m_hold = new QCheckBox(tr("Hold current heading"));
    m_hold->setChecked(true);
    m_hold->setFocusPolicy(Qt::NoFocus);
    m_hold->setToolTip(tr("Yaw setpoint -1: the firmware keeps the heading it has. Untick to enter a heading 0..360 deg."));
    connect(m_hold, &QCheckBox::toggled, this, &CtrlView::onHoldToggled);
    spGrid->addWidget(m_hold, 3, 1, 1, 2);
    m_applyBtn = new QPushButton(tr("Apply"));
    m_applyBtn->setFocusPolicy(Qt::NoFocus);
    m_applyBtn->setToolTip(tr("Write roll / pitch / yaw (CAL_ctrlAttSp_0..2); the 'in force' column is the firmware's read-back."));
    m_levelBtn = new QPushButton(tr("Level"));
    m_levelBtn->setFocusPolicy(Qt::NoFocus);
    m_levelBtn->setToolTip(tr("Roll 0, pitch 0, hold current heading (0 / 0 / -1) in one go."));
    connect(m_applyBtn, &QPushButton::clicked, this, &CtrlView::onApply);
    connect(m_levelBtn, &QPushButton::clicked, this, &CtrlView::onLevel);
    auto *spBtns = new QHBoxLayout;
    spBtns->addWidget(m_applyBtn);
    spBtns->addWidget(m_levelBtn);
    spGrid->addLayout(spBtns, 4, 0, 1, 3);
    m_reasonLbl = new QLabel;
    m_reasonLbl->setWordWrap(true);
    m_reasonLbl->setStyleSheet(css(kColAmber, true));
    spGrid->addWidget(m_reasonLbl, 5, 0, 1, 3);

    // mode
    auto *modeBox = new QGroupBox(tr("Controller"));
    auto *modeCol = new QVBoxLayout(modeBox);
    m_modeLbl = new QLabel("Mode (CAL_ctrlMode): --");
    m_modeLbl->setFont(bigMono);
    m_shadowBtn = new QPushButton(tr("Shadow"));
    m_driveBtn  = new QPushButton(tr("Drive..."));
    for (QPushButton *b : { m_shadowBtn, m_driveBtn }) {
        b->setCheckable(true);
        b->setFocusPolicy(Qt::NoFocus);
        b->setMinimumHeight(30);
    }
    m_shadowBtn->setToolTip(tr("CAL_ctrlMode = 0: the controller computes and is logged, the motors get nothing from it. "
                               "Always available while connected; goes to the front of the write queue."));
    m_driveBtn->setToolTip(tr("CAL_ctrlMode = 1: the controller drives the motors. Asks for confirmation; only accepted "
                              "by the firmware while ARMED."));
    connect(m_shadowBtn, &QPushButton::clicked, this, &CtrlView::onShadowClicked);
    connect(m_driveBtn,  &QPushButton::clicked, this, &CtrlView::onDriveClicked);
    auto *modeBtns = new QHBoxLayout;
    modeBtns->addWidget(m_shadowBtn);
    modeBtns->addWidget(m_driveBtn);
    m_statusLbl = new QLabel("Status: --");
    m_statusLbl->setWordWrap(true);
    m_tripsLbl = new QLabel("Trips since boot: --");
    m_tripsLbl->setFont(mono);
    m_driveReasonLbl = new QLabel;
    m_driveReasonLbl->setWordWrap(true);
    m_driveReasonLbl->setStyleSheet(css(kColAmber, true));
    m_limitLbl = new QLabel;
    m_limitLbl->setFont(mono);
    modeCol->addWidget(m_modeLbl);
    modeCol->addLayout(modeBtns);
    modeCol->addWidget(m_driveReasonLbl);
    modeCol->addWidget(m_statusLbl);
    modeCol->addWidget(m_tripsLbl);
    modeCol->addWidget(m_limitLbl);

    // thrust
    m_thrBox = new QGroupBox(tr("Collective thrust"));
    auto *thrRow = new QGridLayout(m_thrBox);
    m_thrSpin = new EntrySpin;
    m_thrSpin->setDecimals(2);
    m_thrSpin->setSingleStep(0.5);
    m_thrSpin->setSuffix(" N");
    m_thrSpin->setRange(0.0, m_thrHi);
    m_thrSpin->setKeyboardTracking(false);
    m_thrSpin->setAlignment(Qt::AlignRight);
    m_thrSpin->setFont(bigMono);
    m_thrSpin->setMinimumWidth(110);
    m_thrSpin->setFocusPolicy(Qt::ClickFocus);
    m_thrSpin->setStyleSheet("QDoubleSpinBox { border: 1px solid #8a8a8a; border-radius: 3px; padding: 2px 6px; }"
                             "QDoubleSpinBox:focus { border: 2px solid #2e86de; }");
    static_cast<EntrySpin *>(m_thrSpin)->onEnter = [this]() { onSetThrust(); };
    m_thrBtn = new QPushButton(tr("Set"));
    m_thrBtn->setFocusPolicy(Qt::NoFocus);
    m_thrBtn->setToolTip(tr("Write CAL_ctrlThrustN (set by hand; 0 after every reset; the firmware ignores it while height hold is in force)."));
    connect(m_thrBtn, &QPushButton::clicked, this, &CtrlView::onSetThrust);
    m_thrInForce = new QLabel("in force: --");
    m_thrInForce->setFont(mono);
    thrRow->addWidget(m_thrSpin, 0, 0);
    thrRow->addWidget(m_thrBtn, 0, 1);
    thrRow->addWidget(m_thrInForce, 1, 0, 1, 2);
    m_thrReasonLbl = new QLabel;
    m_thrReasonLbl->setWordWrap(true);
    m_thrReasonLbl->setStyleSheet(css(kColAmber, true));
    thrRow->addWidget(m_thrReasonLbl, 2, 0, 1, 2);

    // height hold (fw >= 1.19.38): mode, relative setpoint, nudges
    m_altBox = new QGroupBox(tr("Height"));
    auto *altGrid = new QGridLayout(m_altBox);
    m_altBindLbl = new QLabel;
    m_altBindLbl->setWordWrap(true);
    m_altBindLbl->setStyleSheet(css(kColAmber, true));
    m_altModeLbl = new QLabel("Height mode (CAL_ctrlAltMode): --");
    m_altModeLbl->setFont(bigMono);
    m_altModeLbl->setWordWrap(true);
    m_altHandBtn = new QPushButton(tr("Thrust by hand"));
    m_altHoldBtn = new QPushButton(tr("Height hold"));
    for (QPushButton *b : { m_altHandBtn, m_altHoldBtn }) {
        b->setCheckable(true);
        b->setFocusPolicy(Qt::NoFocus);
        b->setMinimumHeight(30);
    }
    m_altHandBtn->setToolTip(tr("CAL_ctrlAltMode = 0. First writes CAL_ctrlThrustN = the mean of CtrlThrustCmd over the last "
                                "200 ms (at least 5 samples, the newest younger than 200 ms; rounded to 0.1 N), waits for its "
                                "read-back, re-writes it if the mean moved by more than 0.5 N meanwhile (3 rounds at most), "
                                "and only then switches - the hand thrust word takes over at once."));
    m_altHoldBtn->setToolTip(tr("CAL_ctrlAltMode = 1: the firmware takes over the thrust and holds the height it has at "
                                "engagement. Engage only in a steady hover: climb rate within 0.25 m/s, level, typed thrust near "
                                "hover. If the firmware refuses, nothing changes and the typed thrust stays in force. The engaged "
                                "state is CtrlStatus value 64. Needs ARMED, Drive, manual throttle off and NavVerticalOk = 1."));
    connect(m_altHandBtn, &QPushButton::clicked, this, &CtrlView::onAltByHandClicked);
    connect(m_altHoldBtn, &QPushButton::clicked, this, &CtrlView::onAltHoldClicked);
    m_altReasonLbl = new QLabel;
    m_altReasonLbl->setWordWrap(true);
    m_altReasonLbl->setStyleSheet(css(kColAmber, true));
    m_altHandLbl = new QLabel;
    m_altHandLbl->setFont(mono);
    m_altHandLbl->setWordWrap(true);
    m_altSpin = new EntrySpin;
    m_altSpin->setDecimals(2);
    m_altSpin->setSingleStep(0.1);
    m_altSpin->setSuffix(" m");
    m_altSpin->setRange(m_altLo, m_altHi);
    m_altSpin->setKeyboardTracking(false);
    m_altSpin->setAlignment(Qt::AlignRight);
    m_altSpin->setFont(bigMono);
    m_altSpin->setMinimumWidth(110);
    m_altSpin->setFocusPolicy(Qt::ClickFocus);
    m_altSpin->setStyleSheet("QDoubleSpinBox { border: 1px solid #8a8a8a; border-radius: 3px; padding: 2px 6px; }"
                             "QDoubleSpinBox:focus { border: 2px solid #2e86de; }");
    m_altSpin->setToolTip(tr("Height setpoint relative to the height at the moment height hold was engaged (up positive). "
                             "Type it, then press Enter or Set; the firmware moves toward it at 0.3 m/s."));
    static_cast<EntrySpin *>(m_altSpin)->onEnter = [this]() { onAltSetpoint(); };
    connect(m_altSpin, &QDoubleSpinBox::valueChanged, this, [this](double) { m_altSpDirty = true; });
    m_altSetBtn = new QPushButton(tr("Set"));
    m_altSetBtn->setFocusPolicy(Qt::NoFocus);
    m_altSetBtn->setToolTip(tr("Write CAL_ctrlAltSpM; the 'in force' value is the firmware's read-back."));
    connect(m_altSetBtn, &QPushButton::clicked, this, &CtrlView::onAltSetpoint);
    m_altUpBtn = new QPushButton(tr("+0.1 m"));
    m_altDownBtn = new QPushButton(tr("-0.1 m"));
    for (QPushButton *b : { m_altUpBtn, m_altDownBtn }) {
        b->setFocusPolicy(Qt::NoFocus);
        b->setToolTip(tr("Writes the setpoint in force (read-back) plus / minus 0.1 m, held inside the A2L limits."));
    }
    connect(m_altUpBtn, &QPushButton::clicked, this, [this]() { onAltNudge(+kCtrlAltNudgeM); });
    connect(m_altDownBtn, &QPushButton::clicked, this, [this]() { onAltNudge(-kCtrlAltNudgeM); });
    m_altSpInForce = new QLabel("setpoint in force: --");
    m_altSpInForce->setFont(mono);
    m_altWarnLbl = new QLabel;
    m_altWarnLbl->setWordWrap(true);
    m_altWarnLbl->setStyleSheet(css(kColAmber, true));
    m_altWarnLbl->setVisible(false);
    altGrid->addWidget(m_altBindLbl, 0, 0, 1, 2);
    altGrid->addWidget(m_altModeLbl, 1, 0, 1, 2);
    altGrid->addWidget(m_altHandBtn, 2, 0);
    altGrid->addWidget(m_altHoldBtn, 2, 1);
    altGrid->addWidget(m_altReasonLbl, 3, 0, 1, 2);
    altGrid->addWidget(m_altHandLbl, 4, 0, 1, 2);
    altGrid->addWidget(m_altSpin, 5, 0);
    altGrid->addWidget(m_altSetBtn, 5, 1);
    altGrid->addWidget(m_altDownBtn, 6, 0);
    altGrid->addWidget(m_altUpBtn, 6, 1);
    auto *nudgeHint = new QLabel(tr("A click while a setpoint write is pending is ignored."));
    nudgeHint->setWordWrap(true);
    nudgeHint->setStyleSheet(css(kColGrey));
    altGrid->addWidget(nudgeHint, 7, 0, 1, 2);
    altGrid->addWidget(m_altSpInForce, 8, 0, 1, 2);
    altGrid->addWidget(m_altWarnLbl, 9, 0, 1, 2);
    m_altRefusalLbl = new QLabel;
    m_altRefusalLbl->setWordWrap(true);
    m_altRefusalLbl->setStyleSheet("QLabel { color: white; background: #b9770e; font-weight: bold; padding: 4px; }");
    m_altRefusalLbl->setVisible(false);
    m_altRefusalClose = new QPushButton(tr("Dismiss"));
    m_altRefusalClose->setFocusPolicy(Qt::NoFocus);
    m_altRefusalClose->setVisible(false);
    m_altRefusalClose->setEnabled(false);   // enabled when a refusal is shown
    connect(m_altRefusalClose, &QPushButton::clicked, this, [this]() {
        m_altRefusalLbl->setVisible(false);
        m_altRefusalClose->setVisible(false);
    });
    m_altForceBtn = new QPushButton(tr("Switch anyway"));
    m_altForceBtn->setFocusPolicy(Qt::NoFocus);
    m_altForceBtn->setVisible(false);
    m_altForceBtn->setEnabled(false);       // enabled while offered
    m_altForceBtn->setToolTip(tr("Offered for 5 s after three hand-over attempts failed because the thrust kept moving: "
                                 "writes the current mean as hand thrust and switches without the drift check."));
    connect(m_altForceBtn, &QPushButton::clicked, this, &CtrlView::onAltForceClicked);
    altGrid->addWidget(m_altRefusalLbl, 10, 0, 1, 2);
    altGrid->addWidget(m_altRefusalClose, 11, 1);
    altGrid->addWidget(m_altForceBtn, 12, 0, 1, 2);

    auto *col1 = new QVBoxLayout;
    col1->addWidget(m_stateLbl);
    col1->addWidget(m_spBox);
    col1->addWidget(modeBox);
    col1->addWidget(m_thrBox);
    col1->addWidget(m_altBox);
    col1->addStretch(1);
    auto *col1w = new QWidget;
    col1w->setLayout(col1);
    col1w->setMinimumWidth(330);
    col1w->setMaximumWidth(380);

    // ---- column 2: numbers -------------------------------------------------
    auto *numBox = new QGroupBox(tr("Setpoint vs actual"));
    auto *num = new QGridLayout(numBox);
    const char *heads[] = { "", "Setpoint", "Actual", "Error", "Rate sp", "Torque", "Integr." };
    const char *units[] = { "", "[deg]", "[deg]", "[deg]", "[rad/s]", "[Nm]", "[Nm]" };
    for (int c = 0; c < 7; ++c) {
        auto *h = new QLabel(QString("%1\n%2").arg(heads[c], units[c]));
        h->setAlignment(Qt::AlignRight);
        h->setStyleSheet("QLabel { font-weight: bold; }");
        num->addWidget(h, 0, c);
    }
    for (int i = 0; i < 3; ++i) {
        AxisUi &a = m_axis[i];
        QLabel **cells[6] = { &a.sp, &a.act, &a.err, &a.omSoll, &a.tau, &a.tauI };
        num->addWidget(new QLabel(tr(axisName[i])), i + 1, 0);
        for (int c = 0; c < 6; ++c) {
            *cells[c] = new QLabel("--");
            (*cells[c])->setFont(bigMono);
            (*cells[c])->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            (*cells[c])->setMinimumWidth(62);
            num->addWidget(*cells[c], i + 1, c + 1);
        }
    }
    auto *motBox = new QGroupBox(tr("Motors: controller request vs measured"));
    auto *mot = new QGridLayout(motBox);
    const char *mheads[] = { "", "Request [rpm]", "Measured [rpm]", "Diff [rpm]" };
    for (int c = 0; c < 4; ++c) {
        auto *h = new QLabel(mheads[c]);
        h->setAlignment(Qt::AlignRight);
        h->setStyleSheet("QLabel { font-weight: bold; }");
        mot->addWidget(h, 0, c);
    }
    for (int i = 0; i < 4; ++i) {
        mot->addWidget(new QLabel(QString("M%1").arg(i + 1)), i + 1, 0);
        QLabel **cells[3] = { &m_mot[i].req, &m_mot[i].meas, &m_mot[i].diff };
        for (int c = 0; c < 3; ++c) {
            *cells[c] = new QLabel("--");
            (*cells[c])->setFont(bigMono);
            (*cells[c])->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            (*cells[c])->setMinimumWidth(80);
            mot->addWidget(*cells[c], i + 1, c + 1);
        }
    }
    motBox->setToolTip(tr("CtrlM1Rpm..CtrlM4Rpm is what the controller asks for; it reaches the motor only while ARMED "
                          "with Drive. Measured = EscMnBidirRpm (bidirectional DShot telemetry)."));
    auto *hBox = new QGroupBox(tr("Height"));
    auto *hg = new QGridLayout(hBox);
    struct HRow { const char *label; QLabel **cell; };
    const HRow hrows[] = {
        { "Height error [m] (positive = too low)", &m_hErr },
        { "Climb rate [m/s] (up positive)",        &m_hVel },
        { "Thrust in force [N]",                   &m_hThr },
        { "Hover feed-forward [N]",                &m_hHover },
        { "NavVerticalOk",                         &m_hVertOk },
    };
    int hr = 0;
    for (const HRow &r : hrows) {
        hg->addWidget(new QLabel(tr(r.label)), hr, 0);
        *r.cell = new QLabel("--");
        (*r.cell)->setFont(bigMono);
        (*r.cell)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        (*r.cell)->setMinimumWidth(80);
        hg->addWidget(*r.cell, hr, 1);
        ++hr;
    }
    m_hGains = new QLabel;
    m_hGains->setFont(mono);
    m_hGains->setWordWrap(true);
    hg->addWidget(m_hGains, hr, 0, 1, 2);
    hg->setColumnStretch(0, 1);
    hBox->setToolTip(tr("Height error = NavPosDown - CtrlAltSpDown (NED, down positive). Thrust in force = CtrlThrustCmd "
                        "(what the mixer gets). Hover feed-forward and gains are CAL_ctrlHoverN / CAL_ctrlAlt* as read back; "
                        "edit them in the Calibration tab."));

    auto *col2 = new QVBoxLayout;
    col2->addWidget(numBox);
    col2->addWidget(motBox);
    col2->addWidget(hBox);
    col2->addStretch(1);
    auto *col2w = new QWidget;
    col2w->setLayout(col2);

    // ---- column 3: plots ---------------------------------------------------
    auto *col3 = new QVBoxLayout;
    for (int i = 0; i < 3; ++i) {
        AxisUi &a = m_axis[i];
        a.plot = new PlotWidget;
        a.plot->setMinimumHeight(90);
        a.plot->setWindowSeconds(kPlotWindowS);
        a.serSp  = a.plot->addSeries(tr("setpoint"), QColor(192, 57, 43));
        a.serAct = a.plot->addSeries(tr("actual"), QColor(46, 134, 222));
        auto *g = new QGroupBox(QString("%1 [deg]").arg(tr(axisName[i])));
        auto *gl = new QVBoxLayout(g);
        gl->setContentsMargins(4, 4, 4, 4);
        gl->addWidget(a.plot);
        col3->addWidget(g, 1);
    }
    m_altPlot = new PlotWidget;
    m_altPlot->setMinimumHeight(90);
    m_altPlot->setWindowSeconds(kPlotWindowS);
    m_altSerSp  = m_altPlot->addSeries(tr("setpoint"), QColor(192, 57, 43));
    m_altSerAct = m_altPlot->addSeries(tr("actual"), QColor(46, 134, 222));
    auto *altG = new QGroupBox(tr("Height, up [m] (-NavPosDown)"));
    auto *altL = new QVBoxLayout(altG);
    altL->setContentsMargins(4, 4, 4, 4);
    altL->addWidget(m_altPlot);
    col3->addWidget(altG, 1);
    auto *col3w = new QWidget;
    col3w->setLayout(col3);
    col3w->setMinimumWidth(240);

    auto *row = new QHBoxLayout;
    row->addWidget(col1w);
    row->addWidget(col2w);
    row->addWidget(col3w, 1);

    auto *content = new QWidget;
    auto *contentCol = new QVBoxLayout(content);
    contentCol->addWidget(m_banner);
    contentCol->addWidget(m_bindLbl);
    contentCol->addLayout(row, 1);

    // Scrolls instead of clipping when the window is small.
    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidget(content);
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->addWidget(scroll);
}

// ---------------------------------------------------------------------------
// A2L binding
// ---------------------------------------------------------------------------

void CtrlView::setAvailable(const QVector<A2lMeas> &meas)
{
    m_meas = meas;
    m_idxState  = indexOfMeas(meas, "EscMotorState");
    m_idxStatus = indexOfMeas(meas, "CtrlStatus");
    m_idxTrips  = indexOfMeas(meas, "CtrlTrips");
    m_idxMode   = indexOfMeas(meas, "CtrlMode");            // fw >= 1.19.33: CAL_ctrlMode in force, at DAQ rate
    m_idxTripReason = indexOfMeas(meas, "CtrlTripReason");  // fw >= 1.19.33
    const char *att[3] = { "AttRoll", "AttPitch", "AttYaw" };
    for (int i = 0; i < 3; ++i) {
        m_idxAtt[i]  = indexOfMeas(meas, att[i]);
        m_idxSp[i]   = indexOfMeas(meas, QStringLiteral("CtrlAttSp_%1").arg(i));
        m_idxOm[i]   = indexOfMeas(meas, QStringLiteral("CtrlOmSoll_%1").arg(i));
        m_idxTau[i]  = indexOfMeas(meas, QStringLiteral("CtrlTau_%1").arg(i));
        m_idxTauI[i] = indexOfMeas(meas, QStringLiteral("CtrlTauI_%1").arg(i));
    }
    for (int i = 0; i < 4; ++i) {
        m_idxCtrlRpm[i] = indexOfMeas(meas, QStringLiteral("CtrlM%1Rpm").arg(i + 1));
        m_idxRpm[i]     = indexOfMeas(meas, QStringLiteral("EscM%1BidirRpm").arg(i + 1));
        m_idxRpmOk[i]   = indexOfMeas(meas, QStringLiteral("EscM%1BidirOk").arg(i + 1));
    }
    m_idxThrCmd    = indexOfMeas(meas, "CtrlThrustCmd");    // fw >= 1.19.38
    m_idxAltSpDown = indexOfMeas(meas, "CtrlAltSpDown");
    m_idxPosDown   = indexOfMeas(meas, "NavPosDown");
    m_idxVelDown   = indexOfMeas(meas, "NavVelDown");
    m_idxVertOk    = indexOfMeas(meas, "NavVerticalOk");
    m_idxTick      = indexOfMeas(meas, "NavTickMs");
    m_thrCmd = m_posDown = m_velDown = qQNaN();
    m_vertOk = -1;
    m_heightFrozen = m_heightEngaged = false;
    const bool haveCtrl = m_idxStatus >= 0 && m_idxSp[0] >= 0;
    m_bindLbl->setVisible(!haveCtrl);
    if (!haveCtrl)
        m_bindLbl->setText(tr("CtrlStatus / CtrlAttSp_* not found in the loaded A2L - the flight controller is not part "
                              "of this firmware (needs fw 1.19.32 or later). The panel stays inert."));
    m_haveSample = false;
    showReadoutsStale();
    updateControls();
}

void CtrlView::setCharsAvailable(const QVector<A2lChar> &chars)
{
    m_chars = chars;
    m_modeOk = findChar(chars, "CAL_ctrlMode") != nullptr;
    m_spOk   = findChar(chars, "CAL_ctrlAttSp_0") && findChar(chars, "CAL_ctrlAttSp_1") && findChar(chars, "CAL_ctrlAttSp_2");
    const A2lChar *thr = findChar(chars, "CAL_ctrlThrustN");
    m_thrOk = thr != nullptr;
    if (thr && std::isfinite(thr->hi) && thr->hi > 0.0)
        m_thrHi = thr->hi;
    m_altModeOk = findChar(chars, "CAL_ctrlAltMode") != nullptr;
    const A2lChar *altSp = findChar(chars, "CAL_ctrlAltSpM");
    m_altSpOk = altSp != nullptr;
    m_altLo = -2.0;
    m_altHi = 3.0;
    if (altSp && std::isfinite(altSp->lo) && std::isfinite(altSp->hi) && altSp->lo < altSp->hi) {
        m_altLo = altSp->lo;
        m_altHi = altSp->hi;
    }
    applyRanges();
    updateControls();
}

// Entry ranges come from the A2L limits of the setpoint words: roll / pitch
// symmetric about zero (lo = -90), yaw 0..hi. The firmware tilt limit
// (CAL_ctrlTiltMaxDeg, read back) is checked at Apply with a visible message
// instead of silently clamping what was typed.
void CtrlView::applyRanges()
{
    double tilt = 90.0, yawHi = 360.0;
    if (const A2lChar *c = findChar(m_chars, "CAL_ctrlAttSp_0"))
        if (std::isfinite(c->lo) && c->lo < 0.0)
            tilt = -c->lo;
    if (const A2lChar *c = findChar(m_chars, "CAL_ctrlAttSp_2"))
        if (std::isfinite(c->hi) && c->hi > 0.0)
            yawHi = c->hi;
    m_spin[0]->setRange(-tilt, tilt);
    m_spin[1]->setRange(-tilt, tilt);
    m_spin[2]->setRange(0.0, yawHi);
    m_thrSpin->setRange(0.0, m_thrHi);
    QSignalBlocker b(m_altSpin);
    m_altSpin->setRange(m_altLo, m_altHi);
}

// ---------------------------------------------------------------------------
// connection / data
// ---------------------------------------------------------------------------

void CtrlView::setConnected(bool connected)
{
    m_connected = connected;
    m_haveSample = false;
    m_state = -1;
    m_prevState = -1;
    m_haveTrips = false;
    m_faultSeen = 0;
    m_prevMode = -1;
    m_manual = -1;
    m_cal.clear();
    m_haveCal = false;
    m_modeReq = -1;
    m_spPending = false;
    m_thrReq = qQNaN();
    m_modeTimer.stop();
    m_spTimer.stop();
    m_thrTimer.stop();
    m_altModeReq = -1;
    m_altSpReq = qQNaN();
    m_handover = false;
    m_handoverThr = qQNaN();
    m_prevAltMode = -1;
    m_altSpDirty = false;
    m_altModeTimer.stop();
    m_altSpTimer.stop();
    m_thrCmd = m_posDown = m_velDown = qQNaN();
    m_vertOk = -1;
    m_heightFrozen = m_heightEngaged = false;
    m_thrFast = m_rollFast = m_pitchFast = m_velFast = qQNaN();
    m_thrFastClock.invalidate();
    m_thrHist.clear();
    m_haveTick = false;
    m_prevRefused = false;
    m_hoverLatched = qQNaN();
    m_altReqClock.invalidate();
    m_refusalPosted = false;
    m_refusalClock.invalidate();
    m_lostClock.invalidate();
    m_altOpClock.invalidate();
    m_altReqPcMs = -1;
    m_refusedOnsetMs = -1;
    m_lostPending = m_lostShown = m_engagedSeen = false;
    m_hoverLatchPending = false;
    m_handoverRound = 0;
    m_handoverForce = false;
    m_forceThr = qQNaN();
    m_forceTimer.stop();
    m_shadowHeld = false;
    m_shadowClock.invalidate();
    if (m_altRefusalLbl) {
        m_altRefusalLbl->setVisible(false);
        m_altRefusalClose->setVisible(false);
    }
    m_entryDirty = false;
    m_tripClock.invalidate();
    m_notice.clear();
    m_banner->setVisible(false);
    m_yawPrevRaw = qQNaN();
    if (connected) {
        m_plotClock.restart();
        for (AxisUi &a : m_axis)
            a.plot->clearData();
        m_altPlot->clearData();
    }
    showReadoutsStale();
    updateInForce();
    updateControls();
}

bool CtrlView::isStale() const
{
    return !m_connected || !m_haveSample || m_sinceSample.elapsed() > kStaleMs;
}

void CtrlView::checkStale()
{
    if (m_connected && m_haveSample && m_sinceSample.elapsed() > kStaleMs) {
        // Nothing is reset: we do not know what the firmware did. Numbers go
        // grey and the entry is disabled; Shadow stays available.
        showReadoutsStale();
    }
    updateInForce();   // the read-back ages too
    updateControls();
}

void CtrlView::showReadoutsStale()
{
    for (AxisUi &a : m_axis)
        for (QLabel *l : { a.sp, a.act, a.err, a.omSoll, a.tau, a.tauI }) {
            l->setText("--");
            l->setStyleSheet(css(kColGrey));
        }
    for (MotorUi &m : m_mot)
        for (QLabel *l : { m.req, m.meas, m.diff }) {
            l->setText("--");
            l->setStyleSheet(css(kColGrey));
        }
    m_statusLbl->setText(tr("Status: --"));
    m_statusLbl->setStyleSheet(css(kColGrey));
    m_tripsLbl->setText(tr("Trips since boot: --"));
    m_tripsLbl->setStyleSheet(css(kColGrey));
    showAltStale();
    if (!m_connected)
        m_stateLbl->setText(tr("Vehicle: not connected"));
    else if (m_haveSample)
        m_stateLbl->setText(tr("Vehicle: STALE (no data for > 1.5 s)"));
    else
        m_stateLbl->setText(tr("Vehicle: waiting for data..."));
    m_stateLbl->setStyleSheet(css(kColGrey, true));
}

void CtrlView::feedSample(const XcpClient::Measurements &m)
{
    if (!m_connected)
        return;

    auto dec = [&](int idx, double *out) {
        return idx >= 0 && idx < m_meas.size()
            && A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[idx], out)
            && std::isfinite(*out);
    };
    auto put = [](QLabel *l, double v, int decimals, bool ok) {
        l->setText(ok ? QString::asprintf("%+8.*f", decimals, v) : QStringLiteral("--"));
        l->setStyleSheet(ok ? QString() : css(kColGrey));
    };

    double sv = 0.0;
    if (m_idxState >= 0) {
        if (!dec(m_idxState, &sv))
            return;   // block not covered yet (first sample)
        m_state = int(sv);
    }
    m_haveSample = true;
    m_sinceSample.restart();

    // The firmware resets mode and setpoints on leaving ARMED: drop whatever
    // the operator typed and ask for the read-back now instead of in 500 ms.
    if (m_prevState == kCtrlArmedState && m_state != kCtrlArmedState) {
        m_entryDirty = false;
        m_altSpDirty = false;
        emit readBackRequested();
    }
    m_prevState = m_state;

    const QString stateName = motorStateName(m_state);
    m_stateLbl->setText(tr("Vehicle: %1").arg(stateName));
    m_stateLbl->setStyleSheet(css(armed() ? kColRed : (m_state == 3 ? kColAmber : kColLive), true));

    // ---- status / trips -----------------------------------------------------
    double st = 0.0, tr_ = 0.0;
    const bool haveSt = dec(m_idxStatus, &st);
    const bool haveTr = dec(m_idxTrips, &tr_);
    if (haveSt) {
        const quint32 s = quint32(st);
        m_faultSeen |= s & (kCtrlStNavInvalid | kCtrlStTilt | kCtrlStCoreSilent);
        m_statusLbl->setText(tr("Status: %1").arg(ctrlStatusText(s)));
        m_statusLbl->setStyleSheet((s & (kCtrlStNavInvalid | kCtrlStTilt | kCtrlStCoreSilent)) ? css(kColRed, true)
                                   : (s & kCtrlStInfoMask) ? css(kColAmber, true) : QString());
        m_heightFrozen  = (s & kCtrlStHeightInvalid) != 0;
        m_heightEngaged = (s & kCtrlStHeightEngaged) != 0;
    } else {
        m_heightFrozen = m_heightEngaged = false;
        m_statusLbl->setText(tr("Status: --"));
        m_statusLbl->setStyleSheet(css(kColGrey));
    }
    // Mode in force at DAQ rate (CtrlMode, fw >= 1.19.33). While our own write is
    // unconfirmed the cal read-back decides, so a sample older than the write
    // cannot undo it.
    double mv = 0.0, rv = 0.0;
    if (dec(m_idxMode, &mv) && m_modeReq < 0)
        noteModeChange(mv != 0.0 ? 1 : 0);
    if (dec(m_idxTripReason, &rv))
        m_tripReason = quint32(rv);
    if (haveTr) {
        noteTrip(haveSt ? quint32(st) : 0u, quint32(tr_));
        m_tripsLbl->setText(tr("Trips since boot: %1").arg(quint32(tr_)));
        m_tripsLbl->setStyleSheet(QString());
    } else {
        m_tripsLbl->setText(tr("Trips since boot: --"));
        m_tripsLbl->setStyleSheet(css(kColGrey));
    }

    // ---- per axis ---------------------------------------------------------
    const double t = double(m_plotClock.elapsed()) / 1000.0;
    for (int i = 0; i < 3; ++i) {
        AxisUi &a = m_axis[i];
        double sp = 0, act = 0, om = 0, tau = 0, taui = 0;
        const bool haveSp  = dec(m_idxSp[i], &sp);
        const bool haveAct = dec(m_idxAtt[i], &act);
        put(a.sp, sp, 2, haveSp);
        put(a.act, act, 2, haveAct);
        double err = 0.0;
        const bool haveErr = haveSp && haveAct;
        if (haveErr)
            err = (i == 2) ? ctrlWrap180(act - sp) : act - sp;   // yaw: short way round
        put(a.err, err, 2, haveErr);
        put(a.omSoll, om, 3, dec(m_idxOm[i], &om));
        put(a.tau, tau, 3, dec(m_idxTau[i], &tau));
        put(a.tauI, taui, 3, dec(m_idxTauI[i], &taui));

        if (!haveSp || !haveAct)
            continue;
        if (i == 2) {
            // Heading wraps; plot both on one continuous branch: the actual
            // is unwrapped sample by sample, the setpoint sits at its short-way
            // offset from it, so the seam never draws a vertical line.
            m_yawUnwrapped = std::isnan(m_yawPrevRaw) ? act : ctrlUnwrapNext(m_yawPrevRaw, m_yawUnwrapped, act);
            m_yawPrevRaw = act;
            a.plot->appendPoint(a.serAct, t, m_yawUnwrapped);
            a.plot->appendPoint(a.serSp,  t, m_yawUnwrapped + ctrlWrap180(sp - act));
        } else {
            a.plot->appendPoint(a.serAct, t, act);
            a.plot->appendPoint(a.serSp,  t, sp);
        }
    }

    // ---- height (fw >= 1.19.38) -------------------------------------------
    {
        double spDown = 0, vOk = 0;
        m_thrCmd  = qQNaN();
        m_posDown = qQNaN();
        m_velDown = qQNaN();
        double tc = 0, pd = 0, vd = 0;
        if (dec(m_idxThrCmd, &tc))  m_thrCmd = tc;
        if (dec(m_idxPosDown, &pd)) m_posDown = pd;
        if (dec(m_idxVelDown, &vd)) m_velDown = vd;
        const bool haveSpDown = dec(m_idxAltSpDown, &spDown);
        m_vertOk = dec(m_idxVertOk, &vOk) ? (vOk != 0.0 ? 1 : 0) : -1;
        const double err = ctrlHeightError(m_posDown, haveSpDown ? spDown : qQNaN());
        const double climb = ctrlClimbRate(m_velDown);
        auto putH = [&](QLabel *l, double v, int decimals, const char *fmt) {
            l->setText(std::isfinite(v) ? QString::asprintf(fmt, decimals, v) : QStringLiteral("--"));
            l->setStyleSheet(std::isfinite(v) ? QString() : css(kColGrey));
        };
        putH(m_hErr, m_heightEngaged ? err : qQNaN(), 2, "%+8.*f");   // no target while value 64 is not set
        putH(m_hVel, climb, 2, "%+8.*f");
        putH(m_hThr, m_thrCmd, 2, "%8.*f");
        m_hVertOk->setText(m_vertOk < 0 ? QStringLiteral("--") : m_vertOk ? QStringLiteral("1 (valid)") : QStringLiteral("0 (invalid)"));
        m_hVertOk->setStyleSheet(m_vertOk < 0 ? css(kColGrey) : m_vertOk ? css(kColLive, true) : css(kColAmber, true));
        if (std::isfinite(m_posDown) && haveSpDown) {
            m_altPlot->appendPoint(m_altSerAct, t, -m_posDown);
            m_altPlot->appendPoint(m_altSerSp,  t, -spDown);
        }
    }

    // ---- motors -----------------------------------------------------------
    for (int i = 0; i < 4; ++i) {
        double req = 0, rpm = 0, ok = 1;
        const bool haveReq = dec(m_idxCtrlRpm[i], &req);
        const bool rpmOk = m_idxRpmOk[i] < 0 || (dec(m_idxRpmOk[i], &ok) && ok != 0.0);   // no valid telemetry = no number
        const bool haveRpm = rpmOk && dec(m_idxRpm[i], &rpm);
        put(m_mot[i].req, req, 0, haveReq);
        put(m_mot[i].meas, rpm, 0, haveRpm);
        put(m_mot[i].diff, rpm - req, 0, haveReq && haveRpm);
    }

    checkHandoverAlive();
    updateInForce();   // the mode label follows CtrlMode at sample rate
    updateControls();
}

// Every valid DAQ sample (display or not; XcpPanel calls it from the per-sample path): newest
// CtrlThrustCmd / roll / pitch / vertical speed with their receive time, the CtrlThrustCmd history for the
// hand-over mean, and the CtrlStatus flags, so a value-32 flag that lasts ~300 ms is not missed by the 10 Hz
// display feed. A sample whose NavTickMs equals the previous one is the board repeating itself, not new data.
void CtrlView::noteSample(const XcpClient::Measurements &m)
{
    if (!m_connected)
        return;
    auto dec = [&](int idx, double *out) {
        return idx >= 0 && idx < m_meas.size()
            && A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[idx], out)
            && std::isfinite(*out);
    };
    double tk = 0.0;
    if (dec(m_idxTick, &tk)) {
        const quint32 t = quint32(tk);
        if (m_haveTick && t == m_lastTick)
            return;                     // same board sample again: no fresh data, the age keeps growing
        if (m_haveTick && t < m_lastTick)
            m_thrHist.clear();          // the board restarted
        m_lastTick = t;
        m_haveTick = true;
    }
    m_thrFastClock.restart();
    double v = 0.0;
    m_thrFast   = dec(m_idxThrCmd, &v) ? v : qQNaN();
    m_rollFast  = dec(m_idxAtt[0], &v) ? v : qQNaN();
    m_pitchFast = dec(m_idxAtt[1], &v) ? v : qQNaN();
    m_velFast   = dec(m_idxVelDown, &v) ? v : qQNaN();
    CtrlTimedValue tv;
    tv.t = m_haveTick ? qint64(m_lastTick) : m_pcClock.elapsed();
    tv.v = m_thrFast;
    m_thrHist.append(tv);
    if (m_thrHist.size() > 256)
        m_thrHist.remove(0, m_thrHist.size() - 256);

    // Value 64 went away. Operator actions (hand-over, Shadow), a disarm, a trip and a dropped Drive have their
    // own messages; anything else is a hold the firmware lost.
    auto lostCondition = [&]() {
        double sv = 0.0, tr = 0.0, md = 1.0;
        const bool stillArmed = !dec(m_idxState, &sv) || int(sv) == kCtrlArmedState;
        const bool trip = m_haveTrips && dec(m_idxTrips, &tr) && quint32(tr) > m_trips;
        const bool driveDropped = dec(m_idxMode, &md) && md == 0.0;
        const bool operatorAct = m_handover || m_altModeReq == 0 || m_shadowHeld
                                 || (m_altOpClock.isValid() && m_altOpClock.elapsed() < 3000)
                                 || (m_shadowClock.isValid() && m_shadowClock.elapsed() < 5000);
        return stillArmed && !trip && !driveDropped && !operatorAct;
    };
    double st = 0.0;
    if (dec(m_idxStatus, &st)) {
        const quint32 s = quint32(st);
        const bool engaged = (s & kCtrlStHeightEngaged) != 0;
        const bool refused = (s & kCtrlStHeightRefused) != 0;
        const qint64 nowMs = m_pcClock.elapsed();
        if (engaged && !m_heightEngaged) {
            // The hover value the firmware latched at engagement: the newest read-back now, refreshed by the
            // read-back requested right here (the stored one can be up to 3 s old).
            const double hw = m_cal.value(QStringLiteral("CAL_ctrlHoverN"), qQNaN());
            m_hoverLatched = std::isfinite(hw) ? ctrlHoverBand(hw).hover : qQNaN();
            m_hoverLatchPending = true;
            emit readBackRequested();
            m_altReqClock.invalidate();
            m_engagedSeen = true;
            m_lostPending = false;
            if (m_lostShown) {          // a 64 that returns means the LOST was a glitch: take the notice back
                m_lostShown = false;
                if (m_notice.startsWith(QLatin1String("Height hold LOST"))) {
                    m_notice.clear();
                    m_banner->setVisible(false);
                }
            }
            if (m_altRefusalLbl) {
                m_altRefusalLbl->setVisible(false);
                m_altRefusalClose->setVisible(false);
            }
        } else if (!engaged && m_heightEngaged) {
            m_hoverLatched = qQNaN();
            m_hoverLatchPending = false;
            m_lostPending = lostCondition();     // the first sample without 64; the second one decides
        } else if (!engaged) {
            m_hoverLatched = qQNaN();
            if (m_lostPending) {
                m_lostPending = false;
                if (lostCondition())             // two consecutive samples without 64 (it cannot come back by itself)
                    postLost();
            }
        }
        m_heightEngaged = engaged;
        m_heightFrozen = (s & kCtrlStHeightInvalid) != 0;
        // Value 32 = the firmware cancelled a request. It only counts for OUR request if the flag appeared after
        // the request was sent: an older flag still in its ~300 ms tail must not refuse a new request.
        if (refused && !m_prevRefused)
            m_refusedOnsetMs = nowMs;
        if (refused && m_refusedOnsetMs >= m_altReqPcMs && m_altReqPcMs >= 0
            && (m_altModeReq == 1 || (m_altReqClock.isValid() && m_altReqClock.elapsed() < 3000)))
            postRefusal(true);
        m_prevRefused = refused;
    }
}

int CtrlView::fastAgeMs() const
{
    return m_thrFastClock.isValid() ? int(m_thrFastClock.elapsed()) : -1;
}

int CtrlView::thrustAgeMs() const
{
    return (m_thrFastClock.isValid() && std::isfinite(m_thrFast)) ? int(m_thrFastClock.elapsed()) : -1;
}

void CtrlView::endHandover()
{
    m_handover = false;
    m_handoverThr = qQNaN();
    m_handoverRound = 0;
    m_handoverForce = false;
    m_thrReq = qQNaN();
    m_thrTimer.stop();
}

// A running hand-over only makes sense while the vehicle is ARMED and the controller in Drive.
// Disarm, trip, Shadow or a drop by the firmware end it silently: those events carry their own
// notices, and "height hold stays in force" would be wrong after any of them.
bool CtrlView::checkHandoverAlive()
{
    if (!m_handover)
        return true;
    if (!armed() || (m_prevMode == 0 && m_modeReq < 0)) {
        endHandover();
        return false;
    }
    return true;
}

// A rise of CtrlTrips = the firmware forced the controller back to shadow.
// Report it once, with the reason from the fault bits seen since the last report.
void CtrlView::noteTrip(quint32 status, quint32 trips)
{
    Q_UNUSED(status);
    if (!m_haveTrips) {
        m_haveTrips = true;
        m_trips = trips;
        m_faultSeen = 0;
        return;
    }
    if (trips > m_trips) {
        if (m_handover)
            endHandover();     // a trip ends a running hand-over; the trip banner below is the message
        m_forceThr = qQNaN();   // and withdraws a 'switch anyway' offer
        m_forceTimer.stop();
        const QString reason = ctrlTripReason(m_idxTripReason >= 0 ? m_tripReason : m_faultSeen);
        setNotice(tr("The firmware dropped the controller to SHADOW (trip %1, %2 since the last one): %3. "
                     "Motors get nothing from it; mode and setpoints were reset.")
                      .arg(trips).arg(trips - m_trips).arg(reason));
        m_tripClock.restart();
        m_faultSeen = 0;
        m_entryDirty = false;
        emit readBackRequested();
    }
    m_trips = trips;   // also follows a reset (board rebooted under a live link)
}

// ---------------------------------------------------------------------------
// firmware read-back
// ---------------------------------------------------------------------------

void CtrlView::onMotorCharsRead(const QMap<QString, quint32> &values, bool fresh)
{
    Q_UNUSED(fresh);
    const auto it = values.constFind(QStringLiteral("CAL_motorManual"));
    if (it == values.constEnd())
        return;
    const int now = (it.value() != 0) ? 1 : 0;
    if (now != m_manual) {
        m_manual = now;
        updateControls();
    }
}

void CtrlView::onCharsRead(const QMap<QString, double> &values, bool fresh)
{
    if (values.isEmpty())
        return;
    const double thrBefore = m_cal.value(QStringLiteral("CAL_ctrlThrustN"), qQNaN());
    for (auto it = values.constBegin(); it != values.constEnd(); ++it)
        m_cal.insert(it.key(), it.value());
    {
        // The firmware resets thrust (and the setpoints) to 0 whenever it leaves ARMED or
        // drops the mode. Not an error, but never silent.
        const QString kT = QStringLiteral("CAL_ctrlThrustN");
        if (values.contains(kT) && std::isnan(m_thrReq) && std::isfinite(thrBefore) && thrBefore > 0.0
            && values.value(kT) == 0.0 && m_notice.isEmpty())
            setNotice(tr("Thrust was reset from %1 N to 0 by the firmware (it is only kept while ARMED and is cleared on every "
                         "drop of the controller mode).").arg(thrBefore, 0, 'f', 2));
    }
    m_calAge.restart();
    m_haveCal = true;
    if (m_hoverLatchPending && m_heightEngaged) {
        // the hover word as read right after engagement (the firmware latched what it had at that moment)
        const auto hv = values.constFind(QStringLiteral("CAL_ctrlHoverN"));
        if (hv != values.constEnd() && std::isfinite(hv.value())) {
            m_hoverLatched = ctrlHoverBand(hv.value()).hover;
            m_hoverLatchPending = false;
        }
    }

    const QString kMode = QStringLiteral("CAL_ctrlMode");
    if (values.contains(kMode) && std::isfinite(values.value(kMode))) {
        const int newMode = values.value(kMode) != 0.0 ? 1 : 0;
        if (m_modeReq >= 0) {
            if (fresh) {          // a reply to a read issued before our write says nothing about it
                const int req = m_modeReq;
                m_modeReq = -1;
                m_modeTimer.stop();
                if (newMode == req) {
                    m_notice.clear();
                    m_banner->setVisible(false);
                    emit logMessage(QStringLiteral("[Ctrl] controller mode confirmed by read-back: CAL_ctrlMode = %1").arg(req));
                    if (req == 0 && m_shadowHeld) {
                        m_shadowHeld = false;
                        setNotice(tr("Shadow: height hold cleared, motors get nothing from the controller."));
                    }
                } else {
                    setNotice(tr("Drive was not accepted: the firmware reads CAL_ctrlMode back as %1. It is kept only while "
                                 "ARMED and with the Motors tab's manual throttle OFF.").arg(newMode));
                }
                m_prevMode = newMode;
            }
        } else {
            noteModeChange(newMode);
        }
    }

    // Height mode: read-back only (there is no DAQ twin). Confirmed by a FRESH read; a 1 -> 0
    // nobody asked for is the firmware's reset and is reported once.
    const QString kAlt = QStringLiteral("CAL_ctrlAltMode");
    if (m_altModeOk && values.contains(kAlt) && std::isfinite(values.value(kAlt))) {
        const int newAlt = values.value(kAlt) != 0.0 ? 1 : 0;
        if (m_altModeReq >= 0) {
            if (fresh) {
                const int req = m_altModeReq;
                m_altModeReq = -1;
                m_altModeTimer.stop();
                if (newAlt == req) {
                    m_notice.clear();
                    m_banner->setVisible(false);
                    emit logMessage(QStringLiteral("[Ctrl] height mode confirmed by read-back: CAL_ctrlAltMode = %1").arg(req));
                } else if (req == 1) {
                    postRefusal(false);       // the firmware cancelled the request: say why
                } else {
                    setNotice(tr("Thrust by hand was not accepted: the firmware still reads CAL_ctrlAltMode = 1. "
                                 "Use Shadow or DISARM if the thrust must end now."));
                }
                m_prevAltMode = newAlt;
            }
        } else {
            if (m_prevAltMode == 1 && newAlt == 0 && !m_handover
                && !(m_tripClock.isValid() && m_tripClock.elapsed() < 5000)
                && !(m_shadowClock.isValid() && m_shadowClock.elapsed() < 5000)
                && !(m_refusalClock.isValid() && m_refusalClock.elapsed() < 1500)   // a refusal's own 1 -> 0
                && !(m_lostClock.isValid() && m_lostClock.elapsed() < 3000)         // 'LOST' was already said
                && !m_lostPending) {
                // A read-back that says the controller is in SHADOW (mode word 0, or thrust 0 together with
                // AltMode 0) wins over everything else, stale or not. While the stream is stale no notice may claim
                // that anything is "in force": the vehicle may be doing something else.
                const QString kModeW = QStringLiteral("CAL_ctrlMode"), kThrW = QStringLiteral("CAL_ctrlThrustN");
                const bool shadowNow = (m_cal.contains(kModeW) && m_cal.value(kModeW) == 0.0)
                                       || (m_cal.contains(kThrW) && m_cal.value(kThrW) == 0.0);
                const bool staleNow = m_connected && m_haveSample && isStale();
                if (!armed())
                    setNotice(tr("Height hold ended: the vehicle left ARMED (now %1) and the firmware reset the height mode, "
                                 "setpoint and thrust.").arg(motorStateName(m_state)));
                else if (shadowNow)
                    setNotice(tr("Controller is in SHADOW - motors get nothing (CAL_ctrlMode / CAL_ctrlThrustN read back as 0; "
                                 "height hold is cleared)."));
                else if (staleNow)
                    ;   // no live data: say nothing rather than something false
                else if (!m_engagedSeen)
                    setNotice(tr("Height hold was not engaged (request refused or cleared by the firmware). "
                                 "The typed thrust stays in force."));
                else
                    setNotice(tr("Height hold was ended by the firmware (CAL_ctrlAltMode reads 0 again): check the controller "
                                 "mode, the Motors tab's manual throttle and CtrlStatus. The typed thrust is in force now and a "
                                 "new request is needed."));
                m_altSpDirty = false;
            }
            m_prevAltMode = newAlt;
        }
    }

    // setpoint confirmation: all three words of the same fresh read
    static const char *spNames[3] = { "CAL_ctrlAttSp_0", "CAL_ctrlAttSp_1", "CAL_ctrlAttSp_2" };
    if (m_spPending && fresh && values.contains(QLatin1String(spNames[0]))
        && values.contains(QLatin1String(spNames[1])) && values.contains(QLatin1String(spNames[2]))) {
        m_spPending = false;
        m_spTimer.stop();
        bool same = true;
        for (int i = 0; i < 3; ++i)
            same = same && ctrlSameValue(m_spReq[i], values.value(QLatin1String(spNames[i])));
        if (same) {
            m_notice.clear();
            m_banner->setVisible(false);
            emit logMessage(QStringLiteral("[Ctrl] setpoint confirmed by read-back: %1 / %2 / %3")
                                .arg(m_spReq[0], 0, 'f', 1).arg(m_spReq[1], 0, 'f', 1).arg(m_spReq[2], 0, 'f', 1));
        } else {
            setNotice(tr("Setpoint not in force as typed: the firmware reads back roll %1, pitch %2, yaw %3 deg "
                         "(roll / pitch are limited to the tilt limit; the firmware resets them when it is not ARMED).")
                          .arg(values.value(QLatin1String(spNames[0])), 0, 'f', 1)
                          .arg(values.value(QLatin1String(spNames[1])), 0, 'f', 1)
                          .arg(values.value(QLatin1String(spNames[2])), 0, 'f', 1));
        }
        m_entryDirty = false;
    }

    checkHandoverAlive();   // disarm / Shadow / drop seen in this read: end the hand-over before it can act

    const QString kThr = QStringLiteral("CAL_ctrlThrustN");
    if (!std::isnan(m_thrReq) && fresh && values.contains(kThr)) {
        const double req = m_thrReq;
        m_thrReq = qQNaN();
        m_thrTimer.stop();
        const bool same = ctrlSameValue(req, values.value(kThr));
        if (m_handover) {
            // Step 2 of the hand-over: the hand thrust is in force, now (and only now) leave height hold.
            if (same) {
                // The thrust in force may have moved while the write was on its way: compare the MEAN of the
                // per-sample CtrlThrustCmd over the last 200 ms (>= 5 samples) with what was handed over - one
                // noisy sample would make every attempt abort. "Switch anyway" skips this check.
                double mean = 0.0;
                const int age = fastAgeMs();
                const bool haveMean = age >= 0 && age <= kCtrlHandoverMaxAgeMs
                                      && ctrlMeanRecent(m_thrHist, kCtrlHandoverWindowMs, kCtrlHandoverMinSamples, &mean);
                if (!m_handoverForce && !haveMean) {
                    abortHandover(tr("Not switched to thrust by hand: fewer than %1 CtrlThrustCmd samples in the last %2 ms "
                                     "to check the hand-over against. Height hold stays in force.")
                                      .arg(kCtrlHandoverMinSamples).arg(kCtrlHandoverWindowMs));
                } else if (!m_handoverForce && ctrlHandoverDrifted(req, mean)) {
                    if (m_handoverRound >= kCtrlHandoverRounds) {
                        const double offer = ctrlHandoverThrust(mean, m_thrHi);
                        abortHandoverWithOffer(
                            tr("Not switched to thrust by hand: the thrust in force kept moving by more than %1 N during "
                               "%2 attempts (mean now %3 N, last handed over %4 N). Height hold stays in force.")
                                .arg(kCtrlHandoverDriftN, 0, 'f', 1).arg(kCtrlHandoverRounds)
                                .arg(mean, 0, 'f', 2).arg(req, 0, 'f', 1),
                            offer);
                    } else {
                        const double nv = ctrlHandoverThrust(mean, m_thrHi);
                        ++m_handoverRound;
                        m_handoverThr = nv;
                        m_thrReq = nv;
                        m_thrTimer.start(kConfirmMs);
                        emit logMessage(QStringLiteral("[Ctrl] hand-over: thrust moved, writing %1 N again (attempt %2 of %3)")
                                            .arg(nv, 0, 'f', 1).arg(m_handoverRound).arg(kCtrlHandoverRounds));
                        writeWord(QStringLiteral("CAL_ctrlThrustN"), nv);
                    }
                } else {
                    endHandover();
                    m_notice.clear();
                    m_banner->setVisible(false);
                    emit logMessage(QStringLiteral("[Ctrl] hand-over thrust confirmed by read-back: %1 N").arg(req, 0, 'f', 1));
                    m_altModeReq = 0;
                    m_altOpClock.restart();
                    m_altModeTimer.start(kConfirmMs);
                    emit logMessage(QStringLiteral("[Ctrl] thrust by hand requested (CAL_ctrlAltMode = 0)"));
                    writeWord(QStringLiteral("CAL_ctrlAltMode"), 0.0);
                }
            } else {
                abortHandover(tr("Not switched to thrust by hand: the firmware reads CAL_ctrlThrustN back as %1 N (asked %2 N). "
                                 "Height hold stays in force.").arg(values.value(kThr), 0, 'f', 2).arg(req, 0, 'f', 1));
            }
        } else if (same) {
            m_notice.clear();
            m_banner->setVisible(false);
            emit logMessage(QStringLiteral("[Ctrl] thrust confirmed by read-back: %1 N").arg(req, 0, 'f', 2));
        } else {
            setNotice(tr("Thrust %1 N not in force: the firmware reads back %2 N.")
                          .arg(req, 0, 'f', 2).arg(values.value(kThr), 0, 'f', 2));
        }
    }

    const QString kAltSp = QStringLiteral("CAL_ctrlAltSpM");
    if (!std::isnan(m_altSpReq) && fresh && values.contains(kAltSp)) {
        const double req = m_altSpReq;
        m_altSpReq = qQNaN();
        m_altSpTimer.stop();
        if (ctrlSameValue(req, values.value(kAltSp))) {
            m_notice.clear();
            m_banner->setVisible(false);
            emit logMessage(QStringLiteral("[Ctrl] height setpoint confirmed by read-back: %1 m").arg(req, 0, 'f', 2));
        } else {
            setNotice(tr("Height setpoint %1 m not in force: the firmware reads back %2 m (limits %3 .. %4 m; the firmware "
                         "zeroes it whenever CAL_ctrlAltMode is not 1).")
                          .arg(req, 0, 'f', 2).arg(values.value(kAltSp), 0, 'f', 2).arg(m_altLo, 0, 'f', 1).arg(m_altHi, 0, 'f', 1));
        }
        m_altSpDirty = false;
    }

    syncEntryFromReadBack();
    updateInForce();
    updateControls();
}

// Mode in force: CtrlMode from the DAQ when the A2L has it (then it is as live as the
// samples), else the 2 Hz read-back of CAL_ctrlMode.
bool CtrlView::modeKnown() const
{
    if (m_idxMode >= 0)
        return m_prevMode >= 0 && !isStale();
    return m_prevMode >= 0 && m_haveCal && m_calAge.elapsed() <= kCalStaleMs;
}

// A mode that went 1 -> 0 on its own is reported once: after a trip the trip banner
// already says why, otherwise the vehicle state does.
void CtrlView::noteModeChange(int newMode)
{
    if (m_prevMode == 1 && newMode == 0 && m_modeReq < 0 && !(m_tripClock.isValid() && m_tripClock.elapsed() < 5000)) {
        setNotice(armed()
                      ? tr("The controller went back to SHADOW without a new trip: check the Motors tab (manual throttle) "
                           "and CtrlStatus.")
                      : tr("The controller went back to SHADOW because the vehicle left ARMED (now %1): the firmware "
                           "resets mode, setpoints and thrust.").arg(motorStateName(m_state)));
        m_entryDirty = false;
    }
    m_prevMode = newMode;
}

// The entry fields follow the firmware (e.g. back to 0 / 0 / hold after a
// disarm) unless the operator is typing or has an unapplied value.
void CtrlView::syncEntryFromReadBack()
{
    if (m_entryDirty || m_spPending)
        return;
    for (int i = 0; i < 3; ++i) {
        const QString n = QStringLiteral("CAL_ctrlAttSp_%1").arg(i);
        if (!m_cal.contains(n) || m_spin[i]->hasFocus())
            continue;
        const double v = m_cal.value(n);
        if (!std::isfinite(v))
            continue;
        QSignalBlocker b(m_spin[i]);
        if (i == 2) {
            const bool heading = ctrlYawIsHeading(v);
            QSignalBlocker bh(m_hold);
            m_hold->setChecked(!heading);
            if (heading)
                m_spin[2]->setValue(v);
        } else {
            m_spin[i]->setValue(qBound(m_spin[i]->minimum(), v, m_spin[i]->maximum()));
        }
    }
    if (m_cal.contains(QStringLiteral("CAL_ctrlAltSpM")) && !m_altSpDirty && !m_altSpin->hasFocus() && std::isnan(m_altSpReq)) {
        const double v = m_cal.value(QStringLiteral("CAL_ctrlAltSpM"));
        if (std::isfinite(v)) {
            QSignalBlocker b(m_altSpin);
            m_altSpin->setValue(qBound(m_altSpin->minimum(), v, m_altSpin->maximum()));
        }
    }
    if (m_cal.contains(QStringLiteral("CAL_ctrlThrustN")) && !m_thrSpin->hasFocus() && std::isnan(m_thrReq)) {
        const double v = m_cal.value(QStringLiteral("CAL_ctrlThrustN"));
        if (std::isfinite(v)) {
            QSignalBlocker b(m_thrSpin);
            m_thrSpin->setValue(qBound(m_thrSpin->minimum(), v, m_thrSpin->maximum()));
        }
    }
}

// ---------------------------------------------------------------------------
// UI state
// ---------------------------------------------------------------------------

QString CtrlView::entryDisabledReason() const
{
    if (!m_spOk)
        return tr("CAL_ctrlAttSp_* is not in the loaded A2L (firmware without controller wiring).");
    if (!m_connected)
        return tr("Not connected.");
    if (isStale())
        return tr("No live data (stale) - values are not entered blind.");
    if (!armed())
        return tr("Vehicle is %1: the firmware only keeps setpoints while ARMED (arm in the Motors tab or the footer).")
            .arg(motorStateName(m_state));
    if (!m_haveCal || m_calAge.elapsed() > kCalStaleMs)
        return tr("Waiting for the firmware read-back of CAL_ctrl*...");
    if (m_spPending)
        return tr("Waiting for the read-back of the setpoint...");
    return QString();
}

QString CtrlView::driveDisabledReason() const
{
    if (!m_modeOk)
        return tr("CAL_ctrlMode is not in the loaded A2L.");
    if (!m_connected)
        return tr("Not connected.");
    if (isStale())
        return tr("No live data (stale).");
    if (!armed())
        return tr("Drive needs the vehicle ARMED (now %1); the firmware writes the mode back to 0 otherwise.")
            .arg(motorStateName(m_state));
    if (m_manual == 1)
        return tr("Manual throttle is ON in the Motors tab; it wins over the controller.");
    if (!modeKnown() || !m_haveCal)
        return tr("Waiting for the firmware read-back of CAL_ctrlMode...");
    if (m_modeReq >= 0)
        return tr("Waiting for CAL_ctrlMode = %1 to be confirmed by read-back...").arg(m_modeReq);
    if (m_prevMode == 1)
        return QString();   // already driving: button is just the checked state
    return QString();
}

// Thrust follows the setpoint rule: only kept by the firmware while ARMED.
QString CtrlView::thrustDisabledReason() const
{
    if (!m_thrOk)
        return tr("CAL_ctrlThrustN is not in the loaded A2L.");
    if (!m_connected)
        return tr("Not connected.");
    if (isStale())
        return (m_heightEngaged && altUnavailableReason().isEmpty())
                   ? tr("No live data (stale) - height hold was engaged at the last sample: the thrust is set by the height "
                        "controller, the typed thrust is not in force. Shadow / DISARM still work.")
                   : tr("No live data (stale).");
    if (!armed())
        return tr("Vehicle is %1: the firmware keeps thrust only while ARMED and resets it to 0 otherwise.")
            .arg(motorStateName(m_state));
    if (!m_haveCal || m_calAge.elapsed() > kCalStaleMs)
        return tr("Waiting for the firmware read-back of CAL_ctrl*...");
    // While height hold is ENGAGED (CtrlStatus value 64) or a hand-over runs, the typed thrust is not what flies and
    // the only writer of CAL_ctrlThrustN is the hand-over sequence. Otherwise the hand word IS what flies (a
    // refused or unconfirmed request changes nothing), so the entry stays open.
    if (heightEngaged() || m_handover)
        return tr("Height hold is in force - thrust is set by the height controller; use Thrust by hand first.");
    if (m_altModeReq == 1)
        return tr("Waiting for the height request to be confirmed...");
    if (!std::isnan(m_thrReq))
        return tr("Waiting for the read-back of the thrust...");
    return QString();
}

// CtrlStatus value 64 of a live sample: the DAQ truth that the height controller has the thrust.
bool CtrlView::heightEngaged() const
{
    return m_heightEngaged && !isStale();
}

// What is in force is decided by value 64, never by the mode word alone.
bool CtrlView::heightInForce() const
{
    return heightEngaged();
}

void CtrlView::updateControls()
{
    const QString spReason = entryDisabledReason();
    const bool entry = spReason.isEmpty();
    for (int i = 0; i < 2; ++i)
        m_spin[i]->setEnabled(entry);
    m_hold->setEnabled(entry);
    m_spin[2]->setEnabled(entry && !m_hold->isChecked());
    m_applyBtn->setEnabled(entry);
    m_levelBtn->setEnabled(entry);
    m_reasonLbl->setText(spReason);
    m_reasonLbl->setVisible(!spReason.isEmpty());

    const bool knownMode = m_modeOk && modeKnown() && m_modeReq < 0;
    m_shadowBtn->setChecked(knownMode && m_prevMode == 0);
    m_driveBtn->setChecked(knownMode && m_prevMode == 1);
    // Shadow is the way out: available whenever there is a link, whatever else is unknown.
    m_shadowBtn->setEnabled(m_modeOk && m_connected && (m_prevMode != 0 || m_modeReq >= 0 || !knownMode));
    const QString driveReason = driveDisabledReason();
    m_driveBtn->setEnabled(driveReason.isEmpty() && m_prevMode == 0);
    const bool showReason = !driveReason.isEmpty() && !(m_prevMode == 1);
    m_driveReasonLbl->setText(driveReason);
    m_driveReasonLbl->setVisible(showReason);

    const QString thrReason = thrustDisabledReason();
    const bool thr = thrReason.isEmpty();
    m_thrSpin->setEnabled(thr);
    m_thrBtn->setEnabled(thr);
    m_thrReasonLbl->setText(thrReason);
    m_thrReasonLbl->setVisible(!thrReason.isEmpty());
    updateAlt();
}

void CtrlView::updateInForce()
{
    const bool calOk = m_haveCal && m_connected && m_calAge.isValid() && m_calAge.elapsed() <= kCalStaleMs;

    for (int i = 0; i < 3; ++i) {
        const QString n = QStringLiteral("CAL_ctrlAttSp_%1").arg(i);
        if (m_spPending) {
            m_inForce[i]->setText(tr("pending..."));
            m_inForce[i]->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
        } else if (!calOk || !m_cal.contains(n) || !std::isfinite(m_cal.value(n))) {
            m_inForce[i]->setText("--");
            m_inForce[i]->setStyleSheet(css(kColGrey));
        } else {
            const double v = m_cal.value(n);
            m_inForce[i]->setText(i == 2 && !ctrlYawIsHeading(v) ? tr("in force: hold")
                                                                 : tr("in force: %1 deg").arg(v, 0, 'f', 1));
            m_inForce[i]->setStyleSheet(QString());
        }
    }

    const bool dataStale = m_connected && m_haveSample && isStale() && altUnavailableReason().isEmpty();
    if (dataStale) {
        // Nothing is "in force" that cannot be seen: with the stream stalled the hold thrust may still be flying.
        m_thrInForce->setText(m_heightEngaged
                                  ? tr("hand value (not in force): %1 N\nin force: unknown (data stale)")
                                        .arg(m_cal.value(QStringLiteral("CAL_ctrlThrustN"), qQNaN()), 0, 'f', 2)
                                  : tr("in force: unknown (data stale)"));
        m_thrInForce->setStyleSheet(css(kColGrey));
    } else if (!std::isnan(m_thrReq)) {
        m_thrInForce->setText(tr("pending..."));
        m_thrInForce->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
    } else if (heightInForce() && calOk && m_cal.contains(QStringLiteral("CAL_ctrlThrustN"))) {
        // The typed word is NOT what flies while the height controller has (or is about to take) the thrust.
        const int age = thrustAgeMs();
        const double live = (age >= 0 && age <= kStaleMs) ? m_thrFast : qQNaN();
        m_thrInForce->setText(tr("hand value (not in force): %1 N\nin force: %2 N (CtrlThrustCmd)")
                                  .arg(m_cal.value(QStringLiteral("CAL_ctrlThrustN")), 0, 'f', 2)
                                  .arg(std::isfinite(live) ? QString::number(live, 'f', 2) : QStringLiteral("--")));
        m_thrInForce->setStyleSheet(QString());
    } else if (calOk && m_cal.contains(QStringLiteral("CAL_ctrlThrustN"))) {
        m_thrInForce->setText(tr("in force: %1 N").arg(m_cal.value(QStringLiteral("CAL_ctrlThrustN")), 0, 'f', 2));
        m_thrInForce->setStyleSheet(QString());
    } else {
        m_thrInForce->setText(tr("in force: --"));
        m_thrInForce->setStyleSheet(css(kColGrey));
    }

    if (m_modeReq >= 0) {
        m_modeLbl->setText(tr("Mode (CAL_ctrlMode): pending..."));
        m_modeLbl->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
    } else if (!m_modeOk) {
        m_modeLbl->setText(tr("Mode (CAL_ctrlMode): n/a"));
        m_modeLbl->setStyleSheet(css(kColGrey));
    } else if (!modeKnown()) {
        m_modeLbl->setText(tr("Mode (CAL_ctrlMode): --"));
        m_modeLbl->setStyleSheet(css(kColGrey));
    } else {
        m_modeLbl->setText(m_prevMode == 1 ? tr("Mode (CAL_ctrlMode): DRIVE") : tr("Mode (CAL_ctrlMode): SHADOW"));
        m_modeLbl->setStyleSheet(m_prevMode == 1 ? css(kColRed, true) : QString());
    }

    const double tilt = m_cal.value(QStringLiteral("CAL_ctrlTiltMaxDeg"), qQNaN());
    const double rmin = m_cal.value(QStringLiteral("CAL_ctrlRpmMin"), qQNaN());
    if (calOk && std::isfinite(tilt) && std::isfinite(rmin)) {
        m_limitLbl->setText(tr("tilt limit +-%1 deg, rpm min %2").arg(tilt, 0, 'f', 1).arg(rmin, 0, 'f', 0));
        m_limitLbl->setStyleSheet(QString());
    } else {
        m_limitLbl->setText(tr("tilt limit / rpm min: --"));
        m_limitLbl->setStyleSheet(css(kColGrey));
    }
    updateAlt();
}

void CtrlView::setNotice(const QString &text)
{
    m_notice = text;
    m_banner->setText(text);
    m_banner->setVisible(!text.isEmpty());
    if (!text.isEmpty())
        emit logMessage(QStringLiteral("[Ctrl] ") + text);
}

// ---------------------------------------------------------------------------
// operator actions
// ---------------------------------------------------------------------------

void CtrlView::writeWord(const QString &name, double value)
{
    emit writeCharRequested(name, value);
}

void CtrlView::onHoldToggled(bool hold)
{
    Q_UNUSED(hold);
    m_entryDirty = true;
    updateControls();
}

void CtrlView::onApply()
{
    if (!entryDisabledReason().isEmpty()) {
        updateControls();
        return;
    }
    double v[3] = { m_spin[0]->value(), m_spin[1]->value(),
                    m_hold->isChecked() ? -1.0 : m_spin[2]->value() };
    const double tilt = m_cal.value(QStringLiteral("CAL_ctrlTiltMaxDeg"), qQNaN());
    const double tiltGate = std::isfinite(tilt) ? tilt : m_spin[0]->maximum();
    const char *names[2] = { "Roll", "Pitch" };
    for (int i = 0; i < 2; ++i) {
        if (!ctrlTiltWritable(v[i], tiltGate)) {
            setNotice(tr("%1 %2 deg exceeds the firmware tilt limit of +-%3 deg - nothing sent.")
                          .arg(tr(names[i])).arg(v[i], 0, 'f', 1).arg(tiltGate, 0, 'f', 1));
            return;
        }
    }
    if (!m_hold->isChecked() && !ctrlYawWritable(v[2])) {
        setNotice(tr("Yaw %1 deg is not a heading (0..360) - nothing sent. Tick 'Hold current heading' to keep the heading.")
                      .arg(v[2], 0, 'f', 1));
        return;
    }
    m_notice.clear();
    m_banner->setVisible(false);
    for (int i = 0; i < 3; ++i)
        m_spReq[i] = v[i];
    m_spPending = true;
    m_spTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] setpoint requested: roll %1, pitch %2, yaw %3")
                        .arg(v[0], 0, 'f', 1).arg(v[1], 0, 'f', 1).arg(v[2], 0, 'f', 1));
    for (int i = 0; i < 3; ++i)
        writeWord(QStringLiteral("CAL_ctrlAttSp_%1").arg(i), v[i]);
    updateInForce();
    updateControls();
}

void CtrlView::onLevel()
{
    if (!entryDisabledReason().isEmpty()) {
        updateControls();
        return;
    }
    {
        QSignalBlocker b0(m_spin[0]), b1(m_spin[1]), b2(m_hold);
        m_spin[0]->setValue(0.0);
        m_spin[1]->setValue(0.0);
        m_hold->setChecked(true);
    }
    onApply();
}

void CtrlView::onSetThrust()
{
    if (!thrustDisabledReason().isEmpty()) {
        updateControls();
        return;
    }
    const double v = m_thrSpin->value();
    if (!ctrlThrustWritable(v, m_thrHi)) {
        setNotice(tr("Thrust %1 N is outside 0..%2 N - nothing sent.").arg(v, 0, 'f', 2).arg(m_thrHi, 0, 'f', 1));
        return;
    }
    m_notice.clear();
    m_banner->setVisible(false);
    m_thrReq = v;
    m_thrTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] thrust requested: %1 N").arg(v, 0, 'f', 2));
    writeWord(QStringLiteral("CAL_ctrlThrustN"), v);
    updateInForce();
    updateControls();
}

void CtrlView::onShadowClicked()
{
    if (!m_connected || !m_modeOk) {
        updateControls();
        return;
    }
    m_notice.clear();
    m_banner->setVisible(false);
    // Shadow purges every queued CAL_ctrl* write (XcpPanel), and the firmware itself clears
    // CAL_ctrlAltMode and CAL_ctrlAltSpM on Shadow (fw 1.19.38): drop our height requests, so
    // nothing is reported as "not confirmed".
    m_shadowHeld = heightEngaged() || m_prevAltMode == 1 || m_altModeReq == 1;
    m_shadowClock.restart();    // the 1 -> 0 of the mode word that follows is ours, not "ended by the firmware"
    m_forceThr = qQNaN();       // a 'switch anyway' offer is withdrawn
    m_forceTimer.stop();
    endHandover();              // also drops the hand-over's thrust write, which is purged with the rest
    m_altModeReq = -1;
    m_altSpReq = qQNaN();
    m_altModeTimer.stop();
    m_altSpTimer.stop();
    m_modeReq = 0;
    m_modeTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] SHADOW requested (CAL_ctrlMode = 0)"));
    writeWord(QStringLiteral("CAL_ctrlMode"), 0.0);   // XcpPanel: purges queued ctrl writes, priority
    updateInForce();
    updateControls();
}

void CtrlView::onDriveClicked()
{
    if (!driveDisabledReason().isEmpty()) {
        updateControls();
        return;
    }
    const double thrust = m_cal.value(QStringLiteral("CAL_ctrlThrustN"), qQNaN());
    const double tilt   = m_cal.value(QStringLiteral("CAL_ctrlTiltMaxDeg"), qQNaN());
    const double rmin   = m_cal.value(QStringLiteral("CAL_ctrlRpmMin"), qQNaN());
    auto num = [](double v, int d) { return std::isfinite(v) ? QString::number(v, 'f', d) : QStringLiteral("?"); };
    QString heightText;
    if (altUnavailableReason().isEmpty()) {
        const CtrlHoverBand band = ctrlHoverBand(m_cal.value(QStringLiteral("CAL_ctrlHoverN"), qQNaN()));
        heightText = tr("Height mode after this: BY HAND (CAL_ctrlAltMode = 0; the firmware clears it on every Shadow). "
                        "The thrust above is what the motors get. Height hold is requested afterwards in the Height group; "
                        "engage only in a steady hover: climb rate within 0.25 m/s, level, typed thrust x tilt inside "
                        "%1 .. %2 N (hover %3 N +-18 %). If it is refused, nothing changes and the typed thrust stays "
                        "in force.\n\n")
                         .arg(band.lo, 0, 'f', 1).arg(band.hi, 0, 'f', 1).arg(band.hover, 0, 'f', 1);
    }
    const auto answer = QMessageBox::question(
        this, tr("Drive the motors from the flight controller?"),
        tr("This sets CAL_ctrlMode = 1: the flight controller drives the motors from now on.\n\n"
           "Collective thrust %1 N (0 is the normal start: the motors go to the rpm minimum, then raise the thrust), tilt limit +-%2 deg, rpm minimum %3 rpm per motor.\n\n"
           "%4Shadow (or DISARM) takes it away again; the firmware also drops it on a trip.\n\nDrive?")
            .arg(num(thrust, 2), num(tilt, 1), num(rmin, 0), heightText),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes || !m_connected || !driveDisabledReason().isEmpty())
        return;
    m_notice.clear();
    m_banner->setVisible(false);
    m_modeReq = 1;
    m_modeTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] DRIVE requested (CAL_ctrlMode = 1)"));
    writeWord(QStringLiteral("CAL_ctrlMode"), 1.0);
    updateInForce();
    updateControls();
}

// ---------------------------------------------------------------------------
// height hold (fw >= 1.19.38)
// ---------------------------------------------------------------------------

// Empty = every A2L name the Height group needs is there.
QString CtrlView::altUnavailableReason() const
{
    QStringList missing;
    if (!m_modeOk)      missing << QStringLiteral("CAL_ctrlMode");
    if (!m_thrOk)       missing << QStringLiteral("CAL_ctrlThrustN");
    if (!m_altModeOk)   missing << QStringLiteral("CAL_ctrlAltMode");
    if (!m_altSpOk)     missing << QStringLiteral("CAL_ctrlAltSpM");
    if (m_idxThrCmd < 0)    missing << QStringLiteral("CtrlThrustCmd");
    if (m_idxAltSpDown < 0) missing << QStringLiteral("CtrlAltSpDown");
    if (m_idxPosDown < 0)   missing << QStringLiteral("NavPosDown");
    if (m_idxVelDown < 0)   missing << QStringLiteral("NavVelDown");
    if (m_idxVertOk < 0)    missing << QStringLiteral("NavVerticalOk");
    if (missing.isEmpty())
        return QString();
    return tr("Height hold is not part of the loaded A2L (missing: %1; needs fw 1.19.38 or later). "
              "This group stays inert.").arg(missing.join(QStringLiteral(", ")));
}

// CAL_ctrlAltMode as read back, current (polled at 2 Hz, >3 s old = unknown).
bool CtrlView::altModeKnown() const
{
    return m_connected && m_altModeOk && m_prevAltMode >= 0 && m_haveCal && m_calAge.isValid()
        && m_calAge.elapsed() <= kCalStaleMs;
}

// Snapshot of everything the engage interlock looks at. Roll, pitch and vertical speed come from the
// per-sample path and count only while that sample is younger than 200 ms.
CtrlHeightGate CtrlView::buildGate() const
{
    CtrlHeightGate g;
    g.connected = m_connected;
    g.stale = isStale();
    g.armed = armed();
    g.modeKnown = m_modeOk && modeKnown() && m_modeReq < 0;
    g.driving = m_prevMode == 1 ? 1 : 0;
    g.manual = m_manual;
    g.vertOk = m_vertOk;
    const bool calOk = m_haveCal && m_calAge.isValid() && m_calAge.elapsed() <= kCalStaleMs;
    g.handThrust = calOk ? m_cal.value(QStringLiteral("CAL_ctrlThrustN"), qQNaN()) : qQNaN();
    g.hover = m_cal.value(QStringLiteral("CAL_ctrlHoverN"), qQNaN());
    const int age = fastAgeMs();
    if (age >= 0 && age <= kCtrlHandoverMaxAgeMs) {
        g.rollDeg = m_rollFast;     // AttRoll [deg]
        g.pitchDeg = m_pitchFast;   // AttPitch [deg]
        g.velDown = m_velFast;      // NavVelDown [m/s]
    }
    g.altKnown = altModeKnown();
    g.altMode = m_prevAltMode;
    g.engaged = heightEngaged();
    g.pending = m_altModeReq >= 0 || m_handover;
    g.thrPending = !std::isnan(m_thrReq);
    return g;
}

QString CtrlView::altEngageReason() const
{
    return ctrlHeightEngageReason(buildGate());
}

// Why "Thrust by hand" cannot be used right now (empty = it can).
QString CtrlView::altByHandReason() const
{
    if (!m_connected)
        return tr("Not connected.");
    if (isStale())
        return tr("No live data (stale): the thrust to hand over is not known. Shadow / DISARM still work.");
    if (!armed())
        return tr("Vehicle is %1: the firmware has ended height hold.").arg(motorStateName(m_state));
    if (!altModeKnown())
        return tr("Waiting for the firmware read-back of CAL_ctrlAltMode...");
    if (!heightEngaged() && m_prevAltMode != 1)
        return tr("Height hold is not in force.");
    if (m_altModeReq >= 0 || m_handover)
        return tr("Waiting for the hand-over to be confirmed...");
    if (!std::isnan(m_thrReq))
        return tr("Waiting for the read-back of the thrust...");
    const int age = thrustAgeMs();
    if (age < 0)
        return tr("No usable CtrlThrustCmd: the thrust cannot be handed over continuously. Shadow / DISARM still work.");
    if (age > kCtrlHandoverMaxAgeMs)
        return tr("The newest CtrlThrustCmd sample is %1 ms old (limit %2 ms): the thrust cannot be handed over continuously. "
                  "Shadow / DISARM still work.").arg(age).arg(kCtrlHandoverMaxAgeMs);
    double mean = 0.0;
    if (!ctrlMeanRecent(m_thrHist, kCtrlHandoverWindowMs, kCtrlHandoverMinSamples, &mean)
        || std::isnan(ctrlHandoverThrust(mean, m_thrHi)))
        return tr("Fewer than %1 CtrlThrustCmd samples in the last %2 ms: no steady value to hand over. "
                  "Shadow / DISARM still work.").arg(kCtrlHandoverMinSamples).arg(kCtrlHandoverWindowMs);
    return QString();
}

QString CtrlView::altSetpointReason() const
{
    if (!m_connected)
        return tr("Not connected.");
    if (isStale())
        return tr("No live data (stale) - values are not entered blind.");
    if (!armed())
        return tr("Vehicle is %1: the firmware has ended height hold.").arg(motorStateName(m_state));
    if (!altModeKnown())
        return tr("Waiting for the firmware read-back of CAL_ctrlAltMode...");
    if (!heightEngaged() || m_altModeReq >= 0 || m_handover)
        return tr("The setpoint only applies while height hold is engaged (CtrlStatus value 64).");
    if (!std::isnan(m_altSpReq))
        return tr("Waiting for the read-back of the height setpoint...");
    return QString();
}

void CtrlView::showAltStale()
{
    const QString t = (m_connected && m_haveSample) ? tr("unknown (data stale)") : QStringLiteral("--");
    for (QLabel *l : { m_hErr, m_hVel, m_hThr, m_hVertOk }) {
        l->setText(t);
        l->setStyleSheet(css(kColGrey));
    }
    m_altWarnLbl->setVisible(false);   // a stale value is not shown as live
}

void CtrlView::updateAlt()
{
    if (!m_altBox || !m_altSpin)
        return;
    const QString unavail = altUnavailableReason();
    const bool avail = unavail.isEmpty();
    m_altBindLbl->setText(unavail);
    m_altBindLbl->setVisible(!avail);

    const bool calOk = m_haveCal && m_connected && m_calAge.isValid() && m_calAge.elapsed() <= kCalStaleMs;
    const bool known = avail && altModeKnown() && m_altModeReq < 0 && !m_handover;
    const bool engaged = avail && heightEngaged();
    // In height hold = engaged (value 64, DAQ truth) or the mode word reads 1 (requested, not confirmed).
    const bool inHold = avail && armed() && (engaged || (known && m_prevAltMode == 1));
    const bool dataStale = avail && m_connected && m_haveSample && isStale();
    const bool refusalWindow = m_refusalClock.isValid() && m_refusalClock.elapsed() < 1500;
    if (dataStale)
        showAltStale();   // the read-outs follow every refresh, not only the 500 ms stale timer

    // mode label: what is in force is decided by CtrlStatus value 64, never by the mode word alone
    if (!avail) {
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): n/a"));
        m_altModeLbl->setStyleSheet(css(kColGrey));
    } else if (dataStale) {
        // Before every other branch: with the stream stalled neither the engaged state nor the mode is known.
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): unknown (data stale)"));
        m_altModeLbl->setStyleSheet(css(kColGrey));
    } else if (m_handover) {
        m_altModeLbl->setText(tr("Height mode: handing over %1 N...").arg(m_handoverThr, 0, 'f', 1));
        m_altModeLbl->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
    } else if (m_altModeReq >= 0) {
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): pending..."));
        m_altModeLbl->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
    } else if (engaged) {
        m_altModeLbl->setText(known && m_prevAltMode == 0
                                  ? tr("Height mode (CAL_ctrlAltMode): ENGAGED (CtrlStatus value 64) - the mode word reads 0")
                                  : tr("Height mode (CAL_ctrlAltMode): ENGAGED (CtrlStatus value 64)"));
        m_altModeLbl->setStyleSheet(css(kColRed, true));
    } else if (!known) {
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): --"));
        m_altModeLbl->setStyleSheet(css(kColGrey));
    } else if (m_prevAltMode == 1 && !refusalWindow) {
        // Should not happen with the firmware contract (a request either engages or is cleared).
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): requested - not confirmed (the mode word reads 1, "
                                 "CtrlStatus value 64 is not set); the typed thrust stays in force"));
        m_altModeLbl->setStyleSheet(css(kColAmber, true));
    } else {
        m_altModeLbl->setText(tr("Height mode (CAL_ctrlAltMode): BY HAND"));
        m_altModeLbl->setStyleSheet(QString());
    }

    // selector
    m_altHoldBtn->setChecked(engaged);
    m_altHandBtn->setChecked(known && !engaged && m_prevAltMode == 0);
    const QString engage = avail ? altEngageReason() : QString();
    const QString byHand = avail ? altByHandReason() : QString();
    m_altHoldBtn->setEnabled(avail && engage.isEmpty());
    m_altHandBtn->setEnabled(avail && byHand.isEmpty());
    QString reason;
    if (avail)
        reason = inHold ? byHand : engage;
    m_altReasonLbl->setText(reason);
    m_altReasonLbl->setVisible(!reason.isEmpty());

    // the value that will be handed over, shown before the operator asks for it
    if (avail && inHold) {
        double mean = 0.0;
        const int age = thrustAgeMs();
        const bool ok = !isStale() && age >= 0 && age <= kCtrlHandoverMaxAgeMs
                        && ctrlMeanRecent(m_thrHist, kCtrlHandoverWindowMs, kCtrlHandoverMinSamples, &mean);
        const double hv = ok ? ctrlHandoverThrust(mean, m_thrHi) : qQNaN();
        m_altHandLbl->setText(std::isfinite(hv)
                                  ? tr("Hand-over thrust: %1 N (mean of CtrlThrustCmd over the last 200 ms)").arg(hv, 0, 'f', 1)
                                  : tr("Hand-over thrust: --"));
        m_altHandLbl->setVisible(true);
    } else {
        m_altHandLbl->setVisible(false);
    }

    // "switch anyway": only offered right after an aborted hand-over, only while height hold lasts
    // Cleared when the data goes stale, value 64 goes away, the vehicle leaves ARMED / Drive, a trip or Shadow
    // happens (those clear it elsewhere too). Kept when value 16 (frozen) appears: switching to the typed
    // thrust is exactly what the operator should do then - with the CURRENT mean, taken at the click.
    if (!(avail && armed() && engaged && m_prevMode == 1) || m_handover) {
        m_forceThr = qQNaN();
        m_forceTimer.stop();
    }
    m_altForceBtn->setVisible(std::isfinite(m_forceThr));
    m_altForceBtn->setEnabled(std::isfinite(m_forceThr));
    if (std::isfinite(m_forceThr))
        m_altForceBtn->setText(tr("Switch anyway (current thrust)"));   // no number: the value is taken at the click

    // setpoint
    const QString spReason = avail ? altSetpointReason() : unavail;
    const bool spOk = avail && spReason.isEmpty();
    m_altSpin->setEnabled(spOk);
    m_altSetBtn->setEnabled(spOk);
    m_altUpBtn->setEnabled(spOk);
    m_altDownBtn->setEnabled(spOk);
    const QString kSp = QStringLiteral("CAL_ctrlAltSpM");
    if (dataStale) {
        m_altSpInForce->setText(tr("setpoint in force: unknown (data stale)"));
        m_altSpInForce->setStyleSheet(css(kColGrey));
    } else if (!std::isnan(m_altSpReq)) {
        m_altSpInForce->setText(tr("setpoint in force: pending..."));
        m_altSpInForce->setStyleSheet(QStringLiteral("QLabel { font-style: italic; }"));
    } else if (avail && calOk && m_cal.contains(kSp) && std::isfinite(m_cal.value(kSp))) {
        m_altSpInForce->setText(tr("setpoint in force: %1 m (relative)").arg(m_cal.value(kSp), 0, 'f', 2));
        m_altSpInForce->setStyleSheet(QString());
    } else {
        m_altSpInForce->setText(tr("setpoint in force: --"));
        m_altSpInForce->setStyleSheet(css(kColGrey));
    }

    // tuning words as read back (edited in the Calibration tab)
    auto cal = [&](const char *n) {
        const QString k = QString::fromLatin1(n);
        return (calOk && m_cal.contains(k) && std::isfinite(m_cal.value(k))) ? m_cal.value(k) : qQNaN();
    };
    auto num = [](double v, int d) { return std::isfinite(v) ? QString::number(v, 'f', d) : QStringLiteral("--"); };
    const double hover = cal("CAL_ctrlHoverN");
    // Hover cell: while engaged the value the firmware latched at engagement (what flies), otherwise the live
    // word; a word outside 8..16 N is replaced by 11.8 N and the cell says so.
    const CtrlHoverBand hb = ctrlHoverBand(hover);
    if (dataStale) {
        m_hHover->setText(tr("unknown (data stale)"));
        m_hHover->setStyleSheet(css(kColGrey));
        m_hHover->setToolTip(QString());
    } else if (engaged && std::isfinite(m_hoverLatched)) {
        m_hHover->setText(QString::asprintf("%.2f (latched)", m_hoverLatched));
        m_hHover->setStyleSheet(QString());
        m_hHover->setToolTip(tr("Hover feed-forward latched at engagement; changing CAL_ctrlHoverN now has no effect until the "
                                "next engagement (the word reads %1 N).").arg(num(hover, 2)));
    } else if (!std::isfinite(hover)) {
        m_hHover->setText(QStringLiteral("--"));
        m_hHover->setStyleSheet(css(kColGrey));
        m_hHover->setToolTip(QString());
    } else {
        m_hHover->setText(hb.substituted ? QString::asprintf("%.2f (assumed)", hb.hover) : QString::asprintf("%8.2f", hb.hover));
        m_hHover->setStyleSheet(hb.substituted ? css(kColAmber, true) : QString());
        m_hHover->setToolTip(hb.substituted ? tr("CAL_ctrlHoverN reads %1 N, outside the accepted 8..16 N: 11.8 N is assumed "
                                                 "(also for the engage band).").arg(hover, 0, 'f', 2)
                                            : QString());
    }
    m_hGains->setText(tr("Kp %1 N/m  Kd %2 N/(m/s)  Ki %3 N/(m s)")
                          .arg(num(cal("CAL_ctrlAltKp"), 2), num(cal("CAL_ctrlAltKd"), 2), num(cal("CAL_ctrlAltKi"), 2)));
    m_hGains->setStyleSheet(calOk ? QString() : css(kColGrey));

    // CtrlStatus value 16: information, not a trip
    const bool warn = m_heightFrozen && !isStale();
    m_altWarnLbl->setText(tr("Height estimate invalid - thrust frozen (CtrlStatus value 16; information, not a trip)."));
    m_altWarnLbl->setVisible(warn);
}

void CtrlView::abortHandover(const QString &why)
{
    endHandover();
    setNotice(why);
}

// After three drifting rounds the operator is not left stuck: the notice offers "switch anyway" with the
// current mean as an explicit second click (a button for 5 s, gone on any state change).
void CtrlView::abortHandoverWithOffer(const QString &why, double offer)
{
    abortHandover(why);
    if (std::isfinite(offer)) {
        m_forceThr = offer;
        m_forceTimer.start(5000);
    }
}

// Request: the values at the click are kept for the refusal text, nothing is assumed engaged until value 64.
void CtrlView::onAltHoldClicked()
{
    if (!altUnavailableReason().isEmpty() || !altEngageReason().isEmpty()) {
        updateControls();
        return;
    }
    m_reqSnapshot = buildGate();
    m_altReqClock.restart();
    m_altReqPcMs = m_pcClock.elapsed();   // value 32 only counts if it appeared after this
    m_engagedSeen = false;
    m_refusalPosted = false;
    m_notice.clear();
    m_banner->setVisible(false);
    m_altSpDirty = false;
    m_altModeReq = 1;
    m_altModeTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] HEIGHT HOLD requested (CAL_ctrlAltMode = 1)"));
    writeWord(QStringLiteral("CAL_ctrlAltMode"), 1.0);
    updateInForce();
    updateControls();
}

// A refused request is cancelled by the firmware (it clears CAL_ctrlAltMode itself and shows CtrlStatus value 32
// for ~300 ms): say why, from the values at the click, and keep saying it until dismissed or replaced.
// fromSample = seen in the per-sample status, before the read-back could tell.
void CtrlView::postRefusal(bool fromSample)
{
    if (m_refusalPosted)
        return;
    m_refusalPosted = true;
    m_refusalClock.restart();     // the mode word's 1 -> 0 / a read-back that still says 1 belong to this refusal
    m_altReqClock.invalidate();
    const QString text = tr("Height hold refused: %1. Nothing changed - the typed thrust stays in force.")
                             .arg(ctrlHeightRefusalReason(m_reqSnapshot));
    m_altRefusalLbl->setText(text);
    m_altRefusalLbl->setVisible(true);
    m_altRefusalClose->setVisible(true);
    m_altRefusalClose->setEnabled(true);
    emit logMessage(QStringLiteral("[Ctrl] ") + text);
    if (fromSample) {
        m_altModeReq = -1;
        m_altModeTimer.stop();
        m_prevAltMode = -1;
        emit readBackRequested();
    }
    updateInForce();
    updateControls();
}

// Value 64 disappeared without an operator action, a disarm, a trip or a dropped Drive: the firmware lost the
// hold (e.g. attitude estimate unusable). The typed thrust flies now - say so, with the number. An ordinary
// refusal never gets here: value 64 was never set.
void CtrlView::postLost()
{
    m_lostClock.restart();
    m_lostShown = true;
    const double x = std::isfinite(m_thrFast) ? m_thrFast : m_cal.value(QStringLiteral("CAL_ctrlThrustN"), qQNaN());
    setNotice(tr("Height hold LOST - the typed thrust is in force now: %1 N (CtrlStatus value 64 went away without "
                 "an operator action; a new request is needed).")
                  .arg(std::isfinite(x) ? QString::number(x, 'f', 1) : QStringLiteral("--")));
    updateInForce();
    updateControls();
}

// Two steps, never one: leaving height hold hands the thrust word to the firmware at once with
// whatever value it holds, so first write the thrust in force into it and wait for its read-back.
void CtrlView::onAltByHandClicked()
{
    if (!altUnavailableReason().isEmpty()) {
        updateControls();
        return;
    }
    // The value is the MEAN of the per-sample CtrlThrustCmd over the last 200 ms (>= 5 samples, the newest
    // younger than 200 ms on the PC clock; samples whose NavTickMs repeats do not count as new). Otherwise
    // the hand-over is refused with the reason.
    if (const QString why = altByHandReason(); !why.isEmpty()) {
        if (heightEngaged() || m_prevAltMode == 1)     // a refusal the operator can act on is said out loud
            setNotice(tr("Not switched to thrust by hand: %1").arg(why));
        updateControls();
        return;
    }
    double mean = 0.0;
    ctrlMeanRecent(m_thrHist, kCtrlHandoverWindowMs, kCtrlHandoverMinSamples, &mean);
    const double hv = ctrlHandoverThrust(mean, m_thrHi);
    if (!ctrlThrustWritable(hv, m_thrHi)) {
        setNotice(tr("The thrust cannot be handed over: no usable CtrlThrustCmd."));
        return;
    }
    startHandover(hv, false);
}

// "Switch anyway": the explicit second click after three drifting rounds. The same two writes, without the
// drift check, but with the value taken NOW: the current 200 ms mean of >= 5 fresh samples (board tick advancing),
// and only while height hold is engaged (value 64 in a live sample) and the vehicle is ARMED and driving. Value 16
// (frozen) does not prevent it - it is the reason to switch. Otherwise it refuses with a message.
void CtrlView::onAltForceClicked()
{
    if (!std::isfinite(m_forceThr))
        return;
    m_forceThr = qQNaN();
    m_forceTimer.stop();
    QString why;
    if (!armed() || m_prevMode != 1 || m_modeReq >= 0 || m_handover)
        why = tr("the vehicle is not ARMED and driving any more");
    else if (!heightEngaged())
        why = tr("height hold is no longer engaged (CtrlStatus value 64 is not set in a live sample)");
    else if (const QString r = altByHandReason(); !r.isEmpty())
        why = r;
    if (!why.isEmpty()) {
        setNotice(tr("Not switched to thrust by hand: %1").arg(why));
        updateControls();
        return;
    }
    double mean = 0.0;
    ctrlMeanRecent(m_thrHist, kCtrlHandoverWindowMs, kCtrlHandoverMinSamples, &mean);
    const double hv = ctrlHandoverThrust(mean, m_thrHi);
    if (!ctrlThrustWritable(hv, m_thrHi)) {
        setNotice(tr("Not switched to thrust by hand: no usable CtrlThrustCmd."));
        updateControls();
        return;
    }
    startHandover(hv, true);
}

void CtrlView::startHandover(double hv, bool force)
{
    m_notice.clear();
    m_banner->setVisible(false);
    m_forceThr = qQNaN();
    m_forceTimer.stop();
    m_handoverRound = 1;
    m_handover = true;
    m_handoverForce = force;
    m_handoverThr = hv;
    m_thrReq = hv;
    m_thrTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] hand-over%1: thrust %2 N requested (step 1 of 2), then CAL_ctrlAltMode = 0")
                        .arg(force ? QStringLiteral(" (switch anyway)") : QString()).arg(hv, 0, 'f', 1));
    writeWord(QStringLiteral("CAL_ctrlThrustN"), hv);
    updateInForce();
    updateControls();
}

void CtrlView::onAltSetpoint()
{
    if (!altUnavailableReason().isEmpty() || !altSetpointReason().isEmpty()) {
        updateControls();
        return;
    }
    const double v = m_altSpin->value();
    if (!std::isfinite(v) || v < m_altLo || v > m_altHi) {
        setNotice(tr("Height setpoint %1 m is outside %2 .. %3 m - nothing sent.")
                      .arg(v, 0, 'f', 2).arg(m_altLo, 0, 'f', 1).arg(m_altHi, 0, 'f', 1));
        return;
    }
    m_notice.clear();
    m_banner->setVisible(false);
    m_altSpReq = v;
    m_altSpTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] height setpoint requested: %1 m").arg(v, 0, 'f', 2));
    writeWord(QStringLiteral("CAL_ctrlAltSpM"), v);
    updateInForce();
    updateControls();
}

// Nudges start from the setpoint in force (read-back), never from the entry's text.
void CtrlView::onAltNudge(double delta)
{
    if (!altUnavailableReason().isEmpty() || !altSetpointReason().isEmpty()) {
        updateControls();
        return;
    }
    const double base = m_cal.value(QStringLiteral("CAL_ctrlAltSpM"), qQNaN());
    const double target = ctrlNudgeTarget(base, delta, m_altLo, m_altHi);
    if (std::isnan(target)) {
        setNotice(tr("No read-back of CAL_ctrlAltSpM yet - nudge not sent."));
        return;
    }
    if (ctrlSameValue(target, base)) {
        setNotice(tr("The height setpoint is already at its limit (%1 m) - nothing sent.").arg(base, 0, 'f', 2));
        return;
    }
    m_notice.clear();
    m_banner->setVisible(false);
    m_altSpDirty = false;
    m_altSpReq = target;
    m_altSpTimer.start(kConfirmMs);
    emit logMessage(QStringLiteral("[Ctrl] height setpoint nudge: %1 -> %2 m").arg(base, 0, 'f', 2).arg(target, 0, 'f', 2));
    writeWord(QStringLiteral("CAL_ctrlAltSpM"), target);
    updateInForce();
    updateControls();
}

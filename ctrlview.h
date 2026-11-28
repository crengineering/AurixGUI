#ifndef CTRLVIEW_H
#define CTRLVIEW_H

#include <QWidget>
#include <QVector>
#include <QString>
#include <QMap>
#include <QElapsedTimer>
#include <QTimer>
#include "a2lmodel.h"
#include "ctrlmath.h"
#include "xcpclient.h"

class QLabel;
class QPushButton;
class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class PlotWidget;

// Flight-controller operation, part of the "Attitude" tab: attitude setpoints
// (roll / pitch / yaw), Shadow / Drive switch, collective thrust, and the
// immediate feedback (setpoint vs actual as numbers and as three short live
// plots, controller request vs measured rpm, CtrlStatus / CtrlTrips).
//
// Everything is resolved BY NAME against the loaded A2L (CAL_ctrl*, Ctrl*,
// Att*, Esc*). This widget does no XCP I/O: it emits writeCharRequested() /
// readBackRequested() and XcpPanel performs and logs them, like MotorView.
//
// Firmware contract (A2L CAL_ctrl* descriptions): CAL_ctrlMode and the setpoints
// are only kept while ARMED; the firmware resets them in every other state and
// when the controller request is unusable (a "trip"). So nothing here is
// believed until read back: the values shown as "in force" are the read-back,
// never the typed text, and the entry is disabled with a visible reason unless
// the vehicle is ARMED.
class CtrlView : public QWidget
{
    Q_OBJECT

public:
    explicit CtrlView(QWidget *parent = nullptr);

    void setAvailable(const QVector<A2lMeas> &meas);
    void setCharsAvailable(const QVector<A2lChar> &chars);

public slots:
    void setConnected(bool connected);
    void feedSample(const XcpClient::Measurements &m);
    // Called by XcpPanel for EVERY valid DAQ sample (feedSample only gets the ~10 Hz display
    // ones): keeps the newest CtrlThrustCmd and its receive time for the hand-over.
    void noteSample(const XcpClient::Measurements &m);
    // Read-back of the CAL_ctrl* words by name. fresh = the read was issued
    // after the last CAL_ctrl* write was enqueued (a stale reply never confirms
    // a pending request).
    void onCharsRead(const QMap<QString, double> &values, bool fresh);
    // CAL_motorManual from the Motors tab's read-back: manual wins over the controller.
    void onMotorCharsRead(const QMap<QString, quint32> &values, bool fresh);

signals:
    void writeCharRequested(const QString &name, double value);
    void readBackRequested();
    void logMessage(const QString &text);

private:
    struct AxisUi {
        QLabel *sp = nullptr, *act = nullptr, *err = nullptr,
               *omSoll = nullptr, *tau = nullptr, *tauI = nullptr;
        PlotWidget *plot = nullptr;
        int serSp = -1, serAct = -1;
    };
    struct MotorUi {
        QLabel *req = nullptr, *meas = nullptr, *diff = nullptr;
    };

    void buildUi();
    void applyFirmwareWord(const QString &name, double v);
    void applyRanges();
    void syncEntryFromReadBack();
    void updateControls();
    void updateInForce();
    void showReadoutsStale();
    void checkStale();
    bool isStale() const;
    bool armed() const { return m_state == 2; }
    QString entryDisabledReason() const;
    QString driveDisabledReason() const;
    QString thrustDisabledReason() const;
    bool modeKnown() const;
    void noteModeChange(int newMode);

    // ---- height hold (fw >= 1.19.38) ----
    QString altUnavailableReason() const;   // empty = names present in the A2L
    bool altModeKnown() const;
    QString altEngageReason() const;
    QString altByHandReason() const;
    QString altSetpointReason() const;
    void updateAlt();
    void showAltStale();
    void onAltHoldClicked();
    void onAltByHandClicked();
    void onAltSetpoint();
    void onAltNudge(double delta);
    void abortHandover(const QString &why);
    bool heightEngaged() const;             // CtrlStatus value 64 in a live sample (DAQ truth)
    bool heightInForce() const;             // requested (mode 1 read back) or engaged
    CtrlHeightGate buildGate() const;       // the engage interlock's inputs right now
    void postRefusal(bool fromSample);      // a request was refused: say why, until dismissed or replaced
    void postLost();                        // value 64 went away without an operator action
    void onAltForceClicked();
    void startHandover(double hv, bool force);
    void abortHandoverWithOffer(const QString &why, double offer);
    int  fastAgeMs() const;                 // age of the newest per-sample update (-1 = none)
    bool checkHandoverAlive();              // ends the hand-over silently when ARMED / Drive is gone
    void endHandover();
    int  thrustAgeMs() const;               // age of the newest CtrlThrustCmd sample (-1 = none)

    void onApply();
    void onLevel();
    void onHoldToggled(bool hold);
    void onSetThrust();
    void onShadowClicked();
    void onDriveClicked();
    void noteTrip(quint32 status, quint32 trips);
    void setNotice(const QString &text);
    void writeWord(const QString &name, double value);

    // ---- A2L binding ------------------------------------------------------
    QVector<A2lMeas> m_meas;
    QVector<A2lChar> m_chars;
    int m_idxState = -1, m_idxStatus = -1, m_idxTrips = -1, m_idxMode = -1, m_idxTripReason = -1;
    int m_idxAtt[3] = { -1, -1, -1 }, m_idxSp[3] = { -1, -1, -1 };
    int m_idxOm[3] = { -1, -1, -1 }, m_idxTau[3] = { -1, -1, -1 }, m_idxTauI[3] = { -1, -1, -1 };
    int m_idxCtrlRpm[4] = { -1, -1, -1, -1 }, m_idxRpm[4] = { -1, -1, -1, -1 }, m_idxRpmOk[4] = { -1, -1, -1, -1 };
    int m_idxThrCmd = -1, m_idxAltSpDown = -1, m_idxPosDown = -1, m_idxVelDown = -1, m_idxVertOk = -1;
    bool m_altModeOk = false, m_altSpOk = false;   // CAL_ctrlAltMode / CAL_ctrlAltSpM in the A2L
    double m_altLo = -2.0, m_altHi = 3.0;          // A2L limits of CAL_ctrlAltSpM
    // latest DAQ values of the height read-outs (NaN = not decoded in the newest sample)
    double m_thrCmd = qQNaN(), m_posDown = qQNaN(), m_velDown = qQNaN();
    int  m_vertOk = -1;
    bool m_heightFrozen = false; // CtrlStatus value 16
    bool m_heightEngaged = false;// CtrlStatus value 64: engaged
    bool m_prevRefused = false;  // CtrlStatus value 32 (request refused) in the previous per-sample update
    double m_thrFast = qQNaN();  // newest CtrlThrustCmd of any valid sample (per-sample path)
    double m_rollFast = qQNaN(), m_pitchFast = qQNaN(), m_velFast = qQNaN();   // AttRoll / AttPitch [deg], NavVelDown [m/s]
    QElapsedTimer m_thrFastClock;// PC receive time of that sample (restarted only by NEW board samples)
    QElapsedTimer m_pcClock;     // fallback time base of the history when the A2L has no NavTickMs
    QVector<CtrlTimedValue> m_thrHist;   // per-sample CtrlThrustCmd (board tick, else PC ms) for the hand-over mean
    int  m_idxTick = -1;
    quint32 m_lastTick = 0;
    bool m_haveTick = false;
    double m_hoverLatched = qQNaN();     // CAL_ctrlHoverN in force when value 64 first appeared
    QElapsedTimer m_altReqClock;         // time of the last height request (valid until engaged / refused)
    bool m_refusalPosted = false;
    QElapsedTimer m_refusalClock;        // ~1 s after a refusal: the 1 -> 0 of the mode word is the refusal, not 'ended'
    QElapsedTimer m_lostClock;           // after a 'LOST' notice: no second notice for the same event
    QElapsedTimer m_altOpClock;          // last operator-side write of the mode word (hand-over / Shadow)
    qint64 m_altReqPcMs = -1;            // PC time of the last height request (value 32 must be newer)
    qint64 m_refusedOnsetMs = -1;        // PC time the current value-32 flag was first seen
    bool m_lostPending = false;          // first sample without value 64 seen; LOST needs a second one
    bool m_lostShown = false;            // the LOST notice is up (cleared again if value 64 returns)
    bool m_engagedSeen = false;          // value 64 was seen since the last request
    bool m_hoverLatchPending = false;    // refresh the latched hover from the next read-back after engagement
    CtrlHeightGate m_reqSnapshot;        // values at the click of that request, for the refusal text
    bool m_handoverForce = false;        // "switch anyway": no drift check
    double m_forceThr = qQNaN();         // the offered "switch anyway" value (NaN = no offer)
    QTimer m_forceTimer;
    bool m_shadowHeld = false;           // Shadow was clicked while height hold was requested / engaged
    QElapsedTimer m_shadowClock;
    int    m_handoverRound = 0;  // thrust writes done in the running hand-over (max kCtrlHandoverRounds)
    bool m_modeOk = false;       // CAL_ctrlMode in the A2L
    bool m_spOk = false;         // CAL_ctrlAttSp_0..2 in the A2L
    bool m_thrOk = false;        // CAL_ctrlThrustN in the A2L
    double m_thrHi = 40.0;       // A2L upper limit of CAL_ctrlThrustN

    // ---- firmware read-back (never our own write) -------------------------
    QMap<QString, double> m_cal;
    QElapsedTimer m_calAge;      // time of the newest read-back
    bool m_haveCal = false;
    int  m_manual = -1;          // CAL_motorManual as read back, -1 unknown

    // ---- operator requests in flight --------------------------------------
    int    m_modeReq = -1;
    bool   m_spPending = false;
    double m_spReq[3] = { 0, 0, -1 };
    double m_thrReq = qQNaN();
    QTimer m_modeTimer, m_spTimer, m_thrTimer;
    // height hold: mode request (-1 none, 0 hand, 1 hold), setpoint request, and the
    // two-step hand-over (thrust write confirmed first, then CAL_ctrlAltMode = 0)
    int    m_altModeReq = -1;
    double m_altSpReq = qQNaN();
    bool   m_handover = false;
    double m_handoverThr = qQNaN();
    int    m_prevAltMode = -1;
    bool   m_altSpDirty = false;
    QTimer m_altModeTimer, m_altSpTimer;
    QString m_notice;           // why the controller or a request is not in the state the operator asked for

    // ---- measurements ------------------------------------------------------
    bool m_connected = false;
    bool m_haveSample = false;
    int  m_state = -1;
    quint32 m_trips = 0;
    bool m_haveTrips = false;
    quint32 m_faultSeen = 0;     // fault bits seen since the last trip report (fallback when CtrlTripReason is not in the A2L)
    quint32 m_tripReason = 0;    // CtrlTripReason, latched by the firmware
    int  m_prevState = -1;
    int  m_prevMode = -1;        // last read-back mode, for "dropped by the firmware"
    QElapsedTimer m_sinceSample;
    QElapsedTimer m_tripClock;   // valid once a trip was reported (suppresses the duplicate mode-drop notice)
    bool m_entryDirty = false;   // typed but not yet applied: the read-back must not overwrite it
    QElapsedTimer m_plotClock;
    QTimer m_staleTimer;
    double m_yawPrevRaw = qQNaN(), m_yawUnwrapped = 0.0;

    // ---- widgets -----------------------------------------------------------
    QLabel *m_banner = nullptr, *m_bindLbl = nullptr, *m_stateLbl = nullptr, *m_modeLbl = nullptr,
           *m_statusLbl = nullptr, *m_tripsLbl = nullptr, *m_reasonLbl = nullptr, *m_driveReasonLbl = nullptr,
           *m_thrInForce = nullptr, *m_thrReasonLbl = nullptr, *m_limitLbl = nullptr;
    QPushButton *m_shadowBtn = nullptr, *m_driveBtn = nullptr, *m_applyBtn = nullptr,
                *m_levelBtn = nullptr, *m_thrBtn = nullptr;
    QDoubleSpinBox *m_spin[3] = { nullptr, nullptr, nullptr };
    QDoubleSpinBox *m_thrSpin = nullptr;
    QCheckBox *m_hold = nullptr;
    QLabel *m_inForce[3] = { nullptr, nullptr, nullptr };
    QGroupBox *m_spBox = nullptr, *m_thrBox = nullptr, *m_altBox = nullptr;
    // height group
    QLabel *m_altRefusalLbl = nullptr;
    QPushButton *m_altRefusalClose = nullptr, *m_altForceBtn = nullptr;
    QLabel *m_altBindLbl = nullptr, *m_altModeLbl = nullptr, *m_altReasonLbl = nullptr, *m_altHandLbl = nullptr,
           *m_altSpInForce = nullptr, *m_altWarnLbl = nullptr,
           *m_hErr = nullptr, *m_hVel = nullptr, *m_hThr = nullptr, *m_hHover = nullptr,
           *m_hVertOk = nullptr, *m_hGains = nullptr;
    QPushButton *m_altHoldBtn = nullptr, *m_altHandBtn = nullptr, *m_altSetBtn = nullptr,
                *m_altUpBtn = nullptr, *m_altDownBtn = nullptr;
    QDoubleSpinBox *m_altSpin = nullptr;
    PlotWidget *m_altPlot = nullptr;
    int m_altSerSp = -1, m_altSerAct = -1;
    AxisUi  m_axis[3];
    MotorUi m_mot[4];
};

#endif // CTRLVIEW_H

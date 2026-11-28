#ifndef XCPPANEL_H
#define XCPPANEL_H

#include <QWidget>
#include <QElapsedTimer>
#include <QFutureWatcher>
#include <QMap>
#include <QQueue>
#include "motorproto.h"
#include "ctrlmath.h"
#include <QSet>
#include <QVector>
#include "xcpclient.h"
#include "mf4writer.h"
#include "a2lmodel.h"
#include "diagmath.h"
#include "daqmath.h"
#include <QJsonObject>

class QLineEdit;
class QSpinBox;
class QPushButton;
class QLabel;
class QPlainTextEdit;
class QTableWidget;
class QTabWidget;
class QCheckBox;
class QTimer;
class PlotWidget;
class PlotPane;
class QGridLayout;
class AttitudeView;
class MotorView;
class CtrlView;
class PositionView;

// "Ethernet" tab: connects to the XCP slave on the TC399. Contains
// three sub-tabs: live measurements, diagnostics interpretation (bitmask
// per DIAGNOSTICS.md) and the calibration editor for the threshold block.
class XcpPanel : public QWidget
{
    Q_OBJECT

public:
    explicit XcpPanel(QWidget *parent = nullptr);
    ~XcpPanel() override;                // waits for a running MF4 save

public slots:
    // Driven by SystemFooter's ARM/DISARM buttons. Both resolve CAL_motorCmd
    // against the loaded A2L by name and write it like any other
    // characteristic - errors and the confirming read-back go through the
    // same onMemoryWritten()/onError() every Calibration tab write uses.
    void armMotors();
    void disarmMotors();
    void stopAllMotors();
    void readMotorBack();
    // Driven by the Motors tab (CAL_motor* writes only; see .cpp).
    void writeMotorChar(const QString &name, quint32 value);
    // Driven by the Attitude tab's controller panel (CAL_ctrl* writes only).
    void writeCtrlChar(const QString &name, double value);
    void readCtrlBack();

signals:
    void connectionChanged(bool connected);   // drives the tab lamp icon
    void measurementsUpdated(const XcpClient::Measurements &m);  // -> SystemFooter
    void a2lLoaded(const QVector<A2lMeas> &meas);  // -> SystemFooter (Actuators lamps)
    // fresh = the read was issued after the last CAL_motor* write was enqueued
    void motorCharsRead(const QMap<QString, quint32> &values, bool fresh);  // -> Motors tab (read-back, by name)
    void a2lCharsLoaded(const QVector<A2lChar> &chars);  // -> SystemFooter (ARM/DISARM)
    // fresh = the read was issued after the last CAL_ctrl* write was enqueued
    void ctrlCharsRead(const QMap<QString, double> &values, bool fresh);  // -> controller panel (read-back, by name)

private slots:
    void toggleConnection();
    void tryAutoConnect();                    // auto-connect / retry after a drop
    void onConnected(const QString &ident);
    void onDisconnected();
    void onMeasurements(const XcpClient::Measurements &m);
    void showMeasurements(const XcpClient::Measurements &m);
    void logMeasurements(const XcpClient::Measurements &m, bool show);
    void removePlotPane(PlotPane *pane);
    void onMemoryRead(quint32 address, const QByteArray &data);
    void onMemoryWritten(quint32 address);
    void onError(const QString &message);
    void pollTick();
    void readCalibration();
    void exportCalibration();
    void importCalibration();
    void loadA2lFile();
    void readNvmParams();
    void saveNvmToFlash();
    void loadNvmDefaults();
    void pollNvmCommand();
    void onDaqStarted();
    void onDaqFailed();
    void startLogging();
    void stopLogging();
    void saveLogging();
    void onSaveFinished();

private:
    QWidget *buildLiveTab();
    QWidget *buildDiagTab();
    QWidget *buildCalTab();
    QWidget *buildNvmTab();
    QWidget *buildPlotTab();
    QWidget *buildAttitudeTab();
    QWidget *buildMotorsTab();
    void     setConnectedState(bool connected);
    void     updateMotorReadBackState();
    int      measurementBlockSize() const;  // Xcp_Data bytes the A2L describes
    // Every measurement block the A2L describes, not just Xcp_Data.
    QVector<XcpClient::Block> measurementBlocks() const;
    void     updateDiagTable(const XcpClient::Measurements &m);
    void     updateLogStatus();
    void     updateLogButtons(bool connected);
    void     trackDaqTick(quint32 tick, qint64 nowMs);
    void     flushGapLog(qint64 nowMs, bool force);
    QString  gapSummary() const;
    bool     chooseLogChannels(QVector<int> *out);   // pre-log channel picker

    void     updateDiagLamp();

    XcpClient      *m_client     = nullptr;
    QTimer         *m_pollTimer  = nullptr;
    // Reconnect after a flash / power cycle without pressing Connect: every
    // drop schedules one retry, until the board answers again.
    QTimer         *m_reconnectTimer = nullptr;
    bool            m_autoConnect    = true;   // cleared by a manual Disconnect
    bool            m_inConnect      = false;  // guards connectToSlave's own
                                               // disconnected() emission
    bool            m_retryLogged    = false;  // "connecting" logged once per burst
    bool            m_retryErrLogged = false;  // ditto for the timeout message
    QTabWidget     *m_subTabs    = nullptr;   // Diagnostics tab carries a lamp icon

    // connection row
    QLineEdit      *m_hostEdit   = nullptr;
    QSpinBox       *m_portBox    = nullptr;
    QPushButton    *m_connectBtn = nullptr;

    // live tab
    QLabel         *m_identLbl   = nullptr;
    QLabel         *m_versionLbl = nullptr;
    QLabel         *m_uptimeLbl  = nullptr;
    QLabel         *m_tempLbl    = nullptr;
    QLabel         *m_dtscLbl    = nullptr;
    QLabel         *m_vddLbl     = nullptr;
    QLabel         *m_vddp3Lbl   = nullptr;
    QLabel         *m_vextLbl    = nullptr;
    QLabel         *m_baroPressLbl = nullptr;   // BMP581 pressure
    QLabel         *m_baroTempLbl  = nullptr;   // BMP581 temperature
    QLabel         *m_baroAltLbl   = nullptr;   // pressure altitude
    QLabel         *m_imuAccelLbl  = nullptr;   // ICM-42688-P accel x/y/z [g]
    QLabel         *m_imuGyroLbl   = nullptr;   // ICM-42688-P gyro x/y/z [deg/s]
    QLabel         *m_imuTempLbl   = nullptr;   // ICM-42688-P die temperature
    QPlainTextEdit *m_log        = nullptr;

    // diagnostics tab -- one section per diagnostic word (SWE1-GUI-005
    // amendment, 2026-09-15: firmware >= 1.19.30 added a second word, NavDiag
    // at the Xcp_Fusion tail, once diagStatus filled up at 32/32 bits).
    // Sections are rebuilt from the A2L's BIT_MASK measurements grouped by
    // buildDiagWordGroups() (diagmath.h), same "read whichever the loaded
    // A2L actually describes" rule the Sensors tab and the plot picker
    // already follow -- never a hardcoded single word.
    QLabel         *m_diagLamp    = nullptr;  // green = all good, red = error
    QLabel         *m_diagSummary = nullptr;  // combined across every word
    struct DiagWordUi {
        DiagWordGroup group;                  // rows + addr + label + wordMeas
        QLabel        *wordLbl   = nullptr;   // "<label>: 0x........"
        QTableWidget  *table     = nullptr;
        quint32        lastValue = 0;
        bool           haveValue = false;
    };
    QVector<DiagWordUi> m_diagWords;
    QWidget        *m_diagWordsPage = nullptr;  // filled by rebuildDiagTable()

    // calibration tab (RAM working page: individual writes, global read).
    // Rows are built from the A2L CHARACTERISTIC list (NVM block excluded);
    // row index == index into m_chars.
    void            writeCalRow(int row);
    // Look up a CHARACTERISTIC by name in m_chars and write it. Shared by
    // writeCalRow() (kept as-is, it writes the row's edited text) and
    // armMotors()/disarmMotors(), which write a fixed value instead of a
    // table cell. Logs and aborts if the A2L does not describe the name.
    bool            writeCharByName(const QString &name, quint32 value,
                                    XcpClient::WriteMode mode = XcpClient::WriteMode::Normal);
    bool            handleMotorRead(quint32 address, const QByteArray &data);
    void            loadA2l(const QString &path, bool remember);
    QWidget        *buildSensorsTab();
    void            rebuildDiagTable();
    void            addPlotPane();

    // Plot & Log configuration: which plots exist, which signals each draws,
    // and which channels are selected for logging. Setting a test up by hand
    // takes real time, so the layout is restored automatically on start-up and
    // can also be saved to a named file to switch between test setups.
    QJsonObject     configToJson() const;
    void            applyConfig(const QJsonObject &obj);
    void            saveConfigToFile();
    void            loadConfigFromFile();
    void            autosaveConfig();      // -> QSettings, on every change
    void            restoreAutosavedConfig();
    void            relayoutPlots();
    void            rebuildSensorsTab();
    void            updateSensorValues(const XcpClient::Measurements &m);
    void            rebuildCalTable();
    bool            populateCharsFromRead(quint32 base, const QByteArray &data, bool quiet = false);
    QString         defaultA2lPath() const;
    QVector<A2lChar> m_chars;
    QString         m_a2lPath;

    // Sensors tab: built from the A2L MEASUREMENT list, grouped by name
    // prefix. m_sensorVal[i] is the value label for m_meas[i], so a new
    // MEASUREMENT in the A2L needs no GUI change at all.
    int              m_diagTabIndex = -1;

    QVector<A2lMeas> m_meas;
    QVector<QLabel*> m_sensorVal;
    // Sensors tab, ESC rpm comparison box: per motor, indices into m_meas
    // (-1 = not in the A2L) and the value labels. Columns: DShot command,
    // KISS rpm, KISS eRPM, bidir rpm, bidir eRPM, bidir OK count.
    struct EscCmpRow { int idx[6] = { -1, -1, -1, -1, -1, -1 }; QLabel *lbl[6] = {}; };
    EscCmpRow        m_escCmp[4];
    QWidget         *m_sensorsPage   = nullptr;
    QLabel          *m_sensorsStatus = nullptr;
    QLabel         *m_a2lStatus    = nullptr;
    QPushButton    *m_a2lLoadBtn   = nullptr;
    QTableWidget   *m_calTable     = nullptr;
    QPushButton    *m_calReadBtn   = nullptr;
    QPushButton    *m_calExportBtn = nullptr;
    QPushButton    *m_calImportBtn = nullptr;
    QList<QPushButton *> m_calRowBtns;

    // DFLASH tab (persistent Xcp_Nvm block). Rows are built from the A2L
    // CHARACTERISTIC list, same as the Calibration tab, filtered to the
    // Xcp_Nvm address range in loadA2l(); row index == index into m_nvmChars.
    void            writeNvmRow(int row);
    void            sendNvmCommand(quint32 cmd, const QString &name);
    void            setNvmBusy(bool busy);
    void            rebuildNvmTable();
    bool            populateNvmFromRead(quint32 base, const QByteArray &data);
    QVector<A2lChar> m_nvmChars;
    QLabel         *m_nvmA2lStatus = nullptr;  // "N parameters from A2L" / degrade message
    QTableWidget   *m_nvmTable    = nullptr;
    QPushButton    *m_nvmReadBtn  = nullptr;
    QPushButton    *m_nvmSaveBtn  = nullptr;   // SAVE -> persist to DFLASH
    QPushButton    *m_nvmDfltBtn  = nullptr;   // DFLT -> reload defaults
    QLabel         *m_nvmStatus   = nullptr;
    QList<QPushButton *> m_nvmRowBtns;
    QString         m_nvmCmdName;
    int             m_nvmRetries  = 0;

    // plot & logging tab
    // 15 series: DTS,DTSC,VDD,VDDP3,VEXT,BaroP,BaroT,BaroAlt,
    //            AccelX,AccelY,AccelZ,GyroX,GyroY,GyroZ,ImuTemp
    // Plot series and log channels are built from the A2L MEASUREMENT list
    // (m_meas), so the set of plottable/loggable signals follows the firmware
    // description. m_signalIdx maps a series/channel index to an entry in
    // m_meas; BIT_MASK diagnostics bits are excluded.
    QVector<int>     m_signalIdx;
    // Plot & Log: a user-built set of plots, two per row. Each PlotPane owns
    // its own signal selection and series; none exist until "Add plot".
    QVector<PlotPane *>  m_plotPanes;
    AttitudeView        *m_attitudeView = nullptr;   // "Attitude" sub-tab (SYS1-015)
    MotorView           *m_motorView    = nullptr;   // "Motors" sub-tab
    QTimer              *m_motorSpReadTimer = nullptr;   // 200 ms after the last Sp write
    QElapsedTimer        m_motorReadClock;
    MotorReadTags        m_motorReadTags;               // write-seq at issue time, one per read in flight
    quint32              m_motorWriteSeq = 0;           // bumped by every CAL_motor* write enqueued
    quint32              m_motorLastReadSeq = 0;
    bool                 m_motorSpanLogged = false;
    QElapsedTimer        m_disarmClock;                  // kill-latency evidence
    bool                 m_disarmPending = false;
    CtrlView            *m_ctrlView     = nullptr;   // controller panel under the 3D view / position panel
    QTimer              *m_ctrlPollTimer = nullptr;      // 2 Hz CAL_ctrl* read-back while connected
    QTimer              *m_ctrlReadTimer = nullptr;      // 60 ms after the last CAL_ctrl* write ack
    QElapsedTimer        m_ctrlReadClock;
    MotorReadTags        m_ctrlReadTags;                 // same bookkeeping as the Motors read-back
    quint32              m_ctrlWriteSeq = 0;             // bumped by every CAL_ctrl* write enqueued
    quint32              m_ctrlLastReadSeq = 0;
    QMap<QString, double> m_ctrlLast;                    // newest CAL_ctrl* read-back, for the log
    QMap<QString, qint64> m_ctrlLastMs;
    QVector<A2lChar>     m_logCtrlChars;                 // CAL_ctrl* words logged as read-back
    bool     handleCtrlRead(quint32 address, const QByteArray &data);
    PositionView        *m_positionView = nullptr;   // right half of "Attitude" tab (SYS1-016)
    QWidget             *m_plotGridHost = nullptr;
    QGridLayout         *m_plotGrid     = nullptr;
    QPushButton         *m_addPlotBtn   = nullptr;
    QLabel              *m_plotHint     = nullptr;
    QPushButton    *m_logStartBtn = nullptr;
    QPushButton    *m_logStopBtn  = nullptr;
    QPushButton    *m_logSaveBtn  = nullptr;
    QLabel         *m_logStatus   = nullptr;
    Mf4Writer       m_mf4;
    QVector<int>    m_logSel;            // channel indices selected for logging
    // Motor setpoint words as logged alongside the DAQ channels: the CAL_motor*
    // values as READ BACK from the board (held between read-backs, 0 before the
    // first), so a rig run carries the speed/throttle request next to EscMnRpm
    // and EscMnDshotCmd (2026-11-01, speed-table validation).
    QStringList             m_logMotorChars;
    // Tuning words logged as read-back (see logTuningChars): window, chars, last value + age.
    QVector<A2lChar>        m_logTunChars;
    QVector<double>         m_logTunVal;
    QVector<qint64>         m_logTunMs;
    QTimer                 *m_logTunTimer = nullptr;
    quint32                 m_logTunLo = 0;        // window of the poll in flight
    quint32                 m_logTunLen = 0;       // length of the poll in flight
    quint32                 m_logTunChunk = 0;     // next chunk of the window
    qint64                  m_logTunSentMs = -1;   // -1 = no poll in flight
    void                    captureTuningRead(quint32 address, const QByteArray &data);
    void                    pollTuningWords();
    QMap<QString, quint32>  m_motorLast;
    bool            m_logging     = false;
    QElapsedTimer   m_timeBase;         // running since connect (plot x-axis)
    qint64          m_logStartMs  = 0;
    qint64          m_lastDaqMs   = 0;  // DAQ stream watchdog
    qint64          m_lastShowMs  = -1; // last display refresh (onMeasurements, SHOW_MS)
    qint64          m_lastWarnMs  = -1; // last "magic word mismatch" line (invalid samples)

    // DAQ stream health from consecutive NavTickMs values (daqmath.h)
    int                 m_navTickIdx = -1;      // NavTickMs in m_meas, -1 = not in this A2L
    DaqGapDetector      m_gapDet;               // reset on connect, counts reset when logging starts
    DaqLogClock         m_logClock;             // MF4 master time from the tick
    qint64              m_gapLogMs   = -1;      // last gap line in the log window (rate limit)
    int                 m_gapPendGaps = 0, m_gapPendMissing = 0, m_gapPendDups = 0;
    quint32             m_gapLastStep = 0;

    // MF4 save runs on a worker thread on a shared copy of the samples
    bool                    m_saving = false;
    QString                 m_savePath;
    QFutureWatcher<QString> m_saveWatcher;      // result: empty = saved, else the error text
};

#endif // XCPPANEL_H

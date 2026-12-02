#include "xcppanel.h"
#include "plotwidget.h"
#include "plotpane.h"
#include "attitudeview.h"
#include "motorview.h"
#include "ctrlview.h"
#include "motormath.h"
#include "motorproto.h"
#include "positionview.h"
#include <QGridLayout>
#include <QSplitter>
#include "lampicon.h"

#include <QCheckBox>
#include <QDateTime>
#include <QFileDialog>
#include <QtConcurrent/QtConcurrentRun>
#include <QLineEdit>
#include <QSpinBox>
#include <QPushButton>
#include <QLabel>
#include <QPlainTextEdit>
#include <QTableWidget>
#include <QHeaderView>
#include <QTabWidget>
#include <QTimer>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QFormLayout>
#include <QJsonArray>
#include <algorithm>
#include <cmath>
#include <QScrollArea>
#include <QGroupBox>
#include <QtEndian>
#include <QJsonDocument>
#include <QJsonObject>
#include <QFile>
#include <QFileInfo>
#include <QDir>
#include <QSet>
#include <QSettings>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <cstring>
#include <functional>

namespace {
// Fixed addresses, see Measurements.h / Diagnostics.h in the firmware.
constexpr quint32 XCP_DATA_ADDR = 0x70030000;
constexpr int     POLL_MS       = 100;  // 10 Hz
// Display refresh spacing. The board streams DAQ at 100 Hz from fw 1.19.36 (10 Hz
// before): every sample goes into the MF4, but labels, tables, plots and views
// are fed at most every SHOW_MS, i.e. about 10 Hz as before. 80 rather than 100
// so that a 10 Hz stream with some jitter is still shown sample by sample.
constexpr int     SHOW_MS       = 80;

// Persistent parameter block Xcp_Nvm (firmware >= v1.6.0), strictly
// separated from the RAM-only cal block. Only this block is stored in the
// DFLASH. The master writes SAVE/DFLT into the command word, the firmware
// executes it in its 100 ms task and clears the word back to 0 (handshake).
constexpr quint32 XCP_NVM_ADDR    = 0x70030200;
// Every A2L characteristic in the same 0x100 block as this one (the Xcp_FusionCal
// block: fusion gains, mag cal, notch/low-pass words) is logged to the MF4 as a
// read-back channel (float32) next to the CAL_motor* words, so a bench run shows
// when each setting was active. The A2L has no block object, so the block is
// found through this anchor; new words in the block need no GUI change.
constexpr const char *logTuningAnchor = "FusKpAccel";
constexpr quint32 XCP_NVM_SIZE    = 0x100;        // block spacing, see A2lModel
constexpr quint32 NVM_CMD_ADDR    = XCP_NVM_ADDR + 0x04;
constexpr quint32 NVM_CMD_SAVE    = 0x45564153;   // "SAVE"
constexpr quint32 NVM_CMD_DFLT    = 0x544C4644;   // "DFLT"
constexpr int     NVM_POLL_MS     = 150;
constexpr int     NVM_MAX_RETRIES = 10;

// Persistent parameters are every A2L CHARACTERISTIC whose address falls
// inside the Xcp_Nvm block, except the command word itself (that one is
// driven by the SAVE/DFLT buttons, not a row). This used to be a hardcoded
// {key, name} pair per parameter -- which is exactly the "never hard-code a
// signal list" rule the rest of the GUI follows, just missed here. Adding
// NvmMagOffX/Y/Z etc. to the firmware's A2L is now enough to make them
// editable in the DFLASH tab; see rebuildNvmTable().

// Fallback diagStatus bits, used only when the loaded A2L has no BIT_MASK
// measurement at all (no A2L loaded, or one predating BIT_MASK views). The
// live sections are built from the A2L (see rebuildDiagTable /
// buildDiagWordGroups in diagmath.h), so firmware gaining a diagnostic bit --
// or a whole second diagnostic word, as NavDiag did -- needs no change here.
const QVector<DiagRow> DIAG_FALLBACK_ROWS = {
    {0,  "DTS temperature too low (PMS sensor)"},
    {1,  "DTS temperature too high (PMS sensor)"},
    {2,  "DTSC temperature too low (SCU sensor)"},
    {3,  "DTSC temperature too high (SCU sensor)"},
    {4,  "VDD undervoltage (1.25 V core)"},
    {5,  "VDD overvoltage (1.25 V core)"},
    {6,  "VDDP3 undervoltage (3.3 V I/O)"},
    {7,  "VDDP3 overvoltage (3.3 V I/O)"},
    {8,  "VEXT undervoltage (5 V board)"},
    {9,  "VEXT overvoltage (5 V board)"},
    {10, "Temperature sensors implausible (DTS/DTSC delta)"},
    {11, "UART link disconnected (no heartbeat from PC; firmware before 1.19.37 only)"},
    {12, "NVM fault (DFLASH corrupt or save failed)"},
    {31, "Calibration block invalid - defaults reloaded"},
};
const QString DIAG_FALLBACK_LABEL = QStringLiteral("diagStatus");

// Master list of channels the user can log to MF4. Each carries an accessor
// from a received measurement frame; isFloat=false selects a uint32 column
// (tick/diag). Pressure is logged in hPa to match the live/plot display.


// The calibration table is now built from the A2L CHARACTERISTIC list
// (see A2lModel). These helpers decode/encode a cell value per record type.

QString formatCharValue(const A2lChar &c, const uchar *p)
{
    switch (c.type) {
    case A2lType::Float32: {
        float f;
        std::memcpy(&f, p, sizeof(f));
        return QString::number(double(f), 'g', 6);
    }
    case A2lType::Uint32:
        return QString::number(qFromLittleEndian<quint32>(p));
    case A2lType::Sint32:
        return QString::number(qFromLittleEndian<qint32>(p));
    case A2lType::Uint16:
        return QString::number(qFromLittleEndian<quint16>(p));
    case A2lType::Uint8:
        return QString::number(uint(p[0]));
    }
    return QStringLiteral("-");
}

// DFLASH tab formatting: fixed decimals / stable width so the digits do not
// jitter as values are re-read (formatCharValue's 'g' 6 is fine for the
// Calibration tab's mixed-magnitude values, but shrinks/grows the field
// width from read to read).
QString formatNvmValue(const A2lChar &c, const uchar *p)
{
    if (c.type == A2lType::Float32) {
        float f;
        std::memcpy(&f, p, sizeof(f));
        return QString::number(double(f), 'f', 6);
    }
    return formatCharValue(c, p);
}

QByteArray encodeCharValue(const A2lChar &c, const QString &text, bool *ok)
{
    QByteArray out;
    *ok = false;
    const QString s = text.trimmed();
    switch (c.type) {
    case A2lType::Float32: {
        const float f = QString(s).replace(',', '.').toFloat(ok);
        if (!*ok) break;
        out.resize(4);
        std::memcpy(out.data(), &f, sizeof(f));
        break;
    }
    case A2lType::Uint32: {
        const quint32 v = s.toUInt(ok, 0);   // base 0: "12" or "0x0C"
        if (!*ok) break;
        out.resize(4);
        qToLittleEndian<quint32>(v, out.data());
        break;
    }
    case A2lType::Sint32: {
        const qint32 v = s.toInt(ok, 0);     // base 0: "12" or "0x0C"
        if (!*ok) break;
        out.resize(4);
        qToLittleEndian<qint32>(v, out.data());
        break;
    }
    case A2lType::Uint16: {
        const uint v = s.toUInt(ok, 0);
        if (*ok && v > 65535u) *ok = false;
        if (!*ok) break;
        out.resize(2);
        qToLittleEndian<quint16>(quint16(v), out.data());
        break;
    }
    case A2lType::Uint8: {
        const uint v = s.toUInt(ok, 0);
        if (*ok && v > 255u) *ok = false;
        if (!*ok) break;
        out.resize(1);
        out[0] = char(uchar(v));
        break;
    }
    }
    return out;
}
}

XcpPanel::XcpPanel(QWidget *parent)
    : QWidget(parent)
{
    m_client = new XcpClient(this);
    connect(&m_saveWatcher, &QFutureWatcher<QString>::finished, this, &XcpPanel::onSaveFinished);

    // ---- Connection row (shared above the sub-tabs) ----
    m_hostEdit = new QLineEdit("192.168.0.10");
    m_portBox  = new QSpinBox;
    m_portBox->setRange(1, 65535);
    m_portBox->setValue(5555);
    m_connectBtn = new QPushButton("Connect");
    m_identLbl   = new QLabel("-");

    auto *topRow = new QHBoxLayout;
    topRow->addWidget(new QLabel("IP:"));
    topRow->addWidget(m_hostEdit, 1);
    topRow->addWidget(new QLabel("Port:"));
    topRow->addWidget(m_portBox);
    topRow->addWidget(m_connectBtn);
    topRow->addWidget(new QLabel("Board:"));
    topRow->addWidget(m_identLbl);

    // Load the firmware's A2L up front so the Calibration tab is built from
    // it. Widgets do not exist yet, so loadA2l only fills m_chars here; the
    // table + status label are populated when buildCalTab() runs below.
    loadA2l(defaultA2lPath(), /*remember=*/false);

    m_subTabs = new QTabWidget;
    m_subTabs->addTab(buildLiveTab(), "Live Data");
    m_subTabs->addTab(buildSensorsTab(), "Sensors");
    m_diagTabIndex = m_subTabs->addTab(buildDiagTab(), "Diagnostics");
    m_subTabs->addTab(buildCalTab(),  "Calibration");
    m_subTabs->addTab(buildNvmTab(),  "DFLASH");
    m_subTabs->addTab(buildPlotTab(), "Plot && Log");
    m_subTabs->addTab(buildAttitudeTab(), "Attitude");
    m_subTabs->addTab(buildMotorsTab(), "Motors");
    updateDiagLamp();

    auto *layout = new QVBoxLayout(this);
    layout->addLayout(topRow);
    layout->addWidget(m_subTabs, 1);

    m_pollTimer = new QTimer(this);
    m_pollTimer->setInterval(POLL_MS);

    connect(m_connectBtn, &QPushButton::clicked, this, &XcpPanel::toggleConnection);
    connect(m_pollTimer,  &QTimer::timeout,      this, &XcpPanel::pollTick);

    // One retry per drop (not a free-running timer): a connect attempt that
    // finds nobody home ends in a timeout -> disconnected() -> next retry.
    m_reconnectTimer = new QTimer(this);
    m_reconnectTimer->setSingleShot(true);
    m_reconnectTimer->setInterval(2000);
    connect(m_reconnectTimer, &QTimer::timeout, this, &XcpPanel::tryAutoConnect);
    connect(m_client, &XcpClient::connected,            this, &XcpPanel::onConnected);
    connect(m_client, &XcpClient::disconnected,         this, &XcpPanel::onDisconnected);
    connect(m_client, &XcpClient::measurementsReceived, this, &XcpPanel::onMeasurements);
    connect(m_client, &XcpClient::memoryRead,           this, &XcpPanel::onMemoryRead);
    connect(m_client, &XcpClient::memoryWritten,        this, &XcpPanel::onMemoryWritten);
    connect(m_client, &XcpClient::memoryReadFailed,     this, [this](quint32 address) {
        // The failed request is the oldest one outstanding: forget its tag so
        // later replies do not shift onto it.
        const MotorReadPlan plan = motorReadPlan(m_chars);
        if (plan.ok && address == plan.lo)
            m_motorReadTags.dropOldest();
        for (const CtrlWindow &w : ctrlReadWindows(m_chars))
            if (w.lo == address) {
                m_ctrlReadTags.dropOldest();
                break;
            }
    });
    connect(m_client, &XcpClient::daqStarted,           this, &XcpPanel::onDaqStarted);
    connect(m_client, &XcpClient::daqFailed,            this, &XcpPanel::onDaqFailed);
    connect(m_client, &XcpClient::errorOccurred,        this, &XcpPanel::onError);

    // Bring back the plots and log channels from the last session. Runs after
    // the tabs exist and after loadA2l() has filled m_meas, because signals are
    // resolved by name against the A2L.
    restoreAutosavedConfig();

    // connect to the board automatically on startup (with the default
    // host/port) and keep retrying, so a flash or a power cycle comes back
    // on its own instead of needing a click on Connect
    QTimer::singleShot(0, this, &XcpPanel::tryAutoConnect);

    // The constructor's own loadA2l() call above already emitted a2lLoaded /
    // a2lCharsLoaded once, but MainWindow only connects them to SystemFooter
    // after `new XcpPanel` returns - that first emit had nobody listening.
    // Re-emit once the event loop is running (same deferral idiom as
    // tryAutoConnect() above) so the footer's ESC lamps and ARM/DISARM start
    // from the already-loaded A2L instead of staying "unknown" until the
    // user happens to reload it by hand.
    QTimer::singleShot(0, this, [this]() {
        emit a2lLoaded(m_meas);
        emit a2lCharsLoaded(m_chars);
    });
}

QWidget *XcpPanel::buildLiveTab()
{
    m_versionLbl = new QLabel("-");
    m_uptimeLbl  = new QLabel("-");
    m_tempLbl    = new QLabel("-");
    m_dtscLbl    = new QLabel("-");
    m_vddLbl     = new QLabel("-");
    m_vddp3Lbl   = new QLabel("-");
    m_vextLbl    = new QLabel("-");
    m_baroPressLbl = new QLabel("-");
    m_baroTempLbl  = new QLabel("-");
    m_baroAltLbl   = new QLabel("-");
    m_imuAccelLbl  = new QLabel("-");
    m_imuGyroLbl   = new QLabel("-");
    m_imuTempLbl   = new QLabel("-");

    QFont bigFont = m_tempLbl->font();
    bigFont.setPointSize(bigFont.pointSize() * 2);
    bigFont.setBold(true);
    m_tempLbl->setFont(bigFont);

    auto *form = new QFormLayout;
    form->addRow("Software version:",       m_versionLbl);
    form->addRow("Uptime:",                 m_uptimeLbl);
    form->addRow("Die temperature (DTS):",  m_tempLbl);
    form->addRow("Die temperature (DTSC):", m_dtscLbl);
    form->addRow("VDD 1.25 V:",             m_vddLbl);
    form->addRow("VDDP3 3.3 V:",            m_vddp3Lbl);
    form->addRow("VEXT 5 V:",               m_vextLbl);
    form->addRow("Baro pressure (BMP581):", m_baroPressLbl);
    form->addRow("Baro temperature:",       m_baroTempLbl);
    form->addRow("Baro altitude:",          m_baroAltLbl);
    form->addRow("IMU accel (ICM-42688-P):", m_imuAccelLbl);
    form->addRow("IMU gyro:",               m_imuGyroLbl);
    form->addRow("IMU temperature:",        m_imuTempLbl);

    m_log = new QPlainTextEdit;
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(500);

    auto *tab    = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addLayout(form);
    layout->addWidget(m_log, 1);
    return tab;
}


// ---------------------------------------------------------------------------
// Sensors tab
//
// Built entirely from the A2L MEASUREMENT list: the firmware description is
// the single source of truth for which signals exist, their address, type,
// unit and limits. Adding a MEASUREMENT to AurixTricore.a2l is enough to make
// it appear here -- no GUI change, no rebuild of a hardcoded table.
//
// Values are decoded straight out of the raw Xcp_Data snapshot the client
// already receives, indexed by (ECU_ADDRESS - XCP_DATA_ADDR), so showing more
// signals costs no extra XCP traffic.
// ---------------------------------------------------------------------------
// Grouping (title + prefix, display order) lives in A2lModel::groups() so the
// Sensors tab and the plot signal picker always agree on it -- see the
// comment on A2lGroup in a2lmodel.h for why this used to be two separate
// hardcoded tables and what that cost.

QWidget *XcpPanel::buildSensorsTab()
{
    m_sensorsStatus = new QLabel("-");
    m_sensorsPage   = new QWidget;
    new QVBoxLayout(m_sensorsPage);        // filled by rebuildSensorsTab()

    auto *outer = new QVBoxLayout;
    outer->addWidget(new QLabel(
        "Signals come from the A2L (MEASUREMENT list), grouped by name. "
        "Add a MEASUREMENT to the firmware's .a2l and it appears here."));
    outer->addWidget(m_sensorsStatus);

    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setWidget(m_sensorsPage);
    outer->addWidget(scroll, 1);

    auto *page = new QWidget;
    page->setLayout(outer);
    rebuildSensorsTab();
    return page;
}

void XcpPanel::rebuildSensorsTab()
{
    if (!m_sensorsPage)
        return;

    // Drop the previous contents; m_sensorVal points into them.
    qDeleteAll(m_sensorsPage->findChildren<QGroupBox *>(QString(), Qt::FindDirectChildrenOnly));
    m_sensorVal.clear();
    m_sensorVal.resize(m_meas.size());
    for (EscCmpRow &r : m_escCmp)
        r = EscCmpRow();                    // labels died with the old boxes

    auto *col = qobject_cast<QVBoxLayout *>(m_sensorsPage->layout());
    if (!col)
        return;

    const QVector<A2lGroup> &sensorGroups = A2lModel::groups();
    for (int g = 0; g < sensorGroups.size(); ++g) {
        auto *box  = new QGroupBox(sensorGroups[g].title);
        auto *form = new QFormLayout(box);
        int rows = 0;

        for (int i = 0; i < m_meas.size(); ++i) {
            const A2lMeas &mm = m_meas[i];
            // The individual diagnostics bits have their own tab; showing ~20
            // of them here would bury the actual sensor readings.
            if (mm.isBitMask || A2lModel::groupIndexOf(mm.name) != g)
                continue;

            auto *val = new QLabel("-");
            val->setToolTip(mm.desc);
            m_sensorVal[i] = val;
            QLabel *key = new QLabel(mm.name + ":");
            key->setToolTip(mm.desc);
            form->addRow(key, val);
            ++rows;
        }

        if (rows > 0)
            col->addWidget(box);
        else
            delete box;
    }

    // ESC rpm comparison: KISS telemetry vs bidirectional DShot, side by side
    // per motor. Signals are resolved by name; missing ones show "-".
    {
        static const char *const kFmt[6] = {
            "EscM%1DshotCmd", "EscM%1Rpm", "EscM%1ERpm100", "EscM%1BidirRpm",
            "EscM%1BidirErpm", "EscM%1BidirOk" };
        static const char *const kHead[6] = {
            "DShot cmd", "KISS rpm", "KISS eRPM", "Bidir rpm", "Bidir eRPM", "Bidir OK" };
        bool any = false;
        for (int mtr = 0; mtr < 4; ++mtr)
            for (int c = 0; c < 6; ++c) {
                m_escCmp[mtr].idx[c] = -1;
                const QString nm = QString::fromLatin1(kFmt[c]).arg(mtr + 1);
                for (int i = 0; i < m_meas.size(); ++i)
                    if (m_meas[i].name == nm) { m_escCmp[mtr].idx[c] = i; any = true; break; }
            }
        if (any) {
            auto *box  = new QGroupBox(tr("ESC rpm - KISS telemetry vs bidirectional DShot"));
            auto *grid = new QGridLayout(box);
            grid->addWidget(new QLabel(tr("Motor")), 0, 0);
            for (int c = 0; c < 6; ++c) {
                auto *h = new QLabel(tr(kHead[c]));
                h->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                grid->addWidget(h, 0, c + 1);
                grid->setColumnStretch(c + 1, 1);
            }
            for (int mtr = 0; mtr < 4; ++mtr) {
                grid->addWidget(new QLabel(QStringLiteral("M%1").arg(mtr + 1)), mtr + 1, 0);
                for (int c = 0; c < 6; ++c) {
                    auto *v = new QLabel("-");
                    v->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                    v->setMinimumWidth(80);
                    QFont f = v->font();
                    f.setStyleHint(QFont::Monospace);
                    f.setFamily(QStringLiteral("Consolas"));
                    v->setFont(f);
                    if (m_escCmp[mtr].idx[c] >= 0)
                        v->setToolTip(m_meas[m_escCmp[mtr].idx[c]].desc);
                    m_escCmp[mtr].lbl[c] = v;
                    grid->addWidget(v, mtr + 1, c + 1);
                }
            }
            // KISS eRPM is the raw field x100, shown as true electrical rpm.
            grid->addWidget(new QLabel(tr("DShot cmd = value on the wire (0 stop, 48..2047 throttle); "
                                          "KISS eRPM = EscM<n>ERpm100 x 100 (true electrical rpm); "
                                          "rpm columns are mechanical (eRPM / 7)")),
                            5, 0, 1, 7);
            col->insertWidget(0, box);
        }
    }
    col->addStretch(1);

    m_sensorsStatus->setText(m_meas.isEmpty()
        ? QStringLiteral("No A2L loaded - use \"Load A2L...\" on the Calibration tab")
        : QStringLiteral("%1 signals from %2")
              .arg(m_meas.size()).arg(QDir::toNativeSeparators(m_a2lPath)));
}

void XcpPanel::updateSensorValues(const XcpClient::Measurements &m)
{
    if (m.raw.isEmpty())
        return;

    for (int mtr = 0; mtr < 4; ++mtr) {
        for (int c = 0; c < 6; ++c) {
            QLabel *lbl = m_escCmp[mtr].lbl[c];
            const int idx = m_escCmp[mtr].idx[c];
            if (!lbl)
                continue;
            double v = 0.0;
            if (idx < 0 || idx >= m_meas.size() ||
                !A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[idx], &v) ||
                !std::isfinite(v)) {
                lbl->setText("-");
                continue;
            }
            if (c == 2)
                v *= 100.0;                 // EscM<n>ERpm100 -> true eRPM
            lbl->setText(c == 3 ? QString::number(v, 'f', 1)
                                : QString::number(qint64(v)));
        }
    }

    for (int i = 0; i < m_meas.size() && i < m_sensorVal.size(); ++i) {
        QLabel *lbl = m_sensorVal[i];
        if (!lbl)
            continue;

        double v = 0.0;
        if (!A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[i], &v)) {
            lbl->setText("-");
            continue;
        }

        // Integers print without a decimal point; floats get 3 digits, which
        // is enough for rad and g without turning into noise.
        const bool isInt = (m_meas[i].type != A2lType::Float32);
        QString text = isInt ? QString::number(qint64(v))
                             : QString::number(v, 'f', 3);
        if (!m_meas[i].unit.isEmpty())
            text += QLatin1Char(' ') + m_meas[i].unit;

        // Raw fields scaled by 100 in the firmware (EscM<n>ERpm100): the A2L
        // has no conversion for them, so say what the raw number means.
        if (m_meas[i].name.endsWith(QLatin1String("ERpm100")))
            text += QStringLiteral("  (= %1 eRPM)").arg(qint64(v) * 100);

        // Angles are the reason this tab exists; show degrees alongside rad,
        // because nobody eyeballs attitude in radians.
        if (m_meas[i].unit == QLatin1String("rad"))
            text += QStringLiteral("  (%1 deg)").arg(v * 180.0 / M_PI, 0, 'f', 2);

        lbl->setText(text);
    }
}


// Build the diagnostics sections from the A2L: buildDiagWordGroups()
// (diagmath.h) groups every BIT_MASK measurement by the word (ECU_ADDRESS)
// it is a view on -- one section per word, headed by the A2L-derived word
// name (a plain measurement sharing the address, e.g. "DiagStatus"/"NavDiag",
// or the bit names' shared prefix if none exists). Falls back to the
// built-in diagStatus list only when the A2L has no BIT_MASK measurement at
// all.
//
// This tab used to hardcode "one word" AND "which address that word sits
// at" (only BIT_MASK measurements at exactly Xcp_Data + 0x24 became rows --
// reading the bits themselves from the A2L was an earlier fix, but the
// single fixed address remained). It went blind again when the firmware
// added a SECOND word, NavDiag at the Xcp_Fusion tail, once diagStatus
// filled up at 32/32 bits (SWE1-FW-011, fw >= 1.19.30): the new diagnostic
// existed on the target and was parsed out of the A2L, but nothing here ever
// looked at any address but the first. Grouping by whichever addresses the
// loaded A2L actually uses removes that assumption the same way the Sensors
// tab, the plot picker and the DFLASH tab already did for their own
// hardcoded lists.
void XcpPanel::rebuildDiagTable()
{
    const QVector<DiagWordGroup> groups =
        buildDiagWordGroups(m_meas, DIAG_FALLBACK_ROWS, DIAG_FALLBACK_LABEL);

    if (!m_diagWordsPage)
        return;

    // Drop the previous sections; m_diagWords[i].wordLbl/table point into
    // them, so the vector is rebuilt right alongside the widgets.
    qDeleteAll(m_diagWordsPage->findChildren<QGroupBox *>(QString(), Qt::FindDirectChildrenOnly));
    m_diagWords.clear();

    auto *col = qobject_cast<QVBoxLayout *>(m_diagWordsPage->layout());
    if (!col)
        return;

    QFont mono("Consolas");
    mono.setStyleHint(QFont::Monospace);

    for (const DiagWordGroup &g : groups) {
        DiagWordUi ui;
        ui.group = g;

        auto *box = new QGroupBox(g.label);
        auto *lay = new QVBoxLayout(box);

        ui.wordLbl = new QLabel(g.label + ": -");
        ui.wordLbl->setFont(mono);
        lay->addWidget(ui.wordLbl);

        ui.table = new QTableWidget(g.rows.size(), 3);
        ui.table->setHorizontalHeaderLabels({"Bit", "Meaning", "Status"});
        ui.table->verticalHeader()->setVisible(false);
        ui.table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        ui.table->setSelectionMode(QAbstractItemView::NoSelection);
        ui.table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        for (int i = 0; i < g.rows.size(); ++i) {
            ui.table->setItem(i, 0, new QTableWidgetItem(QString::number(g.rows[i].bit)));
            ui.table->setItem(i, 1, new QTableWidgetItem(g.rows[i].text));
            ui.table->setItem(i, 2, new QTableWidgetItem("-"));
        }
        lay->addWidget(ui.table);

        col->addWidget(box);
        m_diagWords.append(ui);
    }

    m_diagSummary->setText("Not connected");
    updateDiagLamp();
}

QWidget *XcpPanel::buildDiagTab()
{
    m_diagSummary = new QLabel("Not connected");
    QFont bold = m_diagSummary->font();
    bold.setBold(true);
    bold.setPointSize(bold.pointSize() + 2);
    m_diagSummary->setFont(bold);

    // Overall error lamp: one glance instead of scanning the bit tables.
    m_diagLamp = new QLabel;
    m_diagLamp->setPixmap(lampPixmap(LampColor::Gray, 18));

    // One QGroupBox per diagnostic word, rebuilt by rebuildDiagTable() --
    // same "scrollable page filled dynamically from the A2L" pattern as the
    // Sensors tab (buildSensorsTab/rebuildSensorsTab), because the number of
    // words is A2L-driven, not fixed at one.
    m_diagWordsPage = new QWidget;
    new QVBoxLayout(m_diagWordsPage);
    rebuildDiagTable();

    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setWidget(m_diagWordsPage);

    auto *summaryRow = new QHBoxLayout;
    summaryRow->addWidget(m_diagLamp);
    summaryRow->addWidget(m_diagSummary, 1);

    auto *tab    = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addLayout(summaryRow);
    layout->addWidget(scroll, 1);
    layout->addWidget(new QLabel("See DIAGNOSTICS.md in the firmware repository for details."));
    return tab;
}

QWidget *XcpPanel::buildCalTab()
{
    // A "Description" column, not just a tooltip. These parameters change the
    // behaviour of an estimator, and a name like FusSigmaAccDown says nothing
    // about what raising it does -- the A2L already carries that prose, so show
    // it rather than making the reader hover over every row to find out.
    m_calTable = new QTableWidget(0, 5);
    m_calTable->setHorizontalHeaderLabels({"Parameter", "Description", "Unit",
                                           "Value", ""});
    m_calTable->verticalHeader()->setVisible(false);
    m_calTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_calTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    m_calTable->setWordWrap(true);

    m_calReadBtn   = new QPushButton("Read all");
    m_calExportBtn = new QPushButton("Export...");
    m_calImportBtn = new QPushButton("Import...");
    m_a2lLoadBtn   = new QPushButton("Load A2L...");
    m_calExportBtn->setToolTip("Save the parameter set (table values) to a JSON file");
    m_calImportBtn->setToolTip("Load a parameter set from a JSON file into the table - "
                               "values are then written individually per parameter");
    m_a2lLoadBtn->setToolTip("Load a different A2L file; the table is rebuilt from its "
                             "CHARACTERISTIC list");
    m_calReadBtn->setEnabled(false);
    connect(m_calReadBtn,   &QPushButton::clicked, this, &XcpPanel::readCalibration);
    connect(m_calExportBtn, &QPushButton::clicked, this, &XcpPanel::exportCalibration);
    connect(m_calImportBtn, &QPushButton::clicked, this, &XcpPanel::importCalibration);
    connect(m_a2lLoadBtn,   &QPushButton::clicked, this, &XcpPanel::loadA2lFile);

    m_a2lStatus = new QLabel("-");

    auto *btnRow = new QHBoxLayout;
    btnRow->addWidget(m_calReadBtn);
    btnRow->addWidget(m_a2lLoadBtn);
    btnRow->addStretch(1);
    btnRow->addWidget(m_calImportBtn);
    btnRow->addWidget(m_calExportBtn);

    auto *tab    = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addWidget(m_a2lStatus);
    layout->addWidget(m_calTable, 1);
    layout->addLayout(btnRow);
    layout->addWidget(new QLabel("Rows come from the A2L (CHARACTERISTIC list). "
                                 "RAM working page - defaults apply again after a reset. "
                                 "Persistent parameters: \"DFLASH\" tab."));

    rebuildCalTable();      // fills the table from m_chars loaded in the ctor
    return tab;
}

// (Re)build the calibration rows from the parsed A2L characteristics. Row i
// maps to m_chars[i], so read/write need no extra lookup table.
void XcpPanel::rebuildCalTable()
{
    if (!m_calTable)
        return;

    m_calTable->setRowCount(0);     // drops old items and cell widgets
    m_calRowBtns.clear();
    m_calTable->setRowCount(m_chars.size());

    const bool connected = m_client->isConnected();
    for (int i = 0; i < m_chars.size(); ++i) {
        const A2lChar &c = m_chars[i];

        auto *name = new QTableWidgetItem(c.name);
        name->setFlags(name->flags() & ~Qt::ItemIsEditable);
        if (!c.desc.isEmpty())
            name->setToolTip(c.desc);
        auto *desc = new QTableWidgetItem(c.desc);
        desc->setFlags(desc->flags() & ~Qt::ItemIsEditable);
        desc->setToolTip(c.desc);
        auto *unit = new QTableWidgetItem(c.unit);
        unit->setFlags(unit->flags() & ~Qt::ItemIsEditable);
        m_calTable->setItem(i, 0, name);
        m_calTable->setItem(i, 1, desc);
        m_calTable->setItem(i, 2, unit);
        m_calTable->setItem(i, 3, new QTableWidgetItem("-"));   // editable

        auto *writeBtn = new QPushButton("Write");
        writeBtn->setEnabled(connected);
        connect(writeBtn, &QPushButton::clicked, this, [this, i]() { writeCalRow(i); });
        m_calTable->setCellWidget(i, 4, writeBtn);
        m_calRowBtns.append(writeBtn);
    }

    if (m_a2lStatus) {
        if (m_chars.isEmpty())
            m_a2lStatus->setText("No A2L loaded - use \"Load A2L...\"");
        else
            m_a2lStatus->setText(QString("Loaded %1 characteristics from %2")
                                     .arg(m_chars.size())
                                     .arg(QDir::toNativeSeparators(m_a2lPath)));
    }
}

// Candidate A2L: last one used (QSettings), else the sibling firmware repo.
QString XcpPanel::defaultA2lPath() const
{
    QSettings settings;
    const QString saved = settings.value("a2lPath").toString();
    if (!saved.isEmpty() && QFile::exists(saved))
        return saved;

    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        appDir + "/../../AurixTricore/docs/AurixTricore.a2l",   // exe in build/
        appDir + "/../AurixTricore/docs/AurixTricore.a2l",
        appDir + "/AurixTricore.a2l",
    };
    for (const QString &c : candidates) {
        if (QFile::exists(c))
            return QFileInfo(c).absoluteFilePath();
    }
    return saved;                   // may be empty -> "No A2L loaded"
}

void XcpPanel::loadA2l(const QString &path, bool remember)
{
    QString err;
    const QVector<A2lChar> parsed = A2lModel::parseFile(path, &err);
    if (parsed.isEmpty()) {
        if (m_log)
            m_log->appendPlainText("[A2L load failed: " + err + " (" + path + ")]");
        if (m_a2lStatus && m_chars.isEmpty())
            m_a2lStatus->setText("No A2L loaded - " + err);
        return;                     // keep any previously loaded characteristics
    }

    // The persistent NVM block keeps its own DFLASH tab: every CHARACTERISTIC
    // inside Xcp_Nvm goes to m_nvmChars instead of m_chars, except the command
    // word itself (NVM_CMD_ADDR), which is driven by the SAVE/DFLT buttons and
    // is not a value row.
    m_chars.clear();
    m_nvmChars.clear();
    for (const A2lChar &c : parsed) {
        if (c.addr >= XCP_NVM_ADDR && c.addr < XCP_NVM_ADDR + XCP_NVM_SIZE) {
            if (c.addr != NVM_CMD_ADDR)
                m_nvmChars.append(c);
            continue;
        }
        m_chars.append(c);
    }
    m_a2lPath = path;

    if (remember) {
        QSettings settings;
        settings.setValue("a2lPath", path);
    }
    // Same file also drives the Sensors tab (MEASUREMENT list). A failure here
    // is not fatal: the calibration side has already loaded fine.
    QString measErr;
    const QVector<A2lMeas> meas = A2lModel::parseMeasurements(path, &measErr);
    if (!meas.isEmpty())
        m_meas = meas;

    // Tell the client where the sub-blocks it decodes by hand actually sit.
    // The A2L is generated from the firmware's C structs, so this follows the
    // board across a layout change instead of going quietly stale -- which is
    // what happened when the attitude block was removed and every offset below
    // it shifted by 40 bytes.
    XcpClient::Layout layout;
    auto offsetOf = [this](const char *name) {
        for (const A2lMeas &mm : m_meas)
            if (mm.name == QLatin1String(name))
                return int(mm.addr - XCP_DATA_ADDR);
        return -1;
    };
    layout.imu  = offsetOf("ImuPresent");
    layout.sys  = offsetOf("Core0ExecTime");
    layout.mag  = offsetOf("MagPresent");
    layout.gnss = offsetOf("GnssPresent");
    m_client->setLayout(layout);

    if (m_log)
        m_log->appendPlainText(QString("[A2L loaded: %1 characteristics, %2 measurements from %3]")
                                   .arg(m_chars.size()).arg(m_meas.size()).arg(path));
    // Loggable signals: every MEASUREMENT except the diagnostics bits. The
    // plots keep their own per-pane selection; this list only drives the MF4
    // channel picker.
    m_signalIdx.clear();
    m_navTickIdx = -1;
    for (int i = 0; i < m_meas.size(); ++i) {
        if (!m_meas[i].isBitMask)
            m_signalIdx.append(i);
        if (m_meas[i].name == QLatin1String("NavTickMs"))
            m_navTickIdx = i;           // log time base + lost-sample detection
    }

    rebuildCalTable();
    rebuildNvmTable();
    rebuildSensorsTab();
    rebuildDiagTable();
    for (PlotPane *pane : m_plotPanes)
        pane->setAvailable(m_meas);
    if (m_attitudeView)
        m_attitudeView->setAvailable(m_meas);
    if (m_positionView)
        m_positionView->setAvailable(m_meas);
    if (m_motorView) {
        m_motorView->setAvailable(m_meas);
        m_motorView->setCharsAvailable(m_chars);
        updateMotorReadBackState();
    }
    if (m_ctrlView) {
        m_ctrlView->setAvailable(m_meas);
        m_ctrlView->setCharsAvailable(m_chars);
    }
    emit a2lLoaded(m_meas);   // -> SystemFooter (Actuators lamps)
    emit a2lCharsLoaded(m_chars);   // -> SystemFooter (ARM/DISARM)
}

void XcpPanel::loadA2lFile()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "Load A2L description", m_a2lPath, "A2L (*.a2l);;All files (*)");
    if (path.isEmpty())
        return;
    loadA2l(path, /*remember=*/true);
}

// Same 5-column shape as the Calibration tab (Parameter/Description/Unit/
// Value/Write) -- see rebuildCalTable(). Rows come from m_nvmChars, filled by
// loadA2l() from every A2L CHARACTERISTIC inside the Xcp_Nvm block.
QWidget *XcpPanel::buildNvmTab()
{
    m_nvmTable = new QTableWidget(0, 5);
    m_nvmTable->setHorizontalHeaderLabels({"Parameter", "Description", "Unit",
                                           "Value", ""});
    m_nvmTable->verticalHeader()->setVisible(false);
    m_nvmTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_nvmTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    m_nvmTable->setWordWrap(true);

    m_nvmA2lStatus = new QLabel("-");

    m_nvmReadBtn = new QPushButton("Read all");
    m_nvmSaveBtn = new QPushButton("Save to DFLASH");
    m_nvmDfltBtn = new QPushButton("Load defaults");
    m_nvmSaveBtn->setToolTip("Persist the NVM block in the DFLASH, surviving resets (SAVE)");
    m_nvmDfltBtn->setToolTip("Load the NVM defaults into RAM - does not save (DFLT)");
    m_nvmReadBtn->setEnabled(false);
    m_nvmSaveBtn->setEnabled(false);
    m_nvmDfltBtn->setEnabled(false);
    connect(m_nvmReadBtn, &QPushButton::clicked, this, &XcpPanel::readNvmParams);
    connect(m_nvmSaveBtn, &QPushButton::clicked, this, &XcpPanel::saveNvmToFlash);
    connect(m_nvmDfltBtn, &QPushButton::clicked, this, &XcpPanel::loadNvmDefaults);

    m_nvmStatus = new QLabel("-");

    auto *btnRow = new QHBoxLayout;
    btnRow->addWidget(m_nvmReadBtn);
    btnRow->addStretch(1);
    btnRow->addWidget(m_nvmDfltBtn);
    btnRow->addWidget(m_nvmSaveBtn);

    auto *statusRow = new QHBoxLayout;
    statusRow->addWidget(new QLabel("Last command:"));
    statusRow->addWidget(m_nvmStatus, 1);

    auto *tab    = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addWidget(new QLabel("Persistent parameters: every A2L CHARACTERISTIC inside the "
                                 "Xcp_Nvm block (0x70030200, 256 B) - only this block is stored "
                                 "in the DFLASH. Add one to the firmware's A2L and it appears "
                                 "here, editable, with no GUI change."));
    layout->addWidget(m_nvmA2lStatus);
    layout->addWidget(m_nvmTable, 1);
    layout->addLayout(btnRow);
    layout->addLayout(statusRow);
    layout->addWidget(new QLabel("Storage health: see diagnostic bit 12 (NVM fault)."));

    rebuildNvmTable();      // fills the table from m_nvmChars loaded in the ctor
    return tab;
}

// (Re)build the DFLASH rows from the parsed A2L characteristics inside the
// Xcp_Nvm block. Row i maps to m_nvmChars[i], mirroring rebuildCalTable().
void XcpPanel::rebuildNvmTable()
{
    if (!m_nvmTable)
        return;

    QFont mono("Consolas");
    mono.setStyleHint(QFont::Monospace);

    m_nvmTable->setRowCount(0);     // drops old items and cell widgets
    m_nvmRowBtns.clear();
    m_nvmTable->setRowCount(m_nvmChars.size());

    const bool connected = m_client->isConnected();
    for (int i = 0; i < m_nvmChars.size(); ++i) {
        const A2lChar &c = m_nvmChars[i];

        auto *name = new QTableWidgetItem(c.name);
        name->setFlags(name->flags() & ~Qt::ItemIsEditable);
        if (!c.desc.isEmpty())
            name->setToolTip(c.desc);
        auto *desc = new QTableWidgetItem(c.desc);
        desc->setFlags(desc->flags() & ~Qt::ItemIsEditable);
        desc->setToolTip(c.desc);
        auto *unit = new QTableWidgetItem(c.unit);
        unit->setFlags(unit->flags() & ~Qt::ItemIsEditable);
        auto *value = new QTableWidgetItem("-");   // editable
        value->setFont(mono);                      // fixed decimals, stable width
        m_nvmTable->setItem(i, 0, name);
        m_nvmTable->setItem(i, 1, desc);
        m_nvmTable->setItem(i, 2, unit);
        m_nvmTable->setItem(i, 3, value);

        auto *writeBtn = new QPushButton("Write");
        writeBtn->setEnabled(connected);
        connect(writeBtn, &QPushButton::clicked, this, [this, i]() { writeNvmRow(i); });
        m_nvmTable->setCellWidget(i, 4, writeBtn);
        m_nvmRowBtns.append(writeBtn);
    }

    if (m_nvmA2lStatus) {
        if (m_nvmChars.isEmpty())
            m_nvmA2lStatus->setText("No Xcp_Nvm characteristics in the loaded A2L - "
                                    "nothing persistent to show");
        else
            m_nvmA2lStatus->setText(QString("%1 persistent parameter(s) from the A2L")
                                     .arg(m_nvmChars.size()));
    }
}



// ---------------------------------------------------------------------------
// Plot & Log configuration
//
// Setting up a specific test - several plots, the right signals on each, the
// right log channels - takes real time, and losing it on every restart is the
// actual complaint. So two things happen here:
//
//   * the current layout is autosaved to QSettings on every change and
//     restored at start-up, so a plain restart needs no action at all;
//   * it can also be saved to a named .json file, so different tests keep
//     their own setups and can be shared or version-controlled.
//
// Signals are stored BY NAME, never by index. Indices shift the moment the
// firmware gains or loses a MEASUREMENT, which would silently repoint a saved
// plot at the wrong signal - the sort of failure that looks like a sensor bug.
// A name that no longer exists is simply dropped.
// ---------------------------------------------------------------------------
namespace { constexpr int PLOTCFG_VERSION = 1; }

QJsonObject XcpPanel::configToJson() const
{
    QJsonArray plots;
    for (const PlotPane *pane : m_plotPanes) {
        QJsonArray sigs;
        for (const QString &n : pane->selectedNames())
            sigs.append(n);
        QJsonObject p;
        p["signals"] = sigs;
        plots.append(p);
    }

    QJsonArray logChans;
    for (int idx : m_logSel)
        if (idx >= 0 && idx < m_signalIdx.size())
            logChans.append(m_meas[m_signalIdx[idx]].name);

    QJsonObject root;
    root["version"]     = PLOTCFG_VERSION;
    root["plots"]       = plots;
    root["logChannels"] = logChans;
    return root;
}

void XcpPanel::applyConfig(const QJsonObject &obj)
{
    if (obj.value("version").toInt() != PLOTCFG_VERSION) {
        m_log->appendPlainText("[Plot config ignored: unsupported version]");
        return;
    }

    // Rebuild the panes from scratch so loading is idempotent.
    const QVector<PlotPane *> old = m_plotPanes;
    m_plotPanes.clear();
    for (PlotPane *p : old) {
        m_plotGrid->removeWidget(p);
        p->deleteLater();
    }

    const QJsonArray plots = obj.value("plots").toArray();
    for (const QJsonValue &pv : plots) {
        addPlotPane();
        QVector<QString> names;
        for (const QJsonValue &sv : pv.toObject().value("signals").toArray())
            names.append(sv.toString());
        m_plotPanes.last()->setSelectedNames(names);
    }
    relayoutPlots();

    // Log channels resolve by name; anything the current A2L no longer
    // describes is dropped rather than shifting the remaining selection.
    m_logSel.clear();
    for (const QJsonValue &lv : obj.value("logChannels").toArray()) {
        const QString want = lv.toString();
        for (int i = 0; i < m_signalIdx.size(); ++i) {
            if (m_meas[m_signalIdx[i]].name == want) {
                m_logSel.append(i);
                break;
            }
        }
    }

    // Save once more at the very end. Building the panes above already fires
    // autosaves, but those run while m_logSel still holds the previous value,
    // so without this the log-channel selection is written back empty and is
    // lost on the next restart even though the plots survive.
    autosaveConfig();
}

void XcpPanel::autosaveConfig()
{
    QSettings settings;
    settings.setValue("plotConfig",
                      QString::fromUtf8(QJsonDocument(configToJson()).toJson(QJsonDocument::Compact)));
}

void XcpPanel::restoreAutosavedConfig()
{
    QSettings settings;
    const QString js = settings.value("plotConfig").toString();
    if (js.isEmpty())
        return;

    // Without an A2L there is nothing to resolve signal names against, so the
    // restore would produce empty plots - and the next autosave would then
    // overwrite a perfectly good saved layout with that emptiness. Leave the
    // setting untouched instead.
    if (m_meas.isEmpty()) {
        m_log->appendPlainText("[Plot layout not restored: no A2L loaded]");
        return;
    }

    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(js.toUtf8(), &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject())
        return;                       // corrupt setting: start empty, no fuss

    applyConfig(doc.object());
    if (!m_plotPanes.isEmpty())
        m_log->appendPlainText(QString("[Plot layout restored: %1 plot(s)]")
                                   .arg(m_plotPanes.size()));
}

void XcpPanel::saveConfigToFile()
{
    QString path = QFileDialog::getSaveFileName(
        this, "Save plot & log configuration", QString(),
        "Plot configuration (*.json);;All files (*)");
    if (path.isEmpty())
        return;
    if (!path.endsWith(".json", Qt::CaseInsensitive))
        path += ".json";

    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        m_log->appendPlainText("[Config save failed: " + f.errorString() + "]");
        return;
    }
    f.write(QJsonDocument(configToJson()).toJson(QJsonDocument::Indented));
    m_log->appendPlainText("[Configuration saved: " + QDir::toNativeSeparators(path) + "]");
}

void XcpPanel::loadConfigFromFile()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "Load plot & log configuration", QString(),
        "Plot configuration (*.json);;All files (*)");
    if (path.isEmpty())
        return;

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        m_log->appendPlainText("[Config load failed: " + f.errorString() + "]");
        return;
    }

    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        m_log->appendPlainText("[Config load failed: " + err.errorString() + "]");
        return;
    }

    applyConfig(doc.object());
    autosaveConfig();
    m_log->appendPlainText(QString("[Configuration loaded: %1 - %2 plot(s)]")
                               .arg(QDir::toNativeSeparators(path))
                               .arg(m_plotPanes.size()));
}

QWidget *XcpPanel::buildPlotTab()
{
    // No plots exist at start-up: the user adds one and picks its signals.
    // With ~56 signals in the A2L, anything shown by default is either noise
    // or an arbitrary guess, and mixing rad with g and Pa on one autoscaled
    // axis is unreadable. Panes are laid out two per row.
    m_plotGridHost = new QWidget;
    m_plotGrid     = new QGridLayout(m_plotGridHost);
    m_plotGrid->setContentsMargins(0, 0, 0, 0);

    auto *plotScroll = new QScrollArea;
    plotScroll->setWidgetResizable(true);
    plotScroll->setWidget(m_plotGridHost);

    m_addPlotBtn = new QPushButton("Add plot");
    m_addPlotBtn->setToolTip("Create another plot and choose the signals it draws");
    connect(m_addPlotBtn, &QPushButton::clicked, this, [this]() { addPlotPane(); });

    m_plotHint = new QLabel("No plots yet - press \"Add plot\", then \"Signals...\" to choose what it draws.");

    auto *saveCfgBtn = new QPushButton("Save config...");
    saveCfgBtn->setToolTip("Save the plots, their signals and the log channel "
                           "selection to a file, so a test setup can be reused");
    connect(saveCfgBtn, &QPushButton::clicked, this, &XcpPanel::saveConfigToFile);

    auto *loadCfgBtn = new QPushButton("Load config...");
    connect(loadCfgBtn, &QPushButton::clicked, this, &XcpPanel::loadConfigFromFile);

    auto *topRow = new QHBoxLayout;
    topRow->addWidget(m_addPlotBtn);
    topRow->addWidget(saveCfgBtn);
    topRow->addWidget(loadCfgBtn);
    topRow->addWidget(m_plotHint, 1);

    m_logStartBtn = new QPushButton("Start Log");
    m_logStopBtn  = new QPushButton("Stop Log");
    m_logSaveBtn  = new QPushButton("Save...");
    m_logStatus   = new QLabel("No log");
    m_logStartBtn->setEnabled(false);
    m_logStopBtn->setEnabled(false);
    m_logSaveBtn->setEnabled(false);
    connect(m_logStartBtn, &QPushButton::clicked, this, &XcpPanel::startLogging);
    connect(m_logStopBtn,  &QPushButton::clicked, this, &XcpPanel::stopLogging);
    connect(m_logSaveBtn,  &QPushButton::clicked, this, &XcpPanel::saveLogging);

    auto *logRow = new QHBoxLayout;
    logRow->addWidget(new QLabel("Log (independent of the plots):"));
    logRow->addWidget(m_logStartBtn);
    logRow->addWidget(m_logStopBtn);
    logRow->addWidget(m_logSaveBtn);
    logRow->addWidget(m_logStatus, 1);

    auto *tab    = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addLayout(topRow);
    layout->addWidget(plotScroll, 1);
    layout->addLayout(logRow);
    return tab;
}

// Append a pane and re-flow the grid two columns wide.
void XcpPanel::addPlotPane()
{
    auto *pane = new PlotPane(m_plotPanes.size(), m_meas, m_plotGridHost);
    connect(pane, &PlotPane::removeRequested, this, &XcpPanel::removePlotPane);
    connect(pane, &PlotPane::configChanged,   this, &XcpPanel::autosaveConfig);
    m_plotPanes.append(pane);
    relayoutPlots();
    autosaveConfig();
}

void XcpPanel::removePlotPane(PlotPane *pane)
{
    const int i = m_plotPanes.indexOf(pane);
    if (i < 0)
        return;
    m_plotPanes.remove(i);
    m_plotGrid->removeWidget(pane);
    pane->deleteLater();
    relayoutPlots();
    autosaveConfig();
}

// Two plots per row, as wide as the tab allows.
void XcpPanel::relayoutPlots()
{
    for (PlotPane *p : m_plotPanes)
        m_plotGrid->removeWidget(p);

    for (int i = 0; i < m_plotPanes.size(); ++i)
        m_plotGrid->addWidget(m_plotPanes[i], i / 2, i % 2);

    m_plotGrid->setColumnStretch(0, 1);
    m_plotGrid->setColumnStretch(1, 1);
    if (m_plotHint)
        m_plotHint->setVisible(m_plotPanes.isEmpty());
}

// "Attitude" tab (SYS1-015 + SYS1-016): a 3D model rotated by AttQuat0..3 on
// the left, a top-down position panel on the right (QSplitter) -- both fed
// from the same DAQ delivery path as the plots, see setAvailable()/
// feedSample() in loadA2l() and onMeasurements() below, and AttitudeView's/
// PositionView's own header comments. The attitude view itself is unchanged
// by the position panel's addition (SYS2-GUI-003).
// Without a usable read-back window the manual ON handshake could only time
// out; say why once in the log and in the tab instead.
void XcpPanel::updateMotorReadBackState()
{
    const MotorReadPlan plan = motorReadPlan(m_chars);
    if (m_motorView)
        m_motorView->setReadBackProblem(plan.reason);
    if (!plan.reason.isEmpty() && !m_motorSpanLogged) {
        m_motorSpanLogged = true;
        m_log->appendPlainText("[Motors] " + plan.reason);
    }
    if (plan.reason.isEmpty())
        m_motorSpanLogged = false;
}

// "Motors" tab: ARM/DISARM, manual throttle and per-motor sliders. The view
// does no XCP I/O; its write requests land in writeMotorChar().
QWidget *XcpPanel::buildMotorsTab()
{
    m_motorView = new MotorView;
    m_motorView->setAvailable(m_meas);
    m_motorView->setCharsAvailable(m_chars);
    updateMotorReadBackState();
    connect(m_motorView, &MotorView::armRequested,      this, &XcpPanel::armMotors);
    connect(m_motorView, &MotorView::disarmRequested,   this, &XcpPanel::disarmMotors);
    connect(m_motorView, &MotorView::writeCharRequested, this, &XcpPanel::writeMotorChar);
    connect(m_motorView, &MotorView::stopAllRequested,  this, &XcpPanel::stopAllMotors);
    connect(m_motorView, &MotorView::readBackRequested, this, &XcpPanel::readMotorBack);
    connect(m_motorView, &MotorView::logMessage, this, [this](const QString &t) { m_log->appendPlainText(t); });
    connect(this, &XcpPanel::motorCharsRead, m_motorView, &MotorView::onCharsRead);
    m_motorSpReadTimer = new QTimer(this);
    m_motorSpReadTimer->setSingleShot(true);
    m_motorSpReadTimer->setInterval(200);
    connect(m_motorSpReadTimer, &QTimer::timeout, this, &XcpPanel::readMotorBack);
    return m_motorView;
}

QWidget *XcpPanel::buildAttitudeTab()
{
    m_attitudeView = new AttitudeView;
    m_attitudeView->setAvailable(m_meas);   // m_meas already loaded by loadA2l() above

    m_positionView = new PositionView;
    m_positionView->setAvailable(m_meas);

    auto *splitter = new QSplitter(Qt::Horizontal);
    splitter->addWidget(m_attitudeView);
    splitter->addWidget(m_positionView);
    splitter->setStretchFactor(0, 1);
    splitter->setStretchFactor(1, 1);

    // Flight-controller operation (setpoints, Shadow / Drive, thrust, setpoint vs
    // actual) in the lower part of the same tab; the splitter handle lets the
    // 3D view / position panel give way. The panel does no XCP I/O itself.
    m_ctrlView = new CtrlView;
    m_ctrlView->setAvailable(m_meas);
    m_ctrlView->setCharsAvailable(m_chars);
    connect(m_ctrlView, &CtrlView::writeCharRequested, this, &XcpPanel::writeCtrlChar);
    connect(m_ctrlView, &CtrlView::readBackRequested,  this, &XcpPanel::readCtrlBack);
    connect(m_ctrlView, &CtrlView::logMessage, this, [this](const QString &t) { m_log->appendPlainText(t); });
    connect(this, &XcpPanel::ctrlCharsRead,   m_ctrlView, &CtrlView::onCharsRead);
    connect(this, &XcpPanel::motorCharsRead,  m_ctrlView, &CtrlView::onMotorCharsRead);
    m_ctrlPollTimer = new QTimer(this);
    m_ctrlPollTimer->setInterval(500);
    connect(m_ctrlPollTimer, &QTimer::timeout, this, &XcpPanel::readCtrlBack);
    m_ctrlReadTimer = new QTimer(this);
    m_ctrlReadTimer->setSingleShot(true);
    m_ctrlReadTimer->setInterval(60);
    connect(m_ctrlReadTimer, &QTimer::timeout, this, &XcpPanel::readCtrlBack);

    auto *vsplit = new QSplitter(Qt::Vertical);
    vsplit->addWidget(splitter);
    vsplit->addWidget(m_ctrlView);
    vsplit->setStretchFactor(0, 5);
    vsplit->setStretchFactor(1, 6);
    vsplit->setChildrenCollapsible(false);

    auto *tab = new QWidget;
    auto *layout = new QVBoxLayout(tab);
    layout->addWidget(vsplit);
    return tab;
}

void XcpPanel::toggleConnection()
{
    if (m_client->isConnected()) {
        // Disconnecting by hand means it should stay disconnected.
        m_autoConnect = false;
        m_reconnectTimer->stop();
        m_client->disconnectFromSlave();
        return;
    }

    m_autoConnect    = true;    // pressing Connect re-arms the retries
    m_retryLogged    = false;
    m_retryErrLogged = false;
    tryAutoConnect();
}

void XcpPanel::tryAutoConnect()
{
    if (m_client->isConnected())
        return;

    m_reconnectTimer->stop();

    // Log the attempt once per burst; the retries afterwards stay silent so a
    // board that is off does not fill the log.
    if (!m_retryLogged) {
        m_log->appendPlainText(QString("[Connecting to %1:%2 ...]")
                                   .arg(m_hostEdit->text())
                                   .arg(m_portBox->value()));
        m_retryLogged = true;
    }

    // connectToSlave() may emit disconnected() itself while clearing a stale
    // session - that must not count as a drop and schedule another retry.
    m_inConnect = true;
    m_client->connectToSlave(m_hostEdit->text(), quint16(m_portBox->value()));
    m_inConnect = false;

    // An invalid IP never reaches the socket, so no timeout will arrive to
    // drive the next retry - schedule it here.
    if (!m_client->isConnected() && m_autoConnect && !m_reconnectTimer->isActive())
        m_reconnectTimer->start();
}

void XcpPanel::onConnected(const QString &ident)
{
    m_reconnectTimer->stop();
    m_retryLogged    = false;
    m_retryErrLogged = false;
    m_identLbl->setText(ident.isEmpty() ? "(unknown)" : ident);
    m_log->appendPlainText("[Connected: " + m_identLbl->text() + "]");
    setConnectedState(true);
    m_timeBase.restart();
    for (PlotPane *pane : m_plotPanes)
        pane->clearData();
    m_lastDaqMs = 0;
    m_lastShowMs = -1;
    m_lastWarnMs = -1;
    m_gapDet.reset();                           // nominal step is learned per session
    m_gapPendGaps = m_gapPendMissing = m_gapPendDups = 0;
    m_gapLogMs = -1;
    m_pollTimer->start();
    readCalibration();                          // populate the calibration tab
    // How many bytes to move comes from the A2L, not from a constant here: add
    // a MEASUREMENT and both the poll and the DAQ list grow to cover it.
    const QVector<XcpClient::Block> blocks = measurementBlocks();
    m_client->pollMeasurements(blocks);   // one poll: version + magic
    m_client->startDaq(blocks);           // then event-driven streaming
}

void XcpPanel::onDaqStarted()
{
    m_log->appendPlainText("[DAQ started - measurements arrive event-driven (board rate: 10 ms from fw 1.19.36, 100 ms before)]");
}

void XcpPanel::onDaqFailed()
{
    m_log->appendPlainText("[DAQ not available - falling back to polling]");
}

void XcpPanel::onDisconnected()
{
    if (m_inConnect)
        return;                 // stale session torn down inside connectToSlave

    m_pollTimer->stop();
    setConnectedState(false);
    // Only the first drop of a burst is worth a line; the retries are silent.
    if (!m_retryLogged)
        m_log->appendPlainText("[Disconnected]");

    if (m_autoConnect)
        m_reconnectTimer->start();
}

void XcpPanel::onMeasurements(const XcpClient::Measurements &m)
{
    // Every valid sample is logged; the display is refreshed at most every SHOW_MS
    // (daqDue, tested in daq_selfcheck). An invalid sample is never logged and
    // does not use the display slot, so it cannot starve the display; it only
    // refreshes footer / Sensors tab and the warning line, at most once per second.
    const qint64 rxMs = m_timeBase.elapsed();
    if (!m.valid) {
        if (daqDue(m_lastWarnMs, rxMs, 1000)) {
            m_lastWarnMs = rxMs;
            emit measurementsUpdated(m);
            updateSensorValues(m);
            m_log->appendPlainText("[Warning: magic word mismatch - firmware incompatible with this GUI?]");
        }
        return;
    }
    const bool show = daqDue(m_lastShowMs, rxMs, SHOW_MS);
    if (show) {
        m_lastShowMs = rxMs;
        emit measurementsUpdated(m);   // permanent footer (core load / Ethernet)
        updateSensorValues(m);         // A2L-driven Sensors tab
    }

    m_lastDaqMs = rxMs;
    if (m_ctrlView)
        m_ctrlView->noteSample(m);     // every valid sample: the hand-over needs the newest CtrlThrustCmd
    if (show)
        showMeasurements(m);
    logMeasurements(m, show);
}

// Labels, tables, plots and the tab views: the display half of onMeasurements().
void XcpPanel::showMeasurements(const XcpClient::Measurements &m)
{
    m_versionLbl->setText(QString("%1.%2.%3")
                              .arg(m.verMajor).arg(m.verMinor).arg(m.verStep));

    const quint32 s = m.tickMs / 1000;
    m_uptimeLbl->setText(QString("%1:%2:%3")
                             .arg(s / 3600, 2, 10, QChar('0'))
                             .arg((s / 60) % 60, 2, 10, QChar('0'))
                             .arg(s % 60, 2, 10, QChar('0')));

    m_tempLbl->setText(QString::number(double(m.dieTempC), 'f', 1) + " °C");
    m_dtscLbl->setText(QString::number(double(m.dtscTempC), 'f', 1) + " °C");
    m_vddLbl->setText(QString::number(double(m.vddCore), 'f', 3) + " V");
    m_vddp3Lbl->setText(QString::number(double(m.vddp3), 'f', 3) + " V");
    m_vextLbl->setText(QString::number(double(m.vext), 'f', 3) + " V");

    if (m.baroPresent) {
        // show hPa (1 hPa = 100 Pa) — the familiar barometric unit
        m_baroPressLbl->setText(QString::number(double(m.baroPressPa) / 100.0, 'f', 2) + " hPa");
        m_baroTempLbl->setText(QString::number(double(m.baroTempC), 'f', 1) + " °C");
        m_baroAltLbl->setText(QString::number(double(m.baroAltM), 'f', 1) + " m (vs 1013.25 hPa)");
    } else {
        m_baroPressLbl->setText("n/a (not detected)");
        m_baroTempLbl->setText("n/a");
        m_baroAltLbl->setText("n/a");
    }

    if (m.imuPresent) {
        m_imuAccelLbl->setText(QString("%1, %2, %3 g")
                                   .arg(double(m.accelX), 0, 'f', 2)
                                   .arg(double(m.accelY), 0, 'f', 2)
                                   .arg(double(m.accelZ), 0, 'f', 2));
        m_imuGyroLbl->setText(QString("%1, %2, %3 °/s")
                                  .arg(double(m.gyroX), 0, 'f', 1)
                                  .arg(double(m.gyroY), 0, 'f', 1)
                                  .arg(double(m.gyroZ), 0, 'f', 1));
        m_imuTempLbl->setText(QString::number(double(m.imuTempC), 'f', 1) + " °C");
    } else {
        m_imuAccelLbl->setText("n/a (not detected)");
        m_imuGyroLbl->setText("n/a");
        m_imuTempLbl->setText("n/a");
    }

    updateDiagTable(m);

    // plot feed
    const double t = double(m_timeBase.elapsed()) / 1000.0;
    for (PlotPane *pane : m_plotPanes)
        pane->append(t, m.blockBase, m.blockRaw, m.baroPresent, m.imuPresent);
    if (m_attitudeView)
        m_attitudeView->feedSample(m);
    if (m_positionView)
        m_positionView->feedSample(m);
    if (m_motorView)
        m_motorView->feedSample(m);
    if (m_ctrlView)
        m_ctrlView->feedSample(m);
}

// Runs for every valid DAQ sample: gap detection on NavTickMs, DISARM
// confirmation and the MF4 row.
void XcpPanel::logMeasurements(const XcpClient::Measurements &m, bool show)
{
    const qint64 nowMs = m_timeBase.elapsed();
    bool    haveTick = false;
    quint32 tick     = 0;
    if (m_navTickIdx >= 0 && m_navTickIdx < m_meas.size()) {
        double v = 0.0;
        if (A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[m_navTickIdx], &v)
            && std::isfinite(v) && v >= 0.0 && v <= 4294967295.0) {
            tick     = quint32(v);
            haveTick = true;
        }
    }
    if (haveTick)
        trackDaqTick(tick, nowMs);

    if (m_disarmPending) {
        for (const A2lMeas &me : m_meas) {
            if (me.name != QLatin1String("EscMotorState"))
                continue;
            double st = 0.0;
            if (A2lModel::decodeFrom(m.blockBase, m.blockRaw, me, &st) && (int(st) == 0 || int(st) == 3)) {
                m_log->appendPlainText(QString("[Motors] %1 after %2 ms")
                                           .arg(motorStateName(int(st)))
                                           .arg(m_disarmClock.elapsed()));
                m_disarmPending = false;
            }
            break;
        }
        if (m_disarmPending && m_disarmClock.elapsed() > 10000)
            m_disarmPending = false;
    }

    if (m_logging) {
        QVector<double> values;
        values.reserve(m_logSel.size());
        for (int idx : m_logSel) {
            double v = 0.0;
            if (idx >= 0 && idx < m_signalIdx.size())
                (void)A2lModel::decodeFrom(m.blockBase, m.blockRaw, m_meas[m_signalIdx[idx]], &v);
            values.append(v);
        }
        for (const QString &n : m_logMotorChars)
            values.append(double(m_motorLast.value(n, 0u)));
        for (int i = 0; i < m_logTunChars.size(); ++i)
            values.append(m_logTunMs[i] >= 0 && nowMs - m_logTunMs[i] <= 1000 ? m_logTunVal[i] : qQNaN());
        // CAL_ctrl* read-back (2 Hz poll): held between reads, NaN once older than 3 s or never read
        for (const A2lChar &c : m_logCtrlChars) {
            const auto ms = m_ctrlLastMs.constFind(c.name);
            values.append(ms != m_ctrlLastMs.constEnd() && nowMs - ms.value() <= 3000
                              ? m_ctrlLast.value(c.name, qQNaN()) : qQNaN());
        }
        // PC receive time as an extra channel (last), master time from the board tick
        values.append(double(nowMs - m_logStartMs) / 1000.0);
        m_mf4.append(m_logClock.feed(haveTick, tick, nowMs), values);
        if (show)
            updateLogStatus();
    }
}

// Modal picker shown before each logging session. Returns false if the user
// cancelled or left everything unchecked; otherwise fills *out with the chosen
// channel indices (into m_signalIdx, i.e. the A2L MEASUREMENT list).
bool XcpPanel::chooseLogChannels(QVector<int> *out)
{

    QDialog dlg(this);
    dlg.setWindowTitle("Select channels to log");
    auto *v = new QVBoxLayout(&dlg);
    v->addWidget(new QLabel("Choose which measurement values to record:"));

    // The A2L describes ~56 signals, so the picker scrolls.
    auto *listHost = new QWidget;
    auto *listCol  = new QVBoxLayout(listHost);
    QVector<QCheckBox *> boxes;
    for (int i = 0; i < m_signalIdx.size(); ++i) {
        const A2lMeas &mm = m_meas[m_signalIdx[i]];
        auto *cb = new QCheckBox(mm.name
                                 + (mm.unit.isEmpty() ? QString() : " [" + mm.unit + "]"));
        cb->setToolTip(mm.desc);
        // default: all on for the first session, else remember the last choice
        cb->setChecked(m_logSel.isEmpty() ? true : m_logSel.contains(i));
        boxes.append(cb);
        listCol->addWidget(cb);
    }
    auto *listScroll = new QScrollArea;
    listScroll->setWidgetResizable(true);
    listScroll->setWidget(listHost);
    listScroll->setMinimumHeight(400);
    v->addWidget(listScroll, 1);

    auto *selAllBtn = new QPushButton("Select all");
    connect(selAllBtn, &QPushButton::clicked, &dlg, [&boxes]() {
        for (QCheckBox *b : boxes) b->setChecked(true);
    });

    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

    auto *btnRow = new QHBoxLayout;
    btnRow->addWidget(selAllBtn);
    btnRow->addStretch(1);
    btnRow->addWidget(buttons);
    v->addLayout(btnRow);

    if (dlg.exec() != QDialog::Accepted)
        return false;

    out->clear();
    for (int i = 0; i < boxes.size(); ++i)
        if (boxes[i]->isChecked())
            out->append(i);
    return !out->isEmpty();
}

void XcpPanel::startLogging()
{
    if (m_saving)
        return;                         // the buffer is being written

    QVector<int> sel;
    if (!chooseLogChannels(&sel)) {
        m_log->appendPlainText("[Logging not started - cancelled or no channels selected]");
        return;
    }
    // The controller's own signals always ride along (the picker remembers an
    // older choice that predates them): every Ctrl* measurement plus the height signals (NavPosDown, NavVelDown,
    // NavVerticalOk) are in the file, so the height error is reconstructible from any log.
    int ctrlAdded = 0;
    for (int i = 0; i < m_signalIdx.size(); ++i)
        if (logAlwaysSignal(m_meas[m_signalIdx[i]].name) && !sel.contains(i)) {
            sel.append(i);
            ++ctrlAdded;
        }
    if (ctrlAdded > 0)
        m_log->appendPlainText(QString("[Logging: %1 Ctrl* / height signals added to the selection]").arg(ctrlAdded));
    m_logSel = sel;
    autosaveConfig();

    QVector<Mf4Writer::Channel> cfg;
    cfg.reserve(sel.size());
    for (int idx : sel) {
        const A2lMeas &mm = m_meas[m_signalIdx[idx]];
        cfg.append({mm.name, mm.unit, mm.type == A2lType::Float32});
    }
    // Motor setpoint words (read-back values) ride along as uint32 channels
    // whenever the A2L has them: the unit of the four setpoints is given by
    // CAL_motorSpMode in the same file (0 DShot, 1 rpm).
    m_logMotorChars.clear();
    if (motorReadPlan(m_chars).ok) {
        for (const char *n : { "CAL_motorSpMode", "CAL_motorManualSp_M1", "CAL_motorManualSp_M2",
                               "CAL_motorManualSp_M3", "CAL_motorManualSp_M4", "CAL_motorSpMax", "CAL_motorManual" }) {
            const QString name = QString::fromLatin1(n);
            for (const auto &c : m_chars) {
                if (c.name == name) {
                    m_logMotorChars.append(name);
                    cfg.append({name, QString(), false});
                    break;
                }
            }
        }
    }
    // Tuning words: all chars of the anchor's 0x100 block (see logTuningAnchor),
    // polled while logging (one <= 60 B chunk per 100 ms tick, round-robin) and
    // stored as float32 read-back values; NaN = not read yet or no reply for > 1 s.
    m_logTunChars.clear();
    m_logTunChunk = 0;
    quint32 tunBlock = 0;
    bool haveBlock = false;
    for (const A2lChar &c : m_chars)
        if (c.name == QLatin1String(logTuningAnchor)) {
            tunBlock = c.addr & 0xFFFFFF00u;
            haveBlock = true;
        }
    for (const A2lChar &c : m_chars)
        if (haveBlock && (c.addr & 0xFFFFFF00u) == tunBlock) {
            m_logTunChars.append(c);
            cfg.append({c.name, c.unit, true});
        }
    m_logTunVal.fill(qQNaN(), m_logTunChars.size());
    m_logTunMs.fill(-1, m_logTunChars.size());
    m_logTunSentMs = -1;
    if (!m_logTunChars.isEmpty()) {
        if (!m_logTunTimer) {
            m_logTunTimer = new QTimer(this);
            m_logTunTimer->setInterval(100);
            connect(m_logTunTimer, &QTimer::timeout, this, &XcpPanel::pollTuningWords);
        }
        m_logTunTimer->start();
        pollTuningWords();
    }
    // Flight-controller words (mode, thrust, setpoints, gains, tilt limit, rpm min):
    // every CAL_ctrl* characteristic of the A2L, as float32 read-back values from
    // the controller panel's 2 Hz poll (NaN = unknown, never a stale value).
    m_logCtrlChars.clear();
    for (const A2lChar &c : m_chars)
        if (ctrlIsChar(c.name)) {
            m_logCtrlChars.append(c);
            cfg.append({c.name, c.unit, true});
        }
    // Receive time of every row (s since logging started), float64: the master
    // time is the board tick when the A2L has NavTickMs (see DaqLogClock), this
    // keeps the PC view of the same rows.
    cfg.append({QStringLiteral("GuiRxTime"), QStringLiteral("s"), true, true});
    m_mf4.begin(cfg);

    m_logStartMs = m_timeBase.elapsed();
    m_logClock.reset();
    m_gapDet.resetCounts();
    m_logging    = true;
    updateLogButtons(m_client->isConnected());
    m_log->appendPlainText(m_navTickIdx >= 0
        ? QString("[Logging started - %1 channels, time base: board tick NavTickMs]").arg(sel.size())
        : QString("[Logging started - %1 channels, time base: PC receive time (no NavTickMs in this A2L)]").arg(sel.size()));
    updateLogStatus();
}

void XcpPanel::stopLogging()
{
    m_logging = false;
    if (m_logTunTimer)
        m_logTunTimer->stop();
    updateLogButtons(m_client->isConnected());
    flushGapLog(m_timeBase.elapsed(), true);
    m_log->appendPlainText(QString("[Logging stopped: %1 samples; %2]").arg(m_mf4.count()).arg(gapSummary()));
    updateLogStatus();
}

void XcpPanel::saveLogging()
{
    const QString suggested = "aurix_log_"
        + QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".mf4";
    const QString path = QFileDialog::getSaveFileName(
        this, "Save MF4 log", suggested, "ASAM MDF 4 (*.mf4)");
    if (path.isEmpty())
        return;

    // Build + write on a worker thread: for a long log this takes seconds, and the
    // GUI thread must keep the XCP keep-alive going (the board drops the link
    // after 500 ms). The copy of the writer shares the sample buffers (O(1));
    // Start and Save stay disabled until it is done, so nothing touches the data.
    m_saving   = true;
    m_savePath = path;
    updateLogButtons(m_client->isConnected());
    m_log->appendPlainText(QString("[MF4 saving: %1 samples to %2 ...]").arg(m_mf4.count()).arg(path));
    const Mf4Writer snapshot = m_mf4;
    m_saveWatcher.setFuture(QtConcurrent::run([snapshot, path]() {
        QString err;
        if (snapshot.save(path, &err))
            return QString();
        return err.isEmpty() ? QStringLiteral("unknown write error") : err;
    }));
    updateLogStatus();
}

void XcpPanel::onSaveFinished()
{
    const QString err = m_saveWatcher.result();
    m_saving = false;
    if (err.isEmpty())
        m_log->appendPlainText("[MF4 saved: " + m_savePath + "]");
    else
        m_log->appendPlainText("[MF4 save failed: " + err + " (" + m_savePath
                               + ") - the log is still in memory, press Save to try another location]");
    updateLogButtons(m_client->isConnected());
    updateLogStatus();
}

XcpPanel::~XcpPanel()
{
    // Closing during a save: let the file finish rather than leave a truncated one.
    if (m_saveWatcher.isRunning())
        m_saveWatcher.waitForFinished();
}

void XcpPanel::updateLogButtons(bool connected)
{
    m_logStartBtn->setEnabled(connected && !m_logging && !m_saving);
    m_logStopBtn->setEnabled(connected && m_logging);
    m_logSaveBtn->setEnabled(!m_logging && !m_saving && m_mf4.count() > 0);
}

// Counters since logging started (or since the connect when not logging).
QString XcpPanel::gapSummary() const
{
    if (m_navTickIdx < 0)
        return QStringLiteral("no NavTickMs in this A2L, lost samples not detected");
    return QString("gaps %1 (%2 samples missing), duplicates %3")
        .arg(m_gapDet.gaps()).arg(m_gapDet.missing()).arg(m_gapDet.dups());
}

// Feeds the gap detector with this sample's NavTickMs (every DAQ sample, logging or not).
void XcpPanel::trackDaqTick(quint32 tick, qint64 nowMs)
{
    const DaqGapDetector::Result r = m_gapDet.feed(tick);
    switch (r.kind) {
    case DaqGapDetector::Kind::Gap:
        ++m_gapPendGaps;
        m_gapPendMissing += r.missing;
        m_gapLastStep = r.step;
        break;
    case DaqGapDetector::Kind::Duplicate:
        ++m_gapPendDups;
        break;
    case DaqGapDetector::Kind::Restart:
        m_log->appendPlainText("[DAQ: NavTickMs went backwards - board restarted?]");
        break;
    case DaqGapDetector::Kind::None:
        break;
    }
    flushGapLog(nowMs, false);
}

// One line per 2 s at most, however many samples were lost in between.
void XcpPanel::flushGapLog(qint64 nowMs, bool force)
{
    if (m_gapPendGaps == 0 && m_gapPendDups == 0)
        return;
    if (!force && !daqDue(m_gapLogMs, nowMs, 2000))
        return;
    m_log->appendPlainText(QString("[DAQ: %1 gap(s), %2 sample(s) missing, %3 duplicate(s) (last step %4 ms, nominal %5 ms) - UDP loss or the GUI was stalled]")
                               .arg(m_gapPendGaps).arg(m_gapPendMissing).arg(m_gapPendDups)
                               .arg(m_gapLastStep).arg(m_gapDet.nominal()));
    m_gapPendGaps = m_gapPendMissing = m_gapPendDups = 0;
    m_gapLogMs = nowMs;
}

void XcpPanel::updateLogStatus()
{
    if (m_logging) {
        const double secs = double(m_timeBase.elapsed() - m_logStartMs) / 1000.0;
        m_logStatus->setText(QString("Recording: %1 samples (%2 s) - %3")
                                 .arg(m_mf4.count())
                                 .arg(secs, 0, 'f', 1)
                                 .arg(gapSummary()));
    } else if (m_saving) {
        m_logStatus->setText(QString("Saving %1 samples ...").arg(m_mf4.count()));
    } else if (m_mf4.count() > 0) {
        m_logStatus->setText(QString("Log ready to save: %1 samples")
                                 .arg(m_mf4.count()));
    } else {
        m_logStatus->setText("No log");
    }
}

// Decodes EVERY diagnostic word this sample's blocks cover (diagStatus out
// of Xcp_Data, NavDiag out of Xcp_Fusion, and any future word wherever the
// A2L puts it -- decodeFrom finds the right block by address, the same way
// every other per-sample decode in this file already works) and updates
// each word's own section, then the summary/lamp combined across all of
// them. A word whose block has not arrived yet this sample (decodeFrom
// returns false -- e.g. the very first sample) keeps its last known state,
// same "keep last state" rule decodeIfFinite-style callers use elsewhere.
void XcpPanel::updateDiagTable(const XcpClient::Measurements &m)
{
    for (DiagWordUi &ui : m_diagWords) {
        double v = 0.0;
        if (!A2lModel::decodeFrom(m.blockBase, m.blockRaw, ui.group.wordMeas, &v))
            continue;                              // block not covered yet; keep last state
        const quint32 status = quint32(v);

        if (ui.haveValue && status == ui.lastValue)
            continue;                              // nothing changed for this word

        if (ui.wordLbl)
            ui.wordLbl->setText(ui.group.label + ": 0x"
                                 + QString("%1").arg(status, 8, 16, QChar('0')).toUpper());

        for (int i = 0; i < ui.group.rows.size(); ++i) {
            const int  bit    = ui.group.rows[i].bit;
            const bool active = ((status >> bit) & 1u) != 0u;
            QTableWidgetItem *item = ui.table ? ui.table->item(i, 2) : nullptr;
            if (!item)
                continue;
            item->setText(active ? "ERROR" : "OK");
            item->setForeground(active ? QBrush(Qt::red) : QBrush(Qt::darkGreen));

            // log newly appearing problems with their plain-text meaning,
            // tagged with the word so two words never look like the same bit
            const bool wasActive = ui.haveValue && (((ui.lastValue >> bit) & 1u) != 0u);
            if (active && !wasActive)
                m_log->appendPlainText("[Diagnostic (" + ui.group.label + "): " + ui.group.rows[i].text + "]");
            else if (!active && wasActive)
                m_log->appendPlainText("[Diagnostic cleared (" + ui.group.label + "): " + ui.group.rows[i].text + "]");
        }

        ui.lastValue = status;
        ui.haveValue = true;
    }

    // Combined across every word: OK only once every word that has ever
    // reported is 0; a stale "not seen yet" word does not count either way.
    bool anyKnown = false, anyActive = false;
    for (const DiagWordUi &ui : m_diagWords) {
        if (!ui.haveValue)
            continue;
        anyKnown = true;
        if (ui.lastValue != 0)
            anyActive = true;
    }

    if (!anyKnown) {
        m_diagSummary->setText("Not connected");
        m_diagSummary->setStyleSheet(QString());
    } else if (anyActive) {
        m_diagSummary->setText("ERROR detected");
        m_diagSummary->setStyleSheet("color: red;");
    } else {
        m_diagSummary->setText("Board OK");
        m_diagSummary->setStyleSheet("color: green;");
    }

    updateDiagLamp();
}

// Error lamp in the Diagnostics tab plus the matching sub-tab icon:
// green = connected and no error bit set in any word, red = at least one
// error in any word, gray = not connected (no word decoded yet).
void XcpPanel::updateDiagLamp()
{
    QColor color = LampColor::Gray;
    bool anyKnown = false, anyActive = false;
    for (const DiagWordUi &ui : m_diagWords) {
        if (!ui.haveValue)
            continue;
        anyKnown = true;
        if (ui.lastValue != 0)
            anyActive = true;
    }
    if (anyKnown)
        color = anyActive ? LampColor::Red : LampColor::Green;

    m_diagLamp->setPixmap(lampPixmap(color, 18));
    // Look the tab up rather than hardcoding its position: inserting the
    // Sensors tab shifted Diagnostics and the lamp went onto the wrong tab.
    if (m_diagTabIndex >= 0)
        m_subTabs->setTabIcon(m_diagTabIndex, lampIcon(color));
}

void XcpPanel::readCalibration()
{
    if (m_chars.isEmpty())
        return;

    // One read per chunk of every 0x100 block (see calReadChunks): the SHORT_UPLOAD
    // payload cap is 63 bytes and the Xcp_Cal block is 148 bytes (FusionCal 100).
    // A char never straddles a chunk (4-aligned, 60 B).
    for (const CtrlWindow &w : calReadChunks(m_chars, 60))
        m_client->readMemory(w.lo, quint8(w.len));
}

// ---- NVM command handshake -------------------------------------------
// Write SAVE/DFLT into the command word, then poll it until the firmware
// clears it (executed) or the retries run out.

void XcpPanel::saveNvmToFlash()
{
    sendNvmCommand(NVM_CMD_SAVE, "SAVE");
}

void XcpPanel::loadNvmDefaults()
{
    sendNvmCommand(NVM_CMD_DFLT, "DFLT");
}

void XcpPanel::sendNvmCommand(quint32 cmd, const QString &name)
{
    if (!m_nvmCmdName.isEmpty())
        return;                     // one command at a time

    m_nvmCmdName = name;
    m_nvmRetries = NVM_MAX_RETRIES;
    setNvmBusy(true);

    QByteArray word(4, '\0');
    qToLittleEndian<quint32>(cmd, word.data());
    m_client->writeMemory(NVM_CMD_ADDR, word);
    m_nvmStatus->setText(name + " running...");
    m_log->appendPlainText("[NVM: " + name + " sent]");
}

void XcpPanel::pollNvmCommand()
{
    m_client->readMemory(NVM_CMD_ADDR, 4);
}

void XcpPanel::setNvmBusy(bool busy)
{
    const bool enable = m_client->isConnected() && !busy;
    m_nvmSaveBtn->setEnabled(enable);
    m_nvmDfltBtn->setEnabled(enable);
}

void XcpPanel::readNvmParams()
{
    if (m_nvmChars.isEmpty())
        return;

    // Same idea as readCalibration(): the span comes from the A2L addresses,
    // not from a hardcoded parameter count, so a new NvmXxx CHARACTERISTIC
    // widens the fetch on its own.
    quint32 lo = 0xFFFFFFFFu;
    quint32 hi = 0;
    for (const A2lChar &c : m_nvmChars) {
        lo = qMin(lo, c.addr);
        hi = qMax(hi, c.addr + quint32(a2lTypeSize(c.type)));
    }
    quint32 span = hi - lo;
    if (span > 63u)
        span = 63u;             // SHORT_UPLOAD payload cap
    m_client->readMemory(lo, quint8(span));
}

void XcpPanel::writeNvmRow(int row)
{
    if (row < 0 || row >= m_nvmChars.size())
        return;

    const A2lChar &c = m_nvmChars[row];
    bool ok = false;
    const QByteArray bytes = encodeCharValue(c, m_nvmTable->item(row, 3)->text(), &ok);
    if (!ok) {
        m_log->appendPlainText(QString("[Invalid value for %1 - aborted]").arg(c.name));
        return;
    }

    m_client->writeMemory(c.addr, bytes);
}

void XcpPanel::onMemoryRead(quint32 address, const QByteArray &data)
{
    if (address == NVM_CMD_ADDR && data.size() >= 4 && !m_nvmCmdName.isEmpty()) {
        const quint32 word = qFromLittleEndian<quint32>(data.constData());
        if (word == 0) {
            m_log->appendPlainText("[NVM: " + m_nvmCmdName
                                   + " executed - status: see diagnostic bit 12]");
            m_nvmStatus->setText(m_nvmCmdName + " executed");
            m_nvmCmdName.clear();
            setNvmBusy(false);
            readNvmParams();    // DFLT changes values; after SAVE a no-op refresh
        } else if (--m_nvmRetries > 0) {
            QTimer::singleShot(NVM_POLL_MS, this, &XcpPanel::pollNvmCommand);
        } else {
            m_log->appendPlainText("[NVM: " + m_nvmCmdName
                                   + " not acknowledged - firmware < v1.6.0?]");
            m_nvmStatus->setText(m_nvmCmdName + " not acknowledged");
            m_nvmCmdName.clear();
            setNvmBusy(false);
        }
        return;
    }

    if (address >= XCP_NVM_ADDR && address < XCP_NVM_ADDR + XCP_NVM_SIZE) {
        populateNvmFromRead(address, data);
        return;
    }

    captureTuningRead(address, data);
    if (m_logTunSentMs >= 0 && address == m_logTunLo && quint32(data.size()) == m_logTunLen) {
        // Reply to the logging poll: it feeds the log only. Refreshing the
        // Calibration cells here would overwrite a value the user is typing
        // before the Write button sends it.
        m_logTunSentMs = -1;
        return;
    }
    if (handleCtrlRead(address, data))
        return;
    if (handleMotorRead(address, data))
        return;

    // A2L characteristic block read-back: fill any row whose value lies
    // inside the returned window (cal floats and GPIO bytes alike).
    populateCharsFromRead(address, data);
}

// Populate value cells for every characteristic contained in [base, base+len).
// Returns true if at least one cell was updated.
bool XcpPanel::populateCharsFromRead(quint32 base, const QByteArray &data, bool quiet)
{
    bool any = false;
    for (int i = 0; i < m_chars.size(); ++i) {
        const A2lChar &c = m_chars[i];
        if (c.addr < base)
            continue;
        const int off = int(c.addr - base);
        if (off + a2lTypeSize(c.type) > data.size())
            continue;
        const uchar *p = reinterpret_cast<const uchar *>(data.constData()) + off;
        if (m_calTable->item(i, 3))
            m_calTable->item(i, 3)->setText(formatCharValue(c, p));
        any = true;
    }
    if (any && !quiet)
        m_log->appendPlainText("[Calibration/GPIO values read]");
    return any;
}

// Same idea as populateCharsFromRead(), for the DFLASH tab's A2L-driven rows.
bool XcpPanel::populateNvmFromRead(quint32 base, const QByteArray &data)
{
    bool any = false;
    for (int i = 0; i < m_nvmChars.size(); ++i) {
        const A2lChar &c = m_nvmChars[i];
        if (c.addr < base)
            continue;
        const int off = int(c.addr - base);
        if (off + a2lTypeSize(c.type) > data.size())
            continue;
        const uchar *p = reinterpret_cast<const uchar *>(data.constData()) + off;
        if (m_nvmTable->item(i, 3))
            m_nvmTable->item(i, 3)->setText(formatNvmValue(c, p));
        any = true;
    }
    if (any)
        m_log->appendPlainText("[NVM parameters read]");
    return any;
}

void XcpPanel::writeCalRow(int row)
{
    if (row < 0 || row >= m_chars.size())
        return;

    const A2lChar &c = m_chars[row];
    bool ok = false;
    const QByteArray bytes = encodeCharValue(c, m_calTable->item(row, 3)->text(), &ok);
    if (!ok) {
        m_log->appendPlainText(QString("[Invalid value for %1 - aborted]").arg(c.name));
        return;
    }

    if (motorIsCeilingChar(c.name) && !motorCeilingValid(quint32(m_calTable->item(row, 3)->text().toUInt()))) {
        m_log->appendPlainText(QString("[%1 must be 48..2047 - aborted]").arg(c.name));
        return;
    }

    m_client->writeMemory(c.addr, bytes);
}

// Shared by armMotors()/disarmMotors(): resolve the CHARACTERISTIC by name
// against the loaded A2L (never a hardcoded address) and write it exactly
// like a Calibration tab row. onMemoryWritten()/onError() then take over
// logging and the confirming read-back, same as any other characteristic
// write.
bool XcpPanel::writeCharByName(const QString &name, quint32 value, XcpClient::WriteMode mode)
{
    for (const A2lChar &c : m_chars) {
        if (c.name != name)
            continue;
        bool ok = false;
        const QByteArray bytes = encodeCharValue(c, QString::number(value), &ok);
        if (!ok) {
            m_log->appendPlainText(QString("[Invalid value for %1 - aborted]").arg(name));
            return false;
        }
        const bool sent = m_client->writeMemory(c.addr, bytes, mode);
        if (sent && motorIsMotorChar(name))
            ++m_motorWriteSeq;      // reads issued before this are stale w.r.t. it
        return sent;
    }
    m_log->appendPlainText(QString("[%1 not in loaded A2L - write aborted]").arg(name));
    return false;
}

// "Motors" tab entry point: a CAL_motor* write requested by MotorView. Goes
// through writeCharByName() (A2L lookup by name, XCP log) but is re-checked
// here so no path can write while disconnected or put a DShot command
// (1..47) into a manual setpoint, whatever the view does.
void XcpPanel::writeMotorChar(const QString &name, quint32 value)
{
    if (!name.startsWith(QLatin1String("CAL_motor"))) {
        m_log->appendPlainText(QString("[Motors: refused write to %1]").arg(name));
        return;
    }
    if (!m_client->isConnected()) {
        m_log->appendPlainText(QString("[Motors: not connected - write of %1 skipped]").arg(name));
        return;
    }
    if (name.startsWith(QLatin1String("CAL_motorManualSp_"))) {
        // The gate must use the unit the firmware will read: rpm in speed mode
        // (confirmed read-back of CAL_motorSpMode), DShot otherwise.
        const bool speed = m_motorView && m_motorView->speedMode();
        if (!motorSetpointWritable(value, speed)) {
            m_log->appendPlainText(speed
                ? QString("[Motors: refused %1 = %2 (speed mode: 0..%3 rpm)]").arg(name).arg(value).arg(kMotorRpmMax)
                : QString("[Motors: refused %1 = %2 (DShot 1..47 are commands)]").arg(name).arg(value));
            return;
        }
    }
    if (motorIsCeilingChar(name) && !motorCeilingValid(value)) {
        m_log->appendPlainText(QString("[Motors: refused %1 = %2 (ceiling must be 48..2047)]").arg(name).arg(value));
        return;
    }
    // A setpoint still waiting in the queue is replaced, not followed by
    // another write: a slider drag can never build a backlog.
    writeCharByName(name, value,
                    name.startsWith(QLatin1String("CAL_motorManualSp_"))
                        ? XcpClient::WriteMode::Coalesce : XcpClient::WriteMode::Normal);
}

// "Attitude" tab entry point: a CAL_ctrl* write requested by CtrlView. Resolved
// by name against the A2L, encoded by the A2L type (float32 setpoints / thrust,
// uint32 mode). Shadow (CAL_ctrlMode = 0) is the way out, so it first drops every
// queued CAL_ctrl* write and then goes to the head of the queue.
void XcpPanel::writeCtrlChar(const QString &name, double value)
{
    if (!ctrlIsChar(name)) {
        m_log->appendPlainText(QString("[Ctrl: refused write to %1]").arg(name));
        return;
    }
    if (!m_client->isConnected()) {
        m_log->appendPlainText(QString("[Ctrl: not connected - write of %1 skipped]").arg(name));
        return;
    }
    if (!std::isfinite(value)) {
        m_log->appendPlainText(QString("[Ctrl: refused %1 = non-finite value]").arg(name));
        return;
    }
    for (const A2lChar &c : m_chars) {
        if (c.name != name)
            continue;
        bool ok = false;
        const QString text = (c.type == A2lType::Float32) ? QString::number(value, 'g', 9)
                                                          : QString::number(qint64(std::llround(value)));
        const QByteArray bytes = encodeCharValue(c, text, &ok);
        if (!ok) {
            m_log->appendPlainText(QString("[Invalid value for %1 - aborted]").arg(name));
            return;
        }
        const bool shadow = name == QLatin1String("CAL_ctrlMode") && value == 0.0;
        if (shadow) {
            QSet<quint32> addrs;
            for (const A2lChar &x : m_chars)
                if (ctrlIsChar(x.name))
                    addrs.insert(x.addr);
            m_client->purgeWrites(addrs);
        }
        const bool sent = m_client->writeMemory(c.addr, bytes,
                                                shadow ? XcpClient::WriteMode::Priority : XcpClient::WriteMode::Normal);
        if (sent)
            ++m_ctrlWriteSeq;       // reads issued before this are stale w.r.t. it
        else
            m_log->appendPlainText(QString("[Ctrl: write of %1 not sent]").arg(name));
        return;
    }
    m_log->appendPlainText(QString("[%1 not in loaded A2L - write aborted]").arg(name));
}

// Read-back of every CAL_ctrl* word: one SHORT_UPLOAD per window (windows from
// the A2L addresses, see ctrlReadWindows). Tagged with the write sequence like
// the Motors read-back, so a reply to a read that predates a write never
// confirms it.
void XcpPanel::readCtrlBack()
{
    if (!m_client->isConnected() || m_chars.isEmpty())
        return;
    const QVector<CtrlWindow> windows = ctrlReadWindows(m_chars);
    if (windows.isEmpty())
        return;
    if (m_ctrlReadTags.pending() && m_ctrlReadClock.isValid() && m_ctrlReadClock.elapsed() > 3000)
        m_ctrlReadTags.clear();     // replies lost without an error: do not let the tags fill up for good
    if (m_ctrlReadClock.isValid() && m_ctrlReadClock.elapsed() < 120
        && m_ctrlLastReadSeq == m_ctrlWriteSeq && m_ctrlReadTags.pending())
        return;                 // an equivalent read is already on its way
    if (m_ctrlReadTags.size() + windows.size() > MotorReadTags::kMax)
        return;                 // too many unanswered; never evict a tag
    m_ctrlReadClock.restart();
    m_ctrlLastReadSeq = m_ctrlWriteSeq;
    for (const CtrlWindow &w : windows) {
        m_ctrlReadTags.issue(m_ctrlWriteSeq);
        m_client->readMemory(w.lo, quint8(w.len));
    }
}

bool XcpPanel::handleCtrlRead(quint32 address, const QByteArray &data)
{
    const QMap<QString, double> values = ctrlParseRead(m_chars, ctrlReadWindows(m_chars), address, data);
    if (values.isEmpty())
        return false;
    quint32 tag = 0;
    const bool haveTag = m_ctrlReadTags.take(&tag);
    const bool fresh = haveTag && MotorReadTags::isFresh(tag, m_ctrlWriteSeq);
    populateCharsFromRead(address, data, /*quiet=*/true);   // keep the Calibration rows current
    const qint64 now = m_timeBase.elapsed();
    for (auto it = values.constBegin(); it != values.constEnd(); ++it) {
        m_ctrlLast.insert(it.key(), it.value());
        m_ctrlLastMs.insert(it.key(), now);
    }
    emit ctrlCharsRead(values, fresh);
    return true;
}

void XcpPanel::armMotors()
{
    writeCharByName("CAL_motorCmd", 1);
}

// Kill path: EVERY queued CAL_motor* write (ARM, manual, setpoints) is
// dropped, then CAL_motorCmd=0 goes to the head of the XCP queue (behind only
// the request already in flight). A queued ARM can therefore never execute
// after the DISARM. Also used by the footer's DISARM button.
void XcpPanel::disarmMotors()
{
    if (!m_client->isConnected()) {
        m_log->appendPlainText("[Motors] DISARM requested while disconnected - nothing sent");
        return;
    }
    if (m_motorView)
        m_motorView->onDisarmIssued();   // clear pending slider writes + lock, as its own DISARM does
    m_client->purgeWrites(motorWriteAddrs(m_chars, /*setpointsOnly=*/false));
    m_disarmClock.start();
    const bool sent = writeCharByName("CAL_motorCmd", 0, XcpClient::WriteMode::Priority);
    m_disarmPending = sent;
    m_log->appendPlainText(sent ? QString("[Motors] DISARM sent, t=%1 ms").arg(m_timeBase.elapsed())
                                : QString("[Motors] DISARM requested but not sent (CAL_motorCmd unavailable)"));
}

void XcpPanel::stopAllMotors()
{
    if (!m_client->isConnected()) {
        m_log->appendPlainText("[Motors] STOP ALL requested while disconnected - nothing sent");
        return;
    }
    m_client->purgeWrites(motorWriteAddrs(m_chars, /*setpointsOnly=*/true));
    m_log->appendPlainText(QString("[Motors] STOP ALL sent, t=%1 ms").arg(m_timeBase.elapsed()));
    for (const A2lChar &c : m_chars)
        if (motorIsSetpointChar(c.name))
            writeCharByName(c.name, 0, XcpClient::WriteMode::Priority);
}

// While logging: one SHORT_UPLOAD over the logged tuning words (window from the
// A2L), every 100 ms. Replies are decoded in captureTuningRead().
void XcpPanel::pollTuningWords()
{
    if (!m_logging || !m_client->isConnected() || m_logTunChars.isEmpty())
        return;
    quint32 lo = 0xFFFFFFFFu, hi = 0;
    for (const A2lChar &c : m_logTunChars) {
        lo = qMin(lo, c.addr);
        hi = qMax(hi, c.addr + quint32(a2lTypeSize(c.type)));
    }
    // One poll in flight at most (a lost reply is forgotten after 500 ms), so the
    // poll can never build a backlog in front of a user write.
    if (m_logTunSentMs >= 0 && m_timeBase.elapsed() - m_logTunSentMs < 500)
        return;
    // Window split into 56 B chunks (4-aligned, a char never straddles one;
    // 56 != readCalibration()'s 60 so a poll reply is told from a manual read),
    // one chunk per tick -> 10 requests/s in total, each word refreshed at
    // 10 Hz / chunks (5 Hz for the 104 B block).
    const quint32 nChunks = (hi - lo + 55u) / 56u;
    const quint32 a = lo + (m_logTunChunk % nChunks) * 56u;
    m_logTunChunk = (m_logTunChunk + 1) % nChunks;
    m_logTunLo     = a;
    m_logTunSentMs = m_timeBase.elapsed();
    m_client->readMemory(a, quint8(m_logTunLen = qMin(56u, hi - a)));
}

void XcpPanel::captureTuningRead(quint32 address, const QByteArray &data)
{
    for (int i = 0; i < m_logTunChars.size(); ++i) {
        const A2lChar &c = m_logTunChars[i];
        if (c.addr < address || int(c.addr - address) + a2lTypeSize(c.type) > data.size())
            continue;
        const uchar *p = reinterpret_cast<const uchar *>(data.constData()) + (c.addr - address);
        double v = qQNaN();
        switch (c.type) {
        case A2lType::Float32: { float f; memcpy(&f, p, 4); v = double(f); break; }
        case A2lType::Uint32:  v = double(qFromLittleEndian<quint32>(p)); break;
        case A2lType::Sint32:  v = double(qFromLittleEndian<qint32>(p)); break;
        case A2lType::Uint16:  v = double(qFromLittleEndian<quint16>(p)); break;
        case A2lType::Uint8:   v = double(*p); break;
        }
        m_logTunVal[i] = v;
        m_logTunMs[i]  = m_timeBase.elapsed();
    }
}

// One SHORT_UPLOAD over CAL_motorCmd .. CAL_motorManualSp_M4 (window from the
// A2L, see motorproto.h). The reply is parsed in handleMotorRead() and handed
// to the Motors tab by name. A read is only deduplicated against one issued
// AFTER the last CAL_motor* write: a read that predates a write can never
// stand in for the read-back that confirms it.
void XcpPanel::readMotorBack()
{
    if (!m_client->isConnected() || m_chars.isEmpty())
        return;
    const MotorReadPlan plan = motorReadPlan(m_chars);
    if (!plan.ok)
        return;                 // reason is shown in the tab (see loadA2l)
    if (m_motorReadClock.isValid() && m_motorReadClock.elapsed() < 120
        && m_motorLastReadSeq == m_motorWriteSeq && m_motorReadTags.pending())
        return;                 // an equivalent read is already on its way
    if (!m_motorReadTags.issue(m_motorWriteSeq))
        return;                 // too many unanswered; never evict a tag (see MotorReadTags)
    m_motorReadClock.restart();
    m_motorLastReadSeq = m_motorWriteSeq;
    m_client->readMemory(plan.lo, quint8(plan.len));
}

bool XcpPanel::handleMotorRead(quint32 address, const QByteArray &data)
{
    const MotorReadPlan plan = motorReadPlan(m_chars);
    const QMap<QString, quint32> values = motorParseRead(m_chars, plan, address, data);
    if (values.isEmpty())
        return false;
    quint32 tag = 0;
    const bool haveTag = m_motorReadTags.take(&tag);
    const bool fresh = haveTag && MotorReadTags::isFresh(tag, m_motorWriteSeq);
    populateCharsFromRead(address, data, /*quiet=*/true);   // keep the Calibration rows current
    m_motorLast.insert(values);                              // latest firmware-held CAL_motor* words, for the log
    emit motorCharsRead(values, fresh);
    return true;
}

void XcpPanel::exportCalibration()
{
    const QString path = QFileDialog::getSaveFileName(
        this, "Export parameter set", "calibration.json", "JSON (*.json)");
    if (path.isEmpty())
        return;

    QJsonObject obj;
    for (int i = 0; i < m_chars.size(); ++i) {
        bool  ok = false;
        const double v = m_calTable->item(i, 3)->text().replace(',', '.').toDouble(&ok);
        if (!ok) {
            m_log->appendPlainText(QString("[Export aborted: invalid value for %1]")
                                   .arg(m_chars[i].name));
            return;
        }
        obj.insert(m_chars[i].name, v);
    }

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
        m_log->appendPlainText("[Export failed: " + file.errorString() + "]");
        return;
    }
    file.write(QJsonDocument(obj).toJson(QJsonDocument::Indented));
    m_log->appendPlainText("[Parameter set exported: " + path + "]");
}

void XcpPanel::importCalibration()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "Import parameter set", QString(), "JSON (*.json)");
    if (path.isEmpty())
        return;

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        m_log->appendPlainText("[Import failed: " + file.errorString() + "]");
        return;
    }

    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        m_log->appendPlainText("[Import failed: not a valid JSON object]");
        return;
    }

    const QJsonObject obj = doc.object();
    int applied = 0;
    for (int i = 0; i < m_chars.size(); ++i) {
        const A2lChar &c = m_chars[i];
        if (obj.contains(c.name) && obj.value(c.name).isDouble()) {
            const double d = obj.value(c.name).toDouble();
            const QString s = (c.type == A2lType::Float32)
                                  ? QString::number(d, 'g', 6)
                                  : QString::number(qint64(d));
            m_calTable->item(i, 3)->setText(s);
            ++applied;
        }
    }
    m_log->appendPlainText(QString("[Parameter set imported: %1 of %2 values - "
                                   "write them individually to apply]")
                           .arg(applied).arg(m_chars.size()));
}

void XcpPanel::onMemoryWritten(quint32 address)
{
    if (address == NVM_CMD_ADDR) {
        // command word landed on the board; give the 100 ms task one cycle
        QTimer::singleShot(NVM_POLL_MS, this, &XcpPanel::pollNvmCommand);
        return;
    }

    for (const A2lChar &c : m_nvmChars) {
        if (address == c.addr) {
            m_log->appendPlainText(QString("[%1 written - remember \"Save to DFLASH\"]")
                                   .arg(c.name));
            readNvmParams();     // read back for confirmation
            return;
        }
    }

    for (const A2lChar &c : m_chars) {
        if (address == c.addr) {
            if (c.name.startsWith(QLatin1String("CAL_motorManualSp_"))) {
                // Setpoint stream: no per-write log, no full readCalibration();
                // one read-back of the motor words once the burst has settled.
                m_motorSpReadTimer->start();
                return;
            }
            if (ctrlIsChar(c.name)) {
                // One read-back after the burst (roll / pitch / yaw go out as three writes).
                m_log->appendPlainText(QString("[%1 written]").arg(c.name));
                if (m_ctrlReadTimer)
                    m_ctrlReadTimer->start();
                return;
            }
            m_log->appendPlainText(QString("[%1 written]").arg(c.name));
            if (c.name.startsWith(QLatin1String("CAL_motor")))
                readMotorBack();    // cmd / manual: cheap, targeted read-back
            else
                readCalibration();  // read back for confirmation
            return;
        }
    }
}

void XcpPanel::onError(const QString &message)
{
    // While retrying, every failed attempt reports the same timeout - say it
    // once per burst instead of once every two seconds.
    if (!m_client->isConnected() && m_autoConnect) {
        if (m_retryErrLogged)
            return;
        m_retryErrLogged = true;
    }
    m_log->appendPlainText("[Error: " + message + "]");
}

void XcpPanel::pollTick()
{
    flushGapLog(m_timeBase.elapsed(), false);   // a pending gap line is never held back for long
    if (m_client->daqActive()) {
        // DAQ streams by itself; the timer only watches for silence
        if (m_lastDaqMs > 0 && m_timeBase.elapsed() - m_lastDaqMs > 1500) {
            m_log->appendPlainText("[DAQ stream lost]");
            m_client->disconnectFromSlave();
        }
        return;
    }
    m_client->pollMeasurements(measurementBlocks());
}

// Bytes of Xcp_Data the loaded A2L describes. Without an A2L, fall back to the
// leading block that is fixed by the protocol itself -- magic, version, uptime,
// rails, diagnostics and barometer, all anchored at offset 0 -- so the Live tab
// and the footer still show something. The sub-blocks past it are located by
// name (see loadA2l), so reading further would only fetch bytes nothing can
// decode; the old 180-byte floor was the block length of a firmware two
// peripherals ago.
constexpr int XCP_BASE_BLOCK = 52;

int XcpPanel::measurementBlockSize() const
{
    const int fromA2l = A2lModel::blockExtent(m_meas, XCP_DATA_ADDR);
    return qMax(fromA2l, XCP_BASE_BLOCK);
}

// Every measurement block to fetch, derived from the A2L.
//
// Was a single hardcoded base until 2026-08-26, which is why every signal in
// Xcp_Fusion (0x70030500) was invisible: parsed, listed in the picker, and
// never fetched. Deriving the set means a new firmware block shows up without
// a GUI change.
QVector<XcpClient::Block> XcpPanel::measurementBlocks() const
{
    QVector<XcpClient::Block> blocks;

    for (const A2lModel::BlockRange &r : A2lModel::blockRanges(m_meas))
        blocks.append(XcpClient::Block{r.base, r.size});

    if (blocks.isEmpty()) {
        // No A2L loaded: fall back to the leading block the protocol itself
        // fixes, so the Live tab and the footer still show something.
        blocks.append(XcpClient::Block{XCP_DATA_ADDR, XCP_BASE_BLOCK});
    } else if (blocks[0].base == XCP_DATA_ADDR) {
        blocks[0].size = qMax(blocks[0].size, XCP_BASE_BLOCK);
    }

    return blocks;
}

void XcpPanel::setConnectedState(bool connected)
{
    if (m_attitudeView)
        m_attitudeView->setConnected(connected);
    if (m_positionView)
        m_positionView->setConnected(connected);
    if (m_motorView)
        m_motorView->setConnected(connected);
    if (m_ctrlView)
        m_ctrlView->setConnected(connected);
    if (m_ctrlPollTimer) {
        if (connected)
            m_ctrlPollTimer->start();
        else
            m_ctrlPollTimer->stop();
    }
    m_ctrlLast.clear();
    m_ctrlLastMs.clear();
    if (!connected) {
        m_disarmPending = false;
        m_motorReadTags.clear();   // nothing in flight survives a disconnect
        m_ctrlReadTags.clear();
    }

    m_connectBtn->setText(connected ? "Disconnect" : "Connect");
    m_hostEdit->setEnabled(!connected);
    m_portBox->setEnabled(!connected);
    m_calReadBtn->setEnabled(connected);
    for (QPushButton *btn : m_calRowBtns)
        btn->setEnabled(connected);
    m_nvmReadBtn->setEnabled(connected);
    m_nvmSaveBtn->setEnabled(connected);
    m_nvmDfltBtn->setEnabled(connected);
    for (QPushButton *btn : m_nvmRowBtns)
        btn->setEnabled(connected);
    if (!connected) {
        m_nvmCmdName.clear();   // abandon a pending NVM handshake
        m_nvmStatus->setText("-");
    }

    if (!connected && m_logging)
        stopLogging();
    updateLogButtons(connected);

    if (!connected) {
        m_versionLbl->setText("-");
        m_uptimeLbl->setText("-");
        m_tempLbl->setText("-");
        m_dtscLbl->setText("-");
        m_vddLbl->setText("-");
        m_vddp3Lbl->setText("-");
        m_vextLbl->setText("-");
        m_baroPressLbl->setText("-");
        m_baroTempLbl->setText("-");
        m_baroAltLbl->setText("-");
        m_imuAccelLbl->setText("-");
        m_imuGyroLbl->setText("-");
        m_imuTempLbl->setText("-");
        m_identLbl->setText("-");
        m_diagSummary->setText("Not connected");
        m_diagSummary->setStyleSheet("");
        for (DiagWordUi &ui : m_diagWords) {
            ui.haveValue = false;
            if (ui.wordLbl)
                ui.wordLbl->setText(ui.group.label + ": -");
            for (int i = 0; i < ui.group.rows.size() && ui.table; ++i) {
                QTableWidgetItem *item = ui.table->item(i, 2);
                if (!item)
                    continue;
                item->setText("-");
                item->setForeground(QBrush());
            }
        }
        updateDiagLamp();
    }

    emit connectionChanged(connected);
}

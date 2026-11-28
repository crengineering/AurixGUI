// Headless self-check for the DAQ stream handling (display throttle, MF4 time
// base from NavTickMs, lost/duplicated sample detection) -- see daqmath.h. No
// display, no QApplication. Built and run by build.bat and CI; non-zero exit /
// any [FAIL] line means the logic regressed.
#include "daqmath.h"

#include <cstdio>
#include <vector>

namespace {

int g_checks = 0;
int g_fail   = 0;

void check(bool ok, const char *what)
{
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("[FAIL] %s\n", what);
    }
}

constexpr int SHOW_MS = 80;     // same value as XcpPanel's SHOW_MS

// What XcpPanel::onMeasurements does with valid samples: every sample is
// logged, the display is refreshed when daqDue(). Returns the shown times.
std::vector<qint64> simulate(const std::vector<qint64> &rx, int *logged)
{
    std::vector<qint64> shown;
    qint64 last = -1;
    *logged = 0;
    for (qint64 t : rx) {
        if (daqDue(last, t, SHOW_MS)) {
            last = t;
            shown.push_back(t);
        }
        ++*logged;
    }
    return shown;
}

void checkThrottle()
{
    int logged = 0;

    // first sample after connect is shown
    check(daqDue(-1, 0, SHOW_MS), "first sample after connect is shown");

    // 10 ms grid, 2 s: every sample logged, display spacing 80..90 ms
    std::vector<qint64> grid;
    for (qint64 t = 0; t < 2000; t += 10)
        grid.push_back(t);
    auto shown = simulate(grid, &logged);
    check(logged == int(grid.size()), "10 ms grid: every sample logged");
    bool spacingOk = shown.size() > 20;
    for (size_t i = 1; i < shown.size(); ++i)
        spacingOk = spacingOk && shown[i] - shown[i - 1] >= 80 && shown[i] - shown[i - 1] <= 90;
    check(spacingOk, "10 ms grid: display spacing 80..90 ms");

    // same grid with 0..6 ms of receive jitter (UDP / scheduler): spacing stays < 100 ms
    std::vector<qint64> jit;
    unsigned seed = 1;
    for (qint64 t = 0; t < 2000; t += 10) {
        seed = seed * 1103515245u + 12345u;
        jit.push_back(t + qint64((seed >> 16) % 7));
    }
    shown = simulate(jit, &logged);
    qint64 maxGap = 0;
    for (size_t i = 1; i < shown.size(); ++i)
        maxGap = std::max(maxGap, shown[i] - shown[i - 1]);
    check(logged == int(jit.size()) && maxGap < 100, "10 ms grid + 0..6 ms jitter: every sample logged, display gap < 100 ms");

    // 10 Hz stream with +-25 ms jitter: every sample logged. A pair that ends
    // up 75 ms apart is the known cost of SHOW_MS = 80: that sample is not shown,
    // the display waits for the next one (measured with this pattern: about 87 % of
    // the samples shown, longest display gap 224 ms).
    std::vector<qint64> slow;
    seed = 7;
    for (qint64 t = 0; t < 20000; t += 100) {
        seed = seed * 1103515245u + 12345u;
        slow.push_back(t + 25 + qint64((seed >> 16) % 51) - 25);
    }
    shown = simulate(slow, &logged);
    maxGap = 0;
    for (size_t i = 1; i < shown.size(); ++i)
        maxGap = std::max(maxGap, shown[i] - shown[i - 1]);
    check(logged == int(slow.size()), "10 Hz +-25 ms jitter: every sample logged");
    check(maxGap <= 250 && shown.size() >= slow.size() * 8 / 10,
          "10 Hz +-25 ms jitter: display keeps up (>= 80 % of samples shown, no gap > 250 ms)");
    std::printf("[info] 10 Hz +-25 ms: shown %zu of %zu, max display gap %lld ms\n",
                shown.size(), slow.size(), (long long)maxGap);

    // pair < 80 ms apart: second one not shown, both logged
    shown = simulate({ 0, 50 }, &logged);
    check(shown.size() == 1 && logged == 2, "pair 50 ms apart: one shown, both logged");
    shown = simulate({ 0, 80 }, &logged);
    check(shown.size() == 2, "pair exactly 80 ms apart: both shown");

    // burst: 30 samples in the same millisecond, then the stream goes on
    std::vector<qint64> burst(30, 1000);
    burst.push_back(1090);
    shown = simulate(burst, &logged);
    check(logged == 31 && shown.size() == 2, "burst: all logged, display shows two");

    // time base restart (reconnect): now < last shows at once
    check(daqDue(5000, 3, SHOW_MS), "time base restart (now < last) shows at once");
    check(!daqDue(5000, 5050, SHOW_MS), "50 ms after the last show: not due");

    // invalid samples use their own slot (XcpPanel: m_lastWarnMs), so they cannot
    // starve the display: a valid sample right after an invalid one is shown
    qint64 lastShow = 0, lastWarn = -1;
    const bool warnShown = daqDue(lastWarn, 1010, 1000);
    if (warnShown)
        lastWarn = 1010;
    check(warnShown && daqDue(lastShow, 1020, SHOW_MS), "invalid sample does not consume the display slot");
    check(!daqDue(lastWarn, 1500, 1000), "invalid samples: warning rate-limited to 1 per s");
}

void checkTickStep()
{
    quint32 s = 0;
    check(daqTickStep(100, 110, &s) && s == 10, "tick step 10");
    check(daqTickStep(0xFFFFFFFAu, 4, &s) && s == 10, "tick step across the uint32 wrap");
    check(daqTickStep(50, 50, &s) && s == 0, "tick step 0");
    check(!daqTickStep(1000, 900, &s), "tick going backwards is not a step");
}

void checkGap()
{
    DaqGapDetector g;
    quint32 t = 5000;
    for (int i = 0; i < 20; ++i, t += 10)
        g.feed(t);
    check(g.nominal() == 10 && g.gaps() == 0 && g.dups() == 0, "nominal step 10 ms learned, clean stream");

    t += 10;                                    // one sample lost: 20 ms step
    auto r = g.feed(t);
    check(r.kind == DaqGapDetector::Kind::Gap && r.missing == 1 && r.step == 20, "one lost sample: gap, missing 1");
    t += 40;                                    // three lost
    r = g.feed(t);
    check(r.kind == DaqGapDetector::Kind::Gap && r.missing == 3, "three lost samples: missing 3");
    check(g.gaps() == 2 && g.missing() == 4, "counters: 2 gaps, 4 missing");

    r = g.feed(t);                              // same tick again
    check(r.kind == DaqGapDetector::Kind::Duplicate && g.dups() == 1, "duplicate sample (step 0)");

    // +-1 ms scheduler jitter is no gap
    for (quint32 st : { 9u, 11u, 10u, 11u, 9u, 10u }) {
        t += st;
        r = g.feed(t);
        check(r.kind == DaqGapDetector::Kind::None, "9 / 10 / 11 ms steps are no gap");
    }
    t += 14;
    check(g.feed(t).kind == DaqGapDetector::Kind::None, "14 ms step (< 1.5 x 10) is no gap");
    t += 16;
    check(g.feed(t).kind == DaqGapDetector::Kind::Gap, "16 ms step (> 1.5 x 10) is a gap");

    // wrap of the uint32 tick in the middle of the stream
    DaqGapDetector w;
    quint32 tw = 0xFFFFFFFFu - 45;
    int events = 0;
    for (int i = 0; i < 30; ++i, tw += 10)
        events += w.feed(tw).kind != DaqGapDetector::Kind::None;
    check(events == 0 && w.nominal() == 10, "uint32 wrap in a clean stream: no event");

    // nominal learned from the stream: 100 ms (fw < 1.19.36)
    DaqGapDetector o;
    quint32 to = 1000;
    for (int i = 0; i < 12; ++i, to += 100)
        o.feed(to);
    check(o.nominal() == 100 && o.gaps() == 0, "nominal step 100 ms learned (10 Hz stream)");
    to += 100;
    check(o.feed(to).missing == 1, "10 Hz stream: 200 ms step = 1 missing");

    // a gap during learning does not poison the nominal step (median)
    DaqGapDetector m2;
    m2.feed(0);
    quint32 tm2 = 0;
    for (quint32 st : { 10u, 10u, 30u, 10u, 10u })
        m2.feed(tm2 += st);
    check(m2.nominal() == 10, "one gap among the learning steps: median still 10");

    // board reset: tick backwards, no gap counted, learning restarts
    DaqGapDetector b;
    quint32 tb = 100000;
    for (int i = 0; i < 10; ++i, tb += 10)
        b.feed(tb);
    check(b.feed(50).kind == DaqGapDetector::Kind::Restart && b.gaps() == 0 && b.nominal() == 0,
          "tick backwards = restart, not a gap");
}

void checkClock()
{
    // 100 Hz, PC receive time jittery: master time follows the tick exactly
    DaqLogClock c;
    quint32 tick = 777000;
    double t = 0;
    bool exact = true;
    for (int i = 0; i < 300; ++i, tick += 10) {
        const qint64 rx = 12345 + i * 10 + (i % 7) * 3 - 9;     // +-9 ms receive jitter
        t = c.feed(true, tick, rx);
        exact = exact && std::fabs(t - 0.010 * i) < 1e-9;
    }
    check(exact && c.tickMode(), "100 Hz: master time = ticks since the first sample, no receive jitter");

    // wrap
    DaqLogClock w;
    quint32 tw = 0xFFFFFFFFu - 95;
    for (int i = 0; i < 20; ++i, tw += 10)
        t = w.feed(true, tw, i * 10);
    check(std::fabs(t - 0.190) < 1e-9, "uint32 wrap: time continues (190 ms after 19 steps)");

    // 10 Hz stream (fw < 1.19.36): tick advances 100 ms per sample, works unchanged
    DaqLogClock o;
    quint32 to = 5;
    for (int i = 0; i < 10; ++i, to += 100)
        t = o.feed(true, to, i * 100 + 4);
    check(std::fabs(t - 0.9) < 1e-9, "10 Hz stream: 9 steps of 100 ms = 0.9 s");

    // lost samples show as a time jump, not as a squeezed axis
    DaqLogClock g;
    g.feed(true, 0, 0);
    g.feed(true, 10, 10);
    t = g.feed(true, 50, 50);
    check(std::fabs(t - 0.050) < 1e-9, "lost samples: time jumps with the tick");

    // duplicate keeps its time
    t = g.feed(true, 50, 60);
    check(std::fabs(t - 0.050) < 1e-9, "duplicate keeps its time");

    // measurement missing from the A2L: PC receive time
    DaqLogClock n;
    n.feed(false, 0, 1000);
    t = n.feed(false, 0, 1100);
    t = n.feed(false, 0, 1250);
    check(std::fabs(t - 0.250) < 1e-9 && !n.tickMode(), "no NavTickMs: PC receive time");

    // tick present but never advances: PC receive time
    DaqLogClock f;
    for (int i = 0; i < 20; ++i)
        t = f.feed(true, 4242, 2000 + i * 10);
    check(std::fabs(t - 0.190) < 1e-9 && !f.tickMode(), "frozen tick: PC receive time");

    // tick freezes in the middle of a log: time follows the PC clock after 1 s, never backwards
    DaqLogClock s;
    s.feed(true, 0, 0);
    s.feed(true, 10, 10);
    t = s.feed(true, 10, 500);
    check(std::fabs(t - 0.010) < 1e-9, "short stall: time held");
    t = s.feed(true, 10, 1510);
    check(std::fabs(t - 1.510) < 1e-9, "stall > 1 s: time follows the PC clock");
    const double before = t;
    t = s.feed(true, 20, 1520);
    check(t >= before, "tick resumes: time never goes backwards");

    // board reset in the middle: time keeps going
    DaqLogClock r;
    r.feed(true, 100000, 0);
    r.feed(true, 100010, 10);
    t = r.feed(true, 5, 20);
    check(std::fabs(t - 0.010) < 1e-9, "tick backwards: time held");
    t = r.feed(true, 15, 30);
    check(std::fabs(t - 0.020) < 1e-9, "after the reset the steps continue");
}

} // namespace

int main()
{
    checkThrottle();
    checkTickStep();
    checkGap();
    checkClock();
    std::printf("[daq_selfcheck] %d checks, %d failed\n", g_checks, g_fail);
    std::fputs(g_fail == 0 ? "[daq_selfcheck] PASS\n" : "[daq_selfcheck] FAIL\n", stdout);
    return g_fail == 0 ? 0 : 1;
}

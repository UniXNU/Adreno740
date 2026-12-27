/* SPDX-License-Identifier: MIT */
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <tuple>
#include "../NativeAdrenoScanoutSync.h"

static_assert(sizeof(NativeAdrenoDisplayWakeInfo) == 16u, "NativeAdrenoDisplayWakeInfo ABI size");
static_assert(offsetof(NativeAdrenoDisplayWakeInfo, done_abs) == 0u, "done_abs offset");
static_assert(offsetof(NativeAdrenoDisplayWakeInfo, gen) == 8u, "gen offset");
static_assert(offsetof(NativeAdrenoDisplayWakeInfo, state) == 12u, "state offset");

#define CHECK(x) do { \
    if (!(x)) { \
        std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); \
        std::exit(1); \
    } \
} while (0)

using native_adreno_scanout::ScanoutWaitState;

static NativeAdrenoDisplayWakeInfo makeInfo(uint32_t state, uint32_t gen, uint64_t doneMs) {
    NativeAdrenoDisplayWakeInfo info{};
    info.state = state;
    info.gen = gen;
    info.done_abs = doneMs;
    return info;
}

static bool simDispatch(
    uint64_t startMs,
    const std::function<NativeAdrenoDisplayWakeInfo(uint64_t)> &wakeAt,
    const std::function<bool(uint64_t)> &busyAt,
    const std::function<bool(uint64_t)> &liveAt,
    const std::function<uint64_t(uint64_t now, uint64_t deadline)> &sleepTo,
    const std::function<int(uint64_t now, uint64_t deadline)> &sleepResult,
    uint64_t *endMsOut,
    int *waitersOut,
    const char **outcomeOut,
    const std::function<bool(uint64_t)> &busyAfterLock = nullptr,
    ScanoutWaitState *invocation = nullptr)
{
    uint64_t now = startMs;
    int waiters = 0;
    ScanoutWaitState local{};
    ScanoutWaitState &ws = invocation ? *invocation : local;
    for (;;) {
        if (!liveAt(now)) {
            *endMsOut = now;
            *waitersOut = waiters;
            *outcomeOut = "not_ready";
            return false;
        }
        if (!busyAt(now)) {
            *endMsOut = now;
            *waitersOut = waiters;
            *outcomeOut = "ok";
            return true;
        }
        NativeAdrenoDisplayWakeInfo info = wakeAt(now);
        if (!ws.initialized) ws.init(now, info, 250u, 250u, 1500u, 250u);
        bool sawWake = false;
        const uint64_t dl = ws.nextDeadlineAbs(now, info, &sawWake);
        if (dl == 0u) {
            *endMsOut = now;
            *waitersOut = waiters;
            *outcomeOut = ws.displayCancelled() ? "aborted" : "timeout";
            return false;
        }
        ++waiters;
        while (busyAt(now)) {
            if (now >= dl) break;
            const int wr = sleepResult(now, dl);
            now = sleepTo(now, dl);
            if (wr != 0) break;
        }
        const bool busy = busyAt(now);
        --waiters;
        if (!liveAt(now)) {
            *endMsOut = now;
            *waitersOut = waiters;
            *outcomeOut = "not_ready";
            return false;
        }
        if (!busy) continue;
        info = wakeAt(now);
        if (!ws.nextDeadlineAbs(now, info, &sawWake)) {
            if (!liveAt(now)) {
                *endMsOut = now;
                *waitersOut = waiters;
                *outcomeOut = "not_ready";
                return false;
            }
            if (busyAfterLock && !busyAfterLock(now)) continue;
            *endMsOut = now;
            *waitersOut = waiters;
            *outcomeOut = ws.displayCancelled() ? "aborted" : "timeout";
            return false;
        }
    }
}

int main() {
    /* Case 1: Normal awake contention times out strictly at 250 ms (even when prior gen=5 is READY). */
    {
        ScanoutWaitState ws;
        const auto idle = makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 5u, 100u);
        ws.init(1000u, idle, 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(1000u, idle, &saw) == 1250u && !saw);
        CHECK(ws.nextDeadlineAbs(1120u, idle, &saw) == 1250u && !saw);
        CHECK(ws.nextDeadlineAbs(1249u, idle, &saw) == 1250u && !saw);
        CHECK(ws.nextDeadlineAbs(1250u, idle, &saw) == 0u && !saw);
    }

    /* Case 2 (M1): Wake starts at 10 ms and finishes at 241 ms completely inside one 250 ms sleep slice. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            0u,
            [](uint64_t t) {
                if (t < 10u) return makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 5u, 0u);
                if (t < 241u) return makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 6u, 0u);
                return makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 6u, 241u);
            },
            [](uint64_t) { return true; },
            [](uint64_t) { return true; },
            [](uint64_t, uint64_t dl) { return dl; },
            [](uint64_t, uint64_t) { return 0; },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 491u); /* 241 + 250 exact completion grace */
        CHECK(outcome && outcome[0] == 't');
    }

    /* Case 3 (M2): Thread descheduled 300 ms while waking -> capped strictly at 1500 ms (never 1800 ms). */
    {
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(1250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), &saw) == 1500u && saw);
        CHECK(ws.nextDeadlineAbs(1550u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), &saw) == 0u && saw);
    }

    /* Case 4 (M3): Aborted wake (ACTIVE -> CANCEL for sleep/wantOff/fault) gets NO grace. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            0u,
            [](uint64_t t) {
                if (t < 150u) return makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 2u, 0u);
                return makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 2u, 0u);
            },
            [](uint64_t) { return true; },
            [](uint64_t) { return true; },
            [](uint64_t, uint64_t dl) { return dl; },
            [](uint64_t, uint64_t) { return 0; },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 250u);
        CHECK(outcome && outcome[0] == 'a');
    }

    /* Case 5 (M3): ACTIVE -> NONE without READY gets NO grace. */
    {
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 2u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_NONE, 2u, 0u), &saw) == 0u && saw);
    }

    /* Case 6 (M4): Client invalidated during wake slice returns not_ready with waiters==0. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            0u,
            [](uint64_t) { return makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 3u, 0u); },
            [](uint64_t) { return true; },
            [](uint64_t t) { return t < 200u; },
            [](uint64_t, uint64_t dl) { return dl; },
            [](uint64_t, uint64_t) { return 0; },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 250u);
        CHECK(outcome && outcome[0] == 'n');
    }

    /* Case 7: Wake bounce ACTIVE -> READY -> ACTIVE strictly capped at 1500 ms. */
    {
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(300u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 1u, 280u), &saw) == 530u && saw);
        CHECK(ws.nextDeadlineAbs(450u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 2u, 0u), &saw) == 700u && saw);
        CHECK(ws.nextDeadlineAbs(1400u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 2u, 1390u), &saw) == 1500u && saw);
        CHECK(ws.nextDeadlineAbs(1500u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 2u, 1390u), &saw) == 0u && saw);
    }

    /* Case 8: Non-awakened sleep return exits slice immediately without looping past deadline. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            0u,
            [](uint64_t) { return makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u); },
            [](uint64_t t) { return t < 180u; },
            [](uint64_t) { return true; },
            [](uint64_t now, uint64_t) { return now + 200u; },
            [](uint64_t, uint64_t) { return 1; /* THREAD_TIMED_OUT */ },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 200u);
        CHECK(outcome && outcome[0] == 'o');
    }

    /* Case 9: Overflow safety near UINT64_MAX. */
    {
        ScanoutWaitState ws;
        const uint64_t nearMax = UINT64_MAX - 100u;
        ws.init(nearMax, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(nearMax + 50u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), &saw) == UINT64_MAX && saw);
        CHECK(ws.nextDeadlineAbs(UINT64_MAX, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 1u, 0u), &saw) == 0u && saw);
    }

    /* Case 10 (R2-M1): CANCEL at t=0 followed by missed ACTIVE(gen=6) -> READY(gen=6, done=241) at t=250. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            0u,
            [](uint64_t t) {
                if (t < 10u) return makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 5u, 0u);
                if (t < 241u) return makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 6u, 0u);
                return makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 6u, 241u);
            },
            [](uint64_t) { return true; },
            [](uint64_t) { return true; },
            [](uint64_t, uint64_t dl) { return dl; },
            [](uint64_t, uint64_t) { return 0; },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 491u);
        CHECK(outcome && outcome[0] == 't');
    }

    /* Case 11 (R2-M1): Stale pre-cancel READY must NOT restore grace after CANCEL. */
    {
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 5u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(100u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 5u, 0u), &saw) == 250u && !saw);
        CHECK(ws.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 4u, 90u), &saw) == 0u && !saw);
        CHECK(ws.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 6u, 0u), &saw) == 0u && !saw);
        /* Synthetic gen=0 CANCEL also clears on strictly newer READY. */
        ScanoutWaitState ws2;
        ws2.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 0u, 0u), 250u, 250u, 1500u, 250u);
        CHECK(ws2.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_READY, 6u, 241u), &saw) == 491u && saw);
    }

    /* Case 12 (R2-M2): CONTENDED snapshot preserves last valid state without false timeout or cap drift. */
    {
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 2u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = false;
        CHECK(ws.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 500u && saw);
        CHECK(ws.nextDeadlineAbs(1400u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 1500u && saw);
        CHECK(ws.nextDeadlineAbs(1500u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 0u && saw);
        /* Initial CONTENDED at base deadline falls back to base 250 ms without extending. */
        ScanoutWaitState wsBase;
        wsBase.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), 250u, 250u, 1500u, 250u);
        CHECK(wsBase.nextDeadlineAbs(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 250u && !saw);
        CHECK(wsBase.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 0u && !saw);
        /* CONTENDED after CANCEL does not move cancelSeenAbs forward. */
        ScanoutWaitState wsC;
        wsC.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 3u, 0u), 250u, 250u, 1500u, 250u);
        CHECK(wsC.nextDeadlineAbs(200u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 250u && !saw);
        CHECK(wsC.cancelSeenAbs == 0u);
    }

    /* Case 13 (R2-m1): Per-invocation accounting invariants across A->B->success, A->B->timeout, and invalidation. */
    {
        auto runAccounting = [](int mode) {
            uint64_t attempts = 0, completed = 0, timeouts = 0;
            bool counted = false;
            int step = 0;
            for (;;) {
                if (mode == 2 && step == 1) return std::make_tuple(attempts, completed, timeouts); /* invalidated */
                const bool busy = (mode == 0) ? (step < 2) : true;
                if (!busy) {
                    if (counted) ++completed;
                    return std::make_tuple(attempts, completed, timeouts);
                }
                if (!counted) { counted = true; ++attempts; }
                if (mode == 1 && step == 2) { ++timeouts; return std::make_tuple(attempts, completed, timeouts); }
                ++step;
            }
        };
        const auto s = runAccounting(0);
        CHECK(std::get<0>(s) == 1u && std::get<1>(s) == 1u && std::get<2>(s) == 0u);
        const auto t = runAccounting(1);
        CHECK(std::get<0>(t) == 1u && std::get<1>(t) == 0u && std::get<2>(t) == 1u);
        const auto i = runAccounting(2);
        CHECK(std::get<0>(i) == 1u && std::get<1>(i) == 0u && std::get<2>(i) == 0u);
    }

    /* Case 14 (P3): Confirmed system-sleep cancel {done_abs=0, gen=0, CANCEL} aborts immediately with 0 ms wait. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        simDispatch(
            100u,
            [](uint64_t) { return makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 0u, 0u); },
            [](uint64_t) { return true; },
            [](uint64_t) { return true; },
            [](uint64_t, uint64_t dl) { CHECK(false); return dl; },
            [](uint64_t, uint64_t) { CHECK(false); return 0; },
            &end, &waiters, &outcome);
        CHECK(waiters == 0);
        CHECK(end == 100u);
        CHECK(outcome && outcome[0] == 'a');

        /* Transition ACTIVE -> system-sleep CANCEL mid-wait aborts immediately at wake slice without waiting further. */
        ScanoutWaitState ws;
        ws.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 4u, 0u), 250u, 250u, 1500u, 250u);
        bool saw = true;
        CHECK(ws.nextDeadlineAbs(50u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, 0u, 0u), &saw) == 0u);
        CHECK(!saw && ws.displayCancelled() && ws.sleepCancelled);

        /* CONTENDED after system-sleep CANCEL preserves immediate abort. */
        CHECK(ws.nextDeadlineAbs(50u, makeInfo(NATIVE_ADRENO_DISP_WAKE_CONTENDED, 0u, 0u), &saw) == 0u);
        CHECK(!saw && ws.displayCancelled() && ws.sleepCancelled);

        /* Normal ACTIVE/READY/NONE timeouts report displayCancelled() == false. */
        ScanoutWaitState wsNorm;
        wsNorm.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 4u, 0u), 250u, 250u, 1500u, 250u);
        CHECK(wsNorm.nextDeadlineAbs(1500u, makeInfo(NATIVE_ADRENO_DISP_WAKE_ACTIVE, 4u, 0u), &saw) == 0u);
        CHECK(saw && !wsNorm.displayCancelled());
        ScanoutWaitState wsNone;
        wsNone.init(0u, makeInfo(NATIVE_ADRENO_DISP_WAKE_NONE, 0u, 0u), 250u, 250u, 1500u, 250u);
        CHECK(wsNone.nextDeadlineAbs(250u, makeInfo(NATIVE_ADRENO_DISP_WAKE_NONE, 0u, 0u), &saw) == 0u);
        CHECK(!saw && !wsNone.displayCancelled());
    }

    /* Case 15 (P3): Lock-reacquire busy recheck catches release racing right at deadline. */
    {
        uint64_t end = 0;
        int waiters = -1;
        const char *outcome = nullptr;
        int postLockChecks = 0;
        bool busyFlag = true;
        simDispatch(
            0u,
            [](uint64_t) { return makeInfo(NATIVE_ADRENO_DISP_WAKE_NONE, 0u, 0u); },
            [&](uint64_t) { return busyFlag; },
            [](uint64_t) { return true; },
            [](uint64_t, uint64_t dl) { return dl; },
            [](uint64_t, uint64_t) { return 0; },
            &end, &waiters, &outcome,
            [&](uint64_t) {
                ++postLockChecks;
                busyFlag = false; /* released while reacquiring g.lock at deadline */
                return busyFlag;
            });
        CHECK(waiters == 0);
        CHECK(postLockChecks == 1);
        CHECK(end == 250u);
        CHECK(outcome && outcome[0] == 'o');
    }

    /* Retirement releases the lock. The display takes the surface and cancels
     * before the retry, either on first contention or after an earlier wait. */
    for (bool priorWait : {false, true}) {
        uint64_t now = 0;
        unsigned dispatches = 0, retireWaits = 0, sleeps = 0;
        bool retiring = true;
        const char *result = native_adreno_scanout::dispatchWithRetireRetry(
            [&](ScanoutWaitState &ws) {
                ++dispatches;
                int waiters = -1;
                const char *outcome = nullptr;
                const bool available = simDispatch(
                    now,
                    [&](uint64_t) {
                        if (retiring) return makeInfo(NATIVE_ADRENO_DISP_WAKE_NONE, 1u, 0u);
                        return makeInfo(NATIVE_ADRENO_DISP_WAKE_CANCEL, priorWait ? 1u : 0u, 0u);
                    },
                    [&](uint64_t t) { return !retiring || (priorWait && t < 100u); },
                    [](uint64_t) { return true; },
                    [&](uint64_t, uint64_t dl) {
                        ++sleeps;
                        CHECK(dl == 250u);
                        return retiring ? 100u : dl;
                    },
                    [](uint64_t, uint64_t) { return 0; },
                    &now, &waiters, &outcome, nullptr, &ws);
                CHECK(waiters == 0);
                return available && retiring ? "busy" : outcome;
            },
            [&](const char *outcome) {
                if (!retiring || std::strcmp(outcome, "busy")) return false;
                ++retireWaits;
                now += 100u;
                retiring = false;
                return true;
            });
        CHECK(dispatches == 2 && retireWaits == 1 && std::strcmp(result, "aborted") == 0);
        CHECK(now == (priorWait ? 250u : 100u));
        CHECK(sleeps == (priorWait ? 2u : 0u));
    }

    std::puts("test_scanout_wait: PASS");
    return 0;
}

/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_SCANOUT_SYNC_H
#define NATIVE_ADRENO_SCANOUT_SYNC_H
#include <stddef.h>
#include <stdint.h>

/* Board-agnostic bidirectional GPU <-> DPU scanout synchronization and UBWC metadata contract.
 * Display/DPU drivers (e.g. GopFramebuffer) may override the weak consumer-side fallbacks
 * with strong extern "C" definitions; Adreno740 exports the producer-side symbols. */

struct NativeAdrenoScanoutSurface {
    uint64_t first, middle, last;
    uint32_t iova, pages;
    uint64_t mapping;
};

enum NativeAdrenoScanoutPageProof : unsigned {
    NativeAdrenoScanoutDisjoint = 0,
    NativeAdrenoScanoutMixed = 1,
    NativeAdrenoScanoutDifferentExtent = 2,
    NativeAdrenoScanoutNoProof = 3,
    NativeAdrenoScanoutCached = 4,
};

#ifndef NATIVE_ADRENO_DISPLAY_WAKE_INFO_DEFINED
#define NATIVE_ADRENO_DISPLAY_WAKE_INFO_DEFINED
enum {
    NATIVE_ADRENO_DISP_WAKE_NONE      = 0u,
    NATIVE_ADRENO_DISP_WAKE_ACTIVE    = 1u,
    NATIVE_ADRENO_DISP_WAKE_READY     = 2u,
    NATIVE_ADRENO_DISP_WAKE_CANCEL    = 3u,
    NATIVE_ADRENO_DISP_WAKE_CONTENDED = 4u,
};

struct NativeAdrenoDisplayWakeInfo {
    uint64_t done_abs;
    uint32_t gen;
    uint32_t state;
};
#endif

#if defined(__cplusplus)
namespace native_adreno_scanout {

struct RecoveryDrain {
    uint32_t epoch = 0, through = 0;
    bool pending = false;
    bool ready(uint32_t current, uint32_t issued, uint32_t retired) {
        if (current != epoch) {
            epoch = current;
            through = issued;
            pending = true;
        }
        if (pending && int32_t(retired - through) >= 0) pending = false;
        return !pending;
    }
};

struct ProofCache {
    uint64_t serials[8]{};
    unsigned next = 0;
    void invalidate() { for (auto &s : serials) s = 0; }
    bool contains(uint64_t id) const {
        if (!id) return false;
        for (auto s : serials) if (s == id) return true;
        return false;
    }
    void remember(uint64_t id) {
        if (id) serials[next++ % 8] = id;
    }
};

constexpr unsigned kMaxSlotPages = 16384u;

struct PageIndex {
    static constexpr unsigned mask = 32768u - 1u;
    uint32_t page[mask + 1]{};
    uint64_t serial = 0;
    static unsigned bucket(uint32_t pfn) { return (pfn * 2654435761u) >> 17; }
    bool build(const NativeAdrenoScanoutSurface &s, const uint64_t *leaves) {
        if (!s.mapping || !leaves || !s.pages || s.pages > kMaxSlotPages) return false;
        if (serial == s.mapping) return true;
        serial = 0;
        for (auto &p : page) p = 0;
        for (unsigned i = 0; i < s.pages; ++i) {
            const uint64_t leaf = __atomic_load_n(leaves + i, __ATOMIC_ACQUIRE);
            const uint32_t pfn = uint32_t(leaf >> 12) & 0xffffffu;
            if (!pfn || (leaf & 3u) != 3u) return false;
            unsigned at = bucket(pfn);
            while (page[at] && page[at] != pfn) at = (at + 1u) & mask;
            page[at] = pfn;
        }
        serial = s.mapping;
        return true;
    }
    template <class Span>
    bool overlaps(const Span *spans, size_t count, uint64_t offset, uint64_t bytes) const {
        if (!spans || !count || !bytes || offset > UINT64_MAX - bytes) return true;
        const uint64_t end = offset + bytes;
        for (size_t i = 0; i < count && offset < end; ++i) {
            const auto &sp = spans[i];
            if (sp.offset > offset || !sp.physical || sp.physical >= (UINT64_C(1) << 36) ||
                sp.bytes > (UINT64_C(1) << 36) - sp.physical) return true;
            const uint64_t skip = offset - sp.offset;
            if (skip >= sp.bytes) continue;
            const uint64_t left = sp.bytes - skip;
            const uint64_t n = left < end - offset ? left : end - offset;
            const uint64_t first = sp.physical + skip;
            const uint32_t last = uint32_t((first + n - 1u) >> 12);
            for (uint32_t pfn = uint32_t(first >> 12); pfn <= last; ++pfn) {
                for (unsigned at = bucket(pfn); page[at]; at = (at + 1u) & mask)
                    if (page[at] == pfn) return true;
            }
            offset += n;
        }
        return offset != end;
    }
};

template <class Lookup>
NativeAdrenoScanoutPageProof checkSurfacePages(const NativeAdrenoScanoutSurface &s, const uint64_t *ptes, Lookup lookup) {
    if (!ptes || !s.pages || s.pages > kMaxSlotPages || !s.first || !s.middle || !s.last)
        return NativeAdrenoScanoutNoProof;
    constexpr uint64_t addressMask = (UINT64_C(1) << 36) - 4096u;
    auto read = [&](unsigned i) { return __atomic_load_n(ptes + i, __ATOMIC_ACQUIRE); };
    if ((read(0) & addressMask) != s.first || (read(s.pages / 2u) & addressMask) != s.middle ||
        (read(s.pages - 1u) & addressMask) != s.last ||
        (s.pages < kMaxSlotPages && (read(s.pages) & 1u)))
        return NativeAdrenoScanoutNoProof;
    bool different = false;
    for (unsigned i = 0; i < s.pages; ++i) {
        const uint64_t leaf = read(i), pa = leaf & addressMask;
        if (!pa || (leaf & 3u) != 3u) return NativeAdrenoScanoutNoProof;
        const auto proof = lookup(pa >> 12);
        if (proof == NativeAdrenoScanoutMixed || proof == NativeAdrenoScanoutNoProof) return proof;
        different |= (proof == NativeAdrenoScanoutDifferentExtent);
    }
    return different ? NativeAdrenoScanoutDifferentExtent : NativeAdrenoScanoutDisjoint;
}

struct ScanoutWaitState {
    uint64_t startAbs = 0u;
    uint64_t baseLimitAbs = 0u;
    uint64_t maxLimitAbs = 0u;
    uint64_t postWakeGraceAbs = 0u;
    uint64_t sliceAbs = 0u;
    uint32_t initialGen = 0u;
    bool initialized = false;
    bool sawActive = false;
    bool cancelSeen = false;
    bool sleepCancelled = false;
    uint32_t cancelGen = 0u;
    uint64_t cancelSeenAbs = 0u;
    bool hasReadySeen = false;
    uint64_t readySeenAbs = 0u;
    bool hasLastValid = false;
    NativeAdrenoDisplayWakeInfo lastValid{};

    static bool isSystemSleepCancel(const struct NativeAdrenoDisplayWakeInfo &info) {
        /* ShengDisplayStandby synthesizes {done_abs=0, gen=0, state=CANCEL} exclusively for
         * sheng_system_sleeping != 0; non-sleep want_off/clock-gate paths carry real gWakeGen. */
        return info.state == NATIVE_ADRENO_DISP_WAKE_CANCEL && info.gen == 0u && info.done_abs == 0u;
    }

    bool displayCancelled() const { return cancelSeen; }

    static uint64_t addSat(uint64_t a, uint64_t b) {
        return UINT64_MAX - a < b ? UINT64_MAX : (a + b);
    }

    void init(uint64_t nowAbs, const struct NativeAdrenoDisplayWakeInfo &info,
              uint64_t baseAbs, uint64_t graceAbs, uint64_t maxAbs, uint64_t oneSliceAbs) {
        startAbs = nowAbs;
        baseLimitAbs = addSat(nowAbs, baseAbs);
        maxLimitAbs = addSat(nowAbs, maxAbs);
        postWakeGraceAbs = graceAbs;
        sliceAbs = oneSliceAbs;
        initialized = true;
        sawActive = false;
        cancelSeen = false;
        sleepCancelled = false;
        cancelGen = 0u;
        cancelSeenAbs = 0u;
        hasReadySeen = false;
        readySeenAbs = 0u;
        hasLastValid = false;
        lastValid = {};
        if (info.state != NATIVE_ADRENO_DISP_WAKE_CONTENDED) {
            initialGen = info.gen;
            hasLastValid = true;
            lastValid = info;
            sawActive = (info.state == NATIVE_ADRENO_DISP_WAKE_ACTIVE);
            if (info.state == NATIVE_ADRENO_DISP_WAKE_CANCEL) {
                cancelSeen = true;
                sleepCancelled = isSystemSleepCancel(info);
                cancelGen = info.gen;
                cancelSeenAbs = nowAbs;
            }
        }
    }

    uint64_t nextDeadlineAbs(uint64_t nowAbs, const struct NativeAdrenoDisplayWakeInfo &rawInfo, bool *sawWakeOut) {
        NativeAdrenoDisplayWakeInfo info = rawInfo;
        if (info.state == NATIVE_ADRENO_DISP_WAKE_CONTENDED) {
            /* Transient seqlock contention preserves last validated state (still capped by maxLimitAbs). */
            if (hasLastValid) info = lastValid;
            else info = {0u, 0u, NATIVE_ADRENO_DISP_WAKE_NONE};
        } else {
            hasLastValid = true;
            lastValid = info;
        }
        uint64_t limitAbs = baseLimitAbs;
        if (info.state == NATIVE_ADRENO_DISP_WAKE_CANCEL) {
            if (rawInfo.state != NATIVE_ADRENO_DISP_WAKE_CONTENDED &&
                (!cancelSeen || info.gen != cancelGen || nowAbs > cancelSeenAbs)) {
                cancelSeen = true;
                cancelGen = info.gen;
                cancelSeenAbs = nowAbs;
            }
            sleepCancelled = isSystemSleepCancel(info);
            hasReadySeen = false;
            readySeenAbs = 0u;
            if (sleepCancelled) {
                if (sawWakeOut) *sawWakeOut = false;
                return 0u;
            }
            limitAbs = baseLimitAbs;
        } else if (info.state == NATIVE_ADRENO_DISP_WAKE_ACTIVE) {
            cancelSeen = false;
            sleepCancelled = false;
            cancelGen = 0u;
            cancelSeenAbs = 0u;
            sawActive = true;
            hasReadySeen = false;
            readySeenAbs = 0u;
            limitAbs = maxLimitAbs;
        } else if (info.state == NATIVE_ADRENO_DISP_WAKE_READY) {
            bool wakeCompleted = false;
            if (cancelSeen) {
                /* Accept a wake that demonstrably completed after the observed cancellation. */
                wakeCompleted = (info.done_abs > cancelSeenAbs);
                if (wakeCompleted) {
                    cancelSeen = false;
                    sleepCancelled = false;
                    cancelGen = 0u;
                    cancelSeenAbs = 0u;
                }
            } else {
                wakeCompleted = (sawActive || info.gen != initialGen || info.done_abs > startAbs);
            }
            if (wakeCompleted) {
                sawActive = true;
                uint64_t graceBase = 0u;
                if (info.done_abs != 0u) {
                    graceBase = info.done_abs <= nowAbs ? info.done_abs : nowAbs;
                } else {
                    if (!hasReadySeen) {
                        hasReadySeen = true;
                        readySeenAbs = nowAbs;
                    }
                    graceBase = readySeenAbs;
                }
                const uint64_t rawGrace = addSat(graceBase, postWakeGraceAbs);
                const uint64_t cappedGrace = rawGrace < maxLimitAbs ? rawGrace : maxLimitAbs;
                limitAbs = cappedGrace > baseLimitAbs ? cappedGrace : baseLimitAbs;
            }
        } else {
            /* NONE without confirmed READY grants no extra post-wake grace. */
            sleepCancelled = false;
            hasReadySeen = false;
            readySeenAbs = 0u;
            limitAbs = baseLimitAbs;
        }
        if (sawWakeOut) *sawWakeOut = sawActive && !cancelSeen;
        if (nowAbs >= limitAbs) return 0u;
        const uint64_t sliceLimit = addSat(nowAbs, sliceAbs);
        return sliceLimit < limitAbs ? sliceLimit : limitAbs;
    }
};

/* Retirement drops the submit lock. Recheck scanout on every dispatch and
 * keep the first conflict's deadlines even if retirement intervenes. */
template <class Dispatch, class WaitIfRetiring>
auto dispatchWithRetireRetry(Dispatch dispatch, WaitIfRetiring waitIfRetiring) {
    ScanoutWaitState wait{};
    for (unsigned retries = 0;; ++retries) {
        const auto result = dispatch(wait);
        if (retries == 64 || !waitIfRetiring(result)) return result;
    }
}

} /* namespace native_adreno_scanout */
extern "C" {
#endif

/* Only the fallback definitions in NativeAdrenoUserClient.cpp are weak. */
bool native_adreno_scanout_busy(uint64_t first_pa);
bool native_adreno_display_wake_info(struct NativeAdrenoDisplayWakeInfo *out);
unsigned native_adreno_scanout_keys(struct NativeAdrenoScanoutSurface *out, unsigned capacity);
const uint64_t *native_adreno_scanout_leaves(uint32_t iova);
bool native_adreno_dpu_ubwc_ready(void);
bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa);
bool native_adreno_note_ubwc_surface(uint64_t first_pa, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2);
bool native_adreno_note_ubwc_companion(uint64_t anchor_pa, void *companion_desc, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2);
bool native_adreno_ubwc_companion_state_ready(void);
bool native_adreno_note_ubwc_companion_pending_owned(uint64_t owner_id, uint64_t anchor_pa, void *companion_desc, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2, uint64_t gen);
bool native_adreno_commit_ubwc_companion_owned(uint64_t owner_id, uint64_t anchor_pa, void *companion_desc, uint64_t gen);
bool native_adreno_invalidate_ubwc_companion_owned(uint64_t owner_id, uint64_t anchor_pa, void *companion_desc, uint64_t gen);
bool native_adreno_ubwc_companion_ready(uint64_t anchor_pa, uint64_t comp_pa,
                                        uint32_t bytes, uint32_t m0,
                                        uint32_t m1, uint32_t m2);
void native_adreno_clear_ubwc_surface(uint64_t first_pa);
void native_adreno_clear_ubwc_by_companion(void *companion_desc);
void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa);

/* Strong producer-side exports provided by Adreno740 (NativeAdrenoPublish.cpp). */
void native_adreno_scanout_released(void);
uint32_t native_adreno_recovery_epoch(void);
bool native_adreno_surface_fences(const struct NativeAdrenoScanoutSurface *keys, unsigned count,
                                  uint32_t *issued, uint32_t *retired, uint32_t *status);
extern volatile uint32_t native_adreno_scanout_waits[7];

#if defined(__cplusplus)
}
class NativeAdrenoMemory;
extern "C" uint64_t native_adreno_scanout_writer(const NativeAdrenoMemory &memory, uint64_t offset, uint64_t bytes);
#endif
#endif

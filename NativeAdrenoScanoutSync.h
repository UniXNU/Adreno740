/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_SCANOUT_SYNC_H
#define NATIVE_ADRENO_SCANOUT_SYNC_H
#include <stddef.h>
#include <stdint.h>

/* Board-agnostic bidirectional GPU <-> DPU scanout synchronization and UBWC metadata contract.
 * Display/DPU drivers (e.g. GopFramebuffer) may override the weak consumer-side hooks below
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

} /* namespace native_adreno_scanout */
extern "C" {
#endif

/* Weak consumer-side hooks (overridden by GopFramebuffer / DPU driver when present). */
bool native_adreno_scanout_busy(uint64_t first_pa) __attribute__((weak));
unsigned native_adreno_scanout_keys(struct NativeAdrenoScanoutSurface *out, unsigned capacity) __attribute__((weak));
const uint64_t *native_adreno_scanout_leaves(uint32_t iova) __attribute__((weak));
bool native_adreno_dpu_ubwc_ready(void) __attribute__((weak));
bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa) __attribute__((weak));
bool native_adreno_note_ubwc_surface(uint64_t first_pa, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) __attribute__((weak));
bool native_adreno_note_ubwc_companion(uint64_t anchor_pa, void *companion_desc, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) __attribute__((weak));
void native_adreno_clear_ubwc_surface(uint64_t first_pa) __attribute__((weak));
void native_adreno_clear_ubwc_by_companion(void *companion_desc) __attribute__((weak));
void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa) __attribute__((weak));

/* Strong producer-side exports provided by Adreno740 (NativeAdrenoPublish.cpp). */
void native_adreno_scanout_released(void);
uint32_t native_adreno_recovery_epoch(void);
bool native_adreno_surface_fences(const struct NativeAdrenoScanoutSurface *keys, unsigned count,
                                  uint32_t *issued, uint32_t *retired, uint32_t *status);
extern volatile uint32_t native_adreno_scanout_waits[7];

#if defined(__cplusplus)
}
class NativeAdrenoMemory;
extern "C" uint64_t native_adreno_scanout_writer(const NativeAdrenoMemory &memory, uint64_t offset, uint64_t bytes) __attribute__((weak));
#endif
#endif

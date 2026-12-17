/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_GLOBAL_IMPORT_INDEX_H
#define NATIVE_ADRENO_GLOBAL_IMPORT_INDEX_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoVm.h"
#include "NativeAdrenoScanoutSync.h"

/* Device-global 16-byte open-addressed 4 KiB physical-page tracker for live imported BOs across
 * all client VMs (M4.9 #767 Fix #4).
 *   - Every whole-IOSurface import across processes shares the exact same 64-bit signature
 *     hash(first_pa, mid_pa, last_pa, byte_len) -> O(1) refcount bump, partial_alias_pages_ == 0.
 *   - Any partial sub-range physical overlap has a different signature -> cell transitions to
 *     sig_hash = 0 (mixed) and increments partial_alias_pages_; decrements cleanly when the last
 *     live mapping of that physical page unmaps (count -> 0).
 *   - On saturation (refcount == 255) or OOM, degraded_ becomes true (conservative overflow) until
 *     live_imports_ reaches 0. */
class NativeAdrenoGlobalImportIndex final {
    enum : size_t { FirstSize = 256 };
    struct Cell {
        uint64_t pfn_and_count; /* [35:0] pfn4 (nonzero), [63:56] refcount (0=empty, 1..254, 255=sat) */
        uint64_t sig_hash;      /* nonzero signature hash when uniform, 0 when mixed/partial-aliased */
    };
    Cell *cells_ = nullptr;
    size_t size_ = 0, count_ = 0;
    size_t live_imports_ = 0;
    size_t partial_alias_pages_ = 0;
    bool degraded_ = false;
    mutable native_adreno_scanout::ProofCache proof_cache_{};

    static constexpr uint64_t kPfnMask = (UINT64_C(1) << 36) - 1;
    static constexpr unsigned kCountShift = 56;

    static uint64_t pack(uint64_t pfn4, uint32_t cnt) {
        return (pfn4 & kPfnMask) | ((uint64_t)(cnt & 0xFFu) << kCountShift);
    }
    static uint64_t pfnOf(uint64_t v) { return v & kPfnMask; }
    static uint32_t countOf(uint64_t v) { return (uint32_t)(v >> kCountShift); }

    static uint64_t mix64(uint64_t x) {
        x += UINT64_C(0x9e3779b97f4a7c15);
        x = (x ^ (x >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
        x = (x ^ (x >> 27)) * UINT64_C(0x94d049bb133111eb);
        return x ^ (x >> 31);
    }
    static uint64_t signatureHash(const NativeAdrenoWriteTarget &t) {
        uint64_t h = mix64(t.first_pa ^ UINT64_C(0x243f6a8885a308d3));
        h = mix64(h ^ t.mid_pa);
        h = mix64(h ^ t.last_pa);
        h = mix64(h ^ t.byte_len);
        return h ? h : 1u;
    }
    size_t home(uint64_t pfn4) const {
        return (size_t)((pfn4 * UINT64_C(0x9e3779b97f4a7c15)) >> 28) & (size_ - 1);
    }
    void placeRaw(Cell c) {
        size_t i = home(pfnOf(c.pfn_and_count));
        while (cells_[i].pfn_and_count) i = (i + 1) & (size_ - 1);
        cells_[i] = c;
        ++count_;
    }
    bool growTo(size_t targetSize) {
        if (targetSize <= size_) return true;
        if (targetSize > SIZE_MAX / sizeof(Cell)) return false;
        Cell *made = IONewData(Cell, targetSize);
        if (!made) return false;
        memset(made, 0, sizeof(Cell) * targetSize);
        Cell *old = cells_;
        const size_t oldSize = size_;
        cells_ = made;
        size_ = targetSize;
        count_ = 0;
        for (size_t i = 0; i < oldSize; ++i) {
            if (old[i].pfn_and_count) placeRaw(old[i]);
        }
        if (old) IODeleteData(old, Cell, oldSize);
        return true;
    }
    bool reserve(size_t entries) {
        if (!entries) return true;
        if (entries > SIZE_MAX / (2 * sizeof(Cell))) return false;
        size_t want = size_ ? size_ : (size_t)FirstSize;
        while (entries * 2 > want) {
            if (want > SIZE_MAX / (2 * sizeof(Cell))) return false;
            want *= 2;
        }
        if (!cells_ || want > size_) return growTo(want);
        return true;
    }
    bool addPage(uint64_t pfn4, uint64_t sig) {
        if (!cells_ || !pfn4 || pfn4 > kPfnMask) return false;
        const size_t mask = size_ - 1;
        for (size_t i = home(pfn4), n = 0; n < size_; i = (i + 1) & mask, ++n) {
            const uint64_t v = cells_[i].pfn_and_count;
            if (!v) {
                if (count_ + 1 >= size_) return false;
                cells_[i] = {pack(pfn4, 1u), sig};
                ++count_;
                return true;
            }
            if (pfnOf(v) != pfn4) continue;
            const uint32_t cnt = countOf(v);
            if (cnt >= 254u) {
                cells_[i].pfn_and_count = pack(pfn4, 255u);
                return false;
            }
            if (cells_[i].sig_hash != 0 && cells_[i].sig_hash != sig) {
                cells_[i].sig_hash = 0;
                ++partial_alias_pages_;
            }
            cells_[i].pfn_and_count = pack(pfn4, cnt + 1u);
            return true;
        }
        return false;
    }
    void removePage(uint64_t pfn4) {
        if (!cells_ || !pfn4 || pfn4 > kPfnMask) return;
        const size_t mask = size_ - 1;
        size_t i = home(pfn4);
        for (size_t n = 0;; i = (i + 1) & mask, ++n) {
            if (n == size_ || !cells_[i].pfn_and_count) return;
            if (pfnOf(cells_[i].pfn_and_count) == pfn4) break;
        }
        const uint32_t cnt = countOf(cells_[i].pfn_and_count);
        if (cnt > 1u) {
            cells_[i].pfn_and_count = pack(pfn4, cnt - 1u);
            return;
        }
        if (cells_[i].sig_hash == 0 && partial_alias_pages_ > 0) --partial_alias_pages_;
        for (size_t j = i;;) {
            j = (j + 1) & mask;
            if (!cells_[j].pfn_and_count) break;
            const size_t k = home(pfnOf(cells_[j].pfn_and_count));
            if (i <= j ? (i < k && k <= j) : (i < k || k <= j)) continue;
            cells_[i] = cells_[j];
            i = j;
        }
        cells_[i] = {0, 0};
        --count_;
    }

public:
    ~NativeAdrenoGlobalImportIndex() { release(); }

    void release() {
        proof_cache_.invalidate();
        if (cells_) IODeleteData(cells_, Cell, size_);
        cells_ = nullptr;
        size_ = 0;
        count_ = 0;
        live_imports_ = 0;
        partial_alias_pages_ = 0;
        degraded_ = false;
    }

    bool hasPartialAlias() const { return partial_alias_pages_ > 0 || degraded_; }
    size_t partialAliasPages() const { return partial_alias_pages_; }
    bool degraded() const { return degraded_; }
    size_t liveImports() const { return live_imports_; }
    bool scanoutProofCached(uint64_t mapping_serial) const { return proof_cache_.contains(mapping_serial); }
    NativeAdrenoScanoutPageProof auditScanoutPages(const NativeAdrenoScanoutSurface &s, const uint64_t *ptes) const {
        if (degraded_ || !ptes || (live_imports_ && (!cells_ || !size_))) return NativeAdrenoScanoutNoProof;
        if (proof_cache_.contains(s.mapping)) return NativeAdrenoScanoutCached;
        const uint64_t expected = signatureHash({s.first, s.middle, s.last, uint64_t(s.pages) * 4096u});
        const size_t mask = size_ ? size_ - 1 : 0;
        const auto proof = native_adreno_scanout::checkSurfacePages(s, ptes, [&](uint64_t pfn) -> NativeAdrenoScanoutPageProof {
            if (!live_imports_) return NativeAdrenoScanoutDisjoint;
            for (size_t i = home(pfn), n = 0; n < size_; i = (i + 1) & mask, ++n) {
                const auto &cell = cells_[i];
                if (!cell.pfn_and_count) return NativeAdrenoScanoutDisjoint;
                if (pfnOf(cell.pfn_and_count) != pfn) continue;
                if (!cell.sig_hash) return NativeAdrenoScanoutMixed;
                return cell.sig_hash == expected ? NativeAdrenoScanoutDisjoint : NativeAdrenoScanoutDifferentExtent;
            }
            return NativeAdrenoScanoutNoProof;
        });
        if (proof == NativeAdrenoScanoutDisjoint) proof_cache_.remember(s.mapping);
        return proof;
    }

    void trackMap(const NativeAdrenoMemory *memory) {
        if (!memory || !memory->imported()) return;
        proof_cache_.invalidate();
        ++live_imports_;
        if (degraded_) return;
        NativeAdrenoWriteTarget target{};
        if (!NativeAdrenoVm::extractSurfaceTarget(memory, &target)) {
            degraded_ = true;
            return;
        }
        const uint64_t sig = signatureHash(target);
        const NativeAdrenoPhysicalSpan *spans = memory->spans();
        const size_t sc = memory->spanCount();
        size_t bo_pages = 0;
        for (size_t si = 0; si < sc; ++si) {
            if (!spans[si].physical || (spans[si].physical & 4095) || (spans[si].bytes & 4095)) {
                degraded_ = true;
                return;
            }
            const size_t p = (size_t)(spans[si].bytes >> 12);
            if (p > SIZE_MAX - bo_pages) { degraded_ = true; return; }
            bo_pages += p;
        }
        if (bo_pages > SIZE_MAX - count_ || !reserve(count_ + bo_pages)) {
            degraded_ = true;
            return;
        }
        for (size_t si = 0; si < sc && !degraded_; ++si) {
            const uint64_t base = spans[si].physical;
            const uint64_t end = base + spans[si].bytes;
            for (uint64_t pa = base; pa < end; pa += 4096) {
                if (!addPage(pa >> 12, sig)) {
                    degraded_ = true;
                    break;
                }
            }
        }
    }

    void trackUnmap(const NativeAdrenoMemory *memory) {
        if (!memory || !memory->imported()) return;
        proof_cache_.invalidate();
        if (!degraded_) {
            const NativeAdrenoPhysicalSpan *spans = memory->spans();
            const size_t sc = memory->spanCount();
            for (size_t si = 0; si < sc; ++si) {
                const uint64_t base = spans[si].physical;
                const uint64_t end = base + spans[si].bytes;
                for (uint64_t pa = base; pa < end; pa += 4096) removePage(pa >> 12);
            }
        }
        if (live_imports_) --live_imports_;
        if (!live_imports_) release();
    }
};
#endif

/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_PHYS_PAGE_INDEX_H
#define NATIVE_ADRENO_PHYS_PAGE_INDEX_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <IOKit/IOLib.h>

/* Compact 8-byte open-addressed 4 KiB physical-page index for live imported mappings in a VM:
 *   [35:0]  pfn4       = physical >> 12 (never 0; preflight rejects physical == 0; covers 256 TiB)
 *   [55:36] owner_slot = mappings_[] index (0..0xFFFFE) or kSlotUnknown (0xFFFFF)
 *   [63:56] refcount   = 0 (empty), 1 (unique), 2..254 (live imported mappings), 255 (saturated)
 * Lazily allocated on the first imported map(); backward-shift erase (no tombstones); never fails
 * map() (OOM or saturation signals caller to degrade safely to full-table fallback). */
class NativeAdrenoPhysPageIndex final {
    enum : size_t { FirstSize = 256 };
    uint64_t *cells_ = nullptr;
    size_t size_ = 0, count_ = 0;

    static constexpr uint64_t kPfnMask = (UINT64_C(1) << 36) - 1;
    static constexpr unsigned kSlotShift = 36;
    static constexpr uint32_t kSlotMask = 0xFFFFFu;
    static constexpr unsigned kCountShift = 56;

    static uint64_t pack(uint64_t pfn4, uint32_t slot, uint32_t cnt) {
        return (pfn4 & kPfnMask)
             | ((uint64_t)(slot & kSlotMask) << kSlotShift)
             | ((uint64_t)(cnt & 0xFFu) << kCountShift);
    }
    static uint64_t pfnOf(uint64_t cell) { return cell & kPfnMask; }
    static uint32_t slotOf(uint64_t cell) { return (uint32_t)((cell >> kSlotShift) & kSlotMask); }
    static uint32_t countOf(uint64_t cell) { return (uint32_t)(cell >> kCountShift); }

    size_t home(uint64_t pfn4) const {
        return (size_t)((pfn4 * UINT64_C(0x9e3779b97f4a7c15)) >> 28) & (size_ - 1);
    }

    void placeRaw(uint64_t cell) {
        const uint64_t pfn4 = pfnOf(cell);
        size_t i = home(pfn4);
        while (cells_[i]) i = (i + 1) & (size_ - 1);
        cells_[i] = cell;
        ++count_;
    }

    bool growTo(size_t targetSize) {
        if (targetSize <= size_) return true;
        if (targetSize > SIZE_MAX / sizeof(uint64_t)) return false;
        uint64_t *made = IONewData(uint64_t, targetSize);
        if (!made) return false;
        memset(made, 0, sizeof(uint64_t) * targetSize);
        uint64_t *old = cells_;
        const size_t oldSize = size_;
        cells_ = made;
        size_ = targetSize;
        count_ = 0;
        for (size_t i = 0; i < oldSize; ++i) {
            if (old[i]) placeRaw(old[i]);
        }
        if (old) IODeleteData(old, uint64_t, oldSize);
        return true;
    }

public:
    static constexpr uint32_t kSlotUnknown = 0xFFFFFu;
    static constexpr uint64_t kMaxPfn4 = kPfnMask;

    enum InsertResult : uint8_t {
        InsertedUnique,
        DuplicateSameSlot,
        CollidedWithOwner,
        CollidedMultiOrUnknown,
        Saturated,
        Full
    };

    size_t count() const { return count_; }
    size_t capacity() const { return size_; }

    void release() {
        if (cells_) IODeleteData(cells_, uint64_t, size_);
        cells_ = nullptr;
        size_ = 0;
        count_ = 0;
    }

    bool reserve(size_t entries) {
        if (!entries) return true;
        if (entries > SIZE_MAX / (2 * sizeof(uint64_t))) return false;
        size_t want = size_ ? size_ : (size_t)FirstSize;
        while (entries * 2 > want) {
            if (want > SIZE_MAX / (2 * sizeof(uint64_t))) return false;
            want *= 2;
        }
        if (!cells_ || want > size_) return growTo(want);
        return true;
    }

    bool findPage(uint64_t pfn4, uint32_t *out_owner_slot, uint32_t *out_count) const {
        if (!cells_ || !count_ || !pfn4 || pfn4 > kPfnMask) return false;
        const size_t mask = size_ - 1;
        for (size_t i = home(pfn4), n = 0; n < size_; i = (i + 1) & mask, ++n) {
            const uint64_t cell = cells_[i];
            if (!cell) return false;
            if (pfnOf(cell) != pfn4) continue;
            if (out_owner_slot) *out_owner_slot = slotOf(cell);
            if (out_count) *out_count = countOf(cell);
            return true;
        }
        return false;
    }

    InsertResult addPage(uint64_t pfn4, uint32_t my_slot, uint32_t *out_owner_slot) {
        if (!cells_ || !pfn4 || pfn4 > kPfnMask || my_slot >= kSlotUnknown) return Full;
        const size_t mask = size_ - 1;
        for (size_t i = home(pfn4), n = 0; n < size_; i = (i + 1) & mask, ++n) {
            const uint64_t cell = cells_[i];
            if (!cell) {
                if (count_ + 1 >= size_) return Full;
                cells_[i] = pack(pfn4, my_slot, 1u);
                ++count_;
                return InsertedUnique;
            }
            if (pfnOf(cell) != pfn4) continue;
            const uint32_t cnt = countOf(cell);
            const uint32_t owner = slotOf(cell);
            if (cnt >= 254u) {
                cells_[i] = pack(pfn4, owner, 255u);
                return Saturated;
            }
            if (cnt == 1u) {
                if (owner == my_slot) {
                    cells_[i] = pack(pfn4, owner, 2u);
                    return DuplicateSameSlot;
                }
                if (owner != kSlotUnknown) {
                    cells_[i] = pack(pfn4, owner, 2u);
                    if (out_owner_slot) *out_owner_slot = owner;
                    return CollidedWithOwner;
                }
                cells_[i] = pack(pfn4, kSlotUnknown, 2u);
                return CollidedMultiOrUnknown;
            }
            cells_[i] = pack(pfn4, owner, cnt + 1u);
            return CollidedMultiOrUnknown;
        }
        return Full;
    }

    void removePage(uint64_t pfn4, uint32_t my_slot) {
        if (!cells_ || !pfn4 || pfn4 > kPfnMask) return;
        const size_t mask = size_ - 1;
        size_t i = home(pfn4);
        for (size_t n = 0;; i = (i + 1) & mask, ++n) {
            if (n == size_ || !cells_[i]) return;
            if (pfnOf(cells_[i]) == pfn4) break;
        }
        const uint32_t cnt = countOf(cells_[i]);
        if (cnt > 1u) {
            uint32_t owner = slotOf(cells_[i]);
            if (owner == my_slot) owner = kSlotUnknown;
            cells_[i] = pack(pfn4, owner, cnt - 1u);
            return;
        }
        /* Backward-shift erase to preserve linear-probing invariants with zero tombstones. */
        for (size_t j = i;;) {
            j = (j + 1) & mask;
            if (!cells_[j]) break;
            const size_t k = home(pfnOf(cells_[j]));
            if (i <= j ? (i < k && k <= j) : (i < k || k <= j)) continue;
            cells_[i] = cells_[j];
            i = j;
        }
        cells_[i] = 0;
        --count_;
    }
};
#endif

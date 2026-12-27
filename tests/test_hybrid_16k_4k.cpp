/* SPDX-License-Identifier: MIT */
/* Dual-granule 16 KiB CPU + 4 KiB GPU hybrid page-table, backing, import, and GPU<->DPU scanout sync host tests. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoSmmuMemory.h"
#include "NativeAdrenoVm.h"
#include "NativeAdrenoGlobalImportIndex.h"
#include "NativeAdrenoScanoutSync.h"
#include "NativeAdrenoUserClient.h"
#include <cstdio>
#include <cstring>
#include <vector>

#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)

static size_t g_test_cpu_page = 16384;
size_t NativeAdrenoCpuPageBytes() { return g_test_cpu_page; }
IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out) {
    CHECK(out);
    *out = {};
    out->kernel_page_bytes = g_test_cpu_page;
    out->kernel_map_page_bytes = g_test_cpu_page;
    out->tcr = (g_test_cpu_page == 4096) ? ((0ull << 14) | (2ull << 30)) : ((2ull << 14) | (1ull << 30));
    out->sctlr = 1u;
    out->ttbr1 = 0x10000000ull;
    CHECK(NativeAdrenoCpuGeometryMatches(*out, g_test_cpu_page));
    return kIOReturnSuccess;
}

static std::vector<size_t> g_owned_maint_sizes;
static std::vector<size_t> g_cache_mode_bytes;
static std::vector<size_t> g_reassert_bytes;

IOReturn NativeAdrenoMaintainOwnedPages(void *mapping, size_t bytes, NativeAdrenoCacheOperation op) {
    CHECK(mapping && bytes && !(((uintptr_t)mapping | bytes) & 4095) && op <= NativeAdrenoInvalidate);
    g_owned_maint_sizes.push_back(bytes);
    ++fixture.cache_calls;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical, size_t bytes, NativeAdrenoCacheOperation op) {
    CHECK(physical && bytes && !((physical | bytes) & 4095) && op <= NativeAdrenoInvalidate);
    ++fixture.physical_calls;
    fixture.physical_bytes += bytes;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans, size_t count, bool) {
    CHECK(spans && count);
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) {
        CHECK(!((spans[i].physical | spans[i].bytes) & (g_test_cpu_page - 1)));
        total += spans[i].bytes;
    }
    g_cache_mode_bytes.push_back(total);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *spans, size_t count, uint32_t *reset) {
    CHECK(spans && count && reset);
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) {
        CHECK(!((spans[i].physical | spans[i].bytes) & (g_test_cpu_page - 1)));
        total += spans[i].bytes;
    }
    g_reassert_bytes.push_back(total);
    return kIOReturnSuccess;
}

/* Strong overrides to verify GPU <-> DPU UBWC/DPUQ metadata hooks cleanly. */
static bool g_ubwc_ready = false;
static bool g_ubwc_state_ready = true;
static bool g_companion_note_ok = true;
static uint64_t g_dpu_scanout_pa = 0;
static uint64_t g_last_ubw4_pa = 0;
static uint64_t g_last_cleared_ubw4_pa = 0;
static uint64_t g_last_companion_anchor = 0;
static void *g_last_companion_desc = nullptr;
static void *g_last_cleared_companion = nullptr;
static uint64_t g_last_cleared_anchor = 0;
static unsigned g_cleared_anchor_calls = 0;
static unsigned g_cleared_companion_calls = 0;
static unsigned g_owned_commit_calls = 0;
static unsigned g_owned_invalidate_calls = 0;
struct TestUbwcStateEntry {
    uint64_t owner = 0;
    uint64_t anchor = 0;
    void *desc = nullptr;
    uint64_t comp_pa = 0;
    uint32_t bytes = 0;
    uint32_t m0 = 0;
    uint32_t m1 = 0;
    uint32_t m2 = 0;
    uint64_t gen = 0;
    bool ready = false;
    bool matches(uint64_t pa, uint32_t size, uint32_t offset, uint32_t pitch, uint32_t flags) const {
        return comp_pa == pa && bytes == size && m0 == offset && m1 == pitch && m2 == flags;
    }
};
static std::vector<TestUbwcStateEntry> g_ubwc_state;
static bool g_pending_note_ok = true;

/* The provider checks that the flags and at least one full pixel row fit. */
static bool validUbwcLayout(uint32_t bytes, uint32_t offset, uint32_t pitch, uint32_t flags) {
    return bytes <= (64u << 20) && offset >= 4096u && offset < bytes && !(offset & 4095u) &&
           pitch && pitch <= 0xffffu && !(pitch & 255u) && pitch <= bytes - offset &&
           flags && flags <= 0xffffu && !(flags & 63u) && flags <= offset && pitch / 64u <= flags;
}

static bool registerCompanion(uint64_t owner, uint64_t anchor, void *desc, uint32_t bytes,
                              uint32_t m0, uint32_t m1, uint32_t m2, uint64_t gen) {
    if (!anchor || (anchor & 4095u) || !desc || !validUbwcLayout(bytes, m0, m1, m2)) return false;
    const uint64_t comp_pa = static_cast<IOMemoryDescriptor *>(desc)->physical_base;
    if (!comp_pa) return false;
    TestUbwcStateEntry *current = nullptr;
    for (auto &e : g_ubwc_state) {
        if (owner && e.owner == owner && e.gen == gen && e.desc != desc) return false;
        if (e.anchor == anchor) current = &e;
        else if (e.desc == desc || e.comp_pa == comp_pa) return false;
    }
    const TestUbwcStateEntry next{owner, anchor, desc, comp_pa, bytes, m0, m1, m2, gen, owner == 0};
    if (!current) {
        g_ubwc_state.push_back(next);
        return true;
    }
    if (current->owner != owner || gen < current->gen) return false;
    if (gen == current->gen)
        return current->desc == desc && current->matches(comp_pa, bytes, m0, m1, m2);
    *current = next;
    return true;
}

extern "C" bool native_adreno_dpu_ubwc_ready(void) { return g_ubwc_ready; }
extern "C" bool native_adreno_ubwc_companion_state_ready(void) { return g_ubwc_state_ready; }
extern "C" bool native_adreno_is_dpu_scanout_surface(uint64_t pa) { return pa && pa == g_dpu_scanout_pa; }
extern "C" bool native_adreno_note_ubwc_surface(uint64_t pa, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) {
    if (!pa || (pa & 4095u) || !validUbwcLayout(bytes, m0, m1, m2)) return false;
    for (const auto &e : g_ubwc_state) if (e.anchor == pa) return false;
    g_last_ubw4_pa = pa;
    return true;
}
extern "C" bool native_adreno_note_ubwc_companion(uint64_t anchor, void *desc, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) {
    if (!g_companion_note_ok || !registerCompanion(0, anchor, desc, bytes, m0, m1, m2, 0)) return false;
    g_last_companion_anchor = anchor;
    g_last_companion_desc = desc;
    return true;
}
extern "C" bool native_adreno_note_ubwc_companion_pending_owned(uint64_t owner, uint64_t anchor, void *desc, uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2, uint64_t gen) {
    return g_pending_note_ok && owner && gen && registerCompanion(owner, anchor, desc, bytes, m0, m1, m2, gen);
}
extern "C" bool native_adreno_commit_ubwc_companion_owned(uint64_t owner, uint64_t anchor, void *desc, uint64_t gen) {
    ++g_owned_commit_calls;
    if (!owner || !anchor || !desc || !gen) return false;
    for (auto &e : g_ubwc_state) {
        if (e.owner == owner && e.anchor == anchor && e.desc == desc && e.gen == gen) {
            e.ready = true;
            return true;
        }
    }
    return false;
}
extern "C" bool native_adreno_invalidate_ubwc_companion_owned(uint64_t owner, uint64_t anchor, void *desc, uint64_t gen) {
    ++g_owned_invalidate_calls;
    if (!owner || !anchor || !desc || !gen) return false;
    for (size_t i = 0; i < g_ubwc_state.size(); ++i) {
        if (g_ubwc_state[i].owner == owner && g_ubwc_state[i].anchor == anchor &&
            g_ubwc_state[i].desc == desc && g_ubwc_state[i].gen == gen) {
            g_ubwc_state.erase(g_ubwc_state.begin() + ptrdiff_t(i));
            return true;
        }
    }
    return false;
}
extern "C" bool native_adreno_ubwc_companion_ready(uint64_t anchor_pa, uint64_t comp_pa,
                                                   uint32_t bytes, uint32_t m0,
                                                   uint32_t m1, uint32_t m2) {
    if (!anchor_pa || !comp_pa) return false;
    for (const auto &e : g_ubwc_state) {
        if (e.anchor == anchor_pa && e.ready && e.desc && e.matches(comp_pa, bytes, m0, m1, m2)) {
            return true;
        }
    }
    return false;
}
extern "C" void native_adreno_clear_ubwc_surface(uint64_t pa) { g_last_cleared_ubw4_pa = pa; }
extern "C" void native_adreno_clear_ubwc_by_companion(void *desc) {
    g_last_cleared_companion = desc;
    ++g_cleared_companion_calls;
    g_ubwc_state.erase(std::remove_if(g_ubwc_state.begin(), g_ubwc_state.end(),
        [desc](const TestUbwcStateEntry &e) { return e.desc == desc; }), g_ubwc_state.end());
}
extern "C" void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa) {
    g_last_cleared_anchor = anchor_pa;
    ++g_cleared_anchor_calls;
    /* Owner-aware like ShengDpu9Backend (R2 M8): legacy anchor-wide removal only clears ownerId == 0 entries. */
    g_ubwc_state.erase(std::remove_if(g_ubwc_state.begin(), g_ubwc_state.end(),
        [anchor_pa](const TestUbwcStateEntry &e) { return e.anchor == anchor_pa && e.owner == 0u; }), g_ubwc_state.end());
}

#define SMMU_BYTES 0x40000
alignas(8) static uint32_t g_mmio[SMMU_BYTES / 4];
static void reset_mmio() {
    std::memset(g_mmio, 0, sizeof(g_mmio));
    g_mmio[0] = 0x002f0406;
    g_mmio[0x20 / 4] = 0x4c017e18;
    g_mmio[0x24 / 4] = 0x40000016;
    g_mmio[0x28 / 4] = 0x1433;
    for (unsigned i = 0; i < 24; ++i) g_mmio[(0xc00 + 4 * i) / 4] = 0x20000;
}
static int rd32(void *, size_t at, uint32_t *v) { *v = g_mmio[at / 4]; return 0; }
static int rd64(void *, size_t at, uint64_t *v) { std::memcpy(v, g_mmio + at / 4, 8); return 0; }
static int wr32(void *, size_t at, uint32_t v) {
    if ((at & 0xfff) == 0x58 && at >= 0x20000) { g_mmio[at / 4] &= ~v; return 0; }
    g_mmio[at / 4] = v;
    return 0;
}
static int wr64(void *, size_t at, uint64_t v) { std::memcpy(g_mmio + at / 4, &v, 8); return 0; }
static int bar(void *) { return 0; }

int main() {
    /* 1. Geometry decoder: accepts both 4 KiB and 16 KiB CPU granule, rejects mismatches. */
    {
        NativeAdrenoCpuState s4{ (0ull << 14) | (2ull << 30), 0, 0x10001000ull, 1u, 4096, 4096 };
        CHECK(NativeAdrenoCpuGeometryMatches(s4, 4096));
        CHECK(!NativeAdrenoCpuGeometryMatches(s4, 16384));

        NativeAdrenoCpuState s16{ (2ull << 14) | (1ull << 30), 0, 0x10004000ull, 1u, 16384, 16384 };
        CHECK(NativeAdrenoCpuGeometryMatches(s16, 16384));
        CHECK(!NativeAdrenoCpuGeometryMatches(s16, 4096));
        /* Misaligned TTBR1 for 16K must fail. */
        s16.ttbr1 = 0x10001000ull;
        CHECK(!NativeAdrenoCpuGeometryMatches(s16, 16384));
        CHECK(!NativeAdrenoCpuGeometryMatches(s16, 8192));
    }

    /* 2. 16 KiB CPU backing + 4 KiB GPU logical spans, WC mode, reassert, budget. */
    g_test_cpu_page = 16384;
    fixture = MemoryFixture{};
    fixture.cpu_page_bytes = 16384;
    fixture.mode = Scattered;
    {
        CHECK(NativeAdrenoMemory::backingAllocationBytes(4096) == 16384);
        CHECK(NativeAdrenoMemory::backingAllocationBytes(12288) == 16384);
        CHECK(NativeAdrenoMemory::backingAllocationBytes(16384) == 16384);
        CHECK(NativeAdrenoMemory::backingAllocationBytes(20480) == 32768);

        NativeAdrenoMemory bo;
        /* Budget checks CPU backing (16384) even when logical is 4096. */
        CHECK(bo.allocate(4096, 40, false, 4096, 8192) == kIOReturnNoResources);
        g_owned_maint_sizes.clear();
        g_cache_mode_bytes.clear();
        g_reassert_bytes.clear();
        CHECK(bo.allocate(20480, 40, false, 20480, 32768) == kIOReturnSuccess);
        CHECK(bo.bytes() == 20480 && bo.backingBytes() == 32768);
        /* Scattered 16K pages: 2 backing spans of 16K each, logical spans trimmed to 16K + 4K. */
        CHECK(bo.backingSpanCount() == 2 && bo.backingSpans()[0].bytes == 16384 && bo.backingSpans()[1].bytes == 16384);
        CHECK(bo.spanCount() == 2 && bo.spans()[0].bytes == 16384 && bo.spans()[1].bytes == 4096);
        CHECK(!g_owned_maint_sizes.empty() && g_owned_maint_sizes.back() == 32768);

        CHECK(bo.makeWriteCombined() == kIOReturnSuccess);
        CHECK(g_cache_mode_bytes.size() == 1 && g_cache_mode_bytes[0] == 32768);
        uint32_t reset = 0;
        CHECK(bo.reassertWriteCombined(&reset) == kIOReturnSuccess);
        CHECK(g_reassert_bytes.size() == 1 && g_reassert_bytes[0] == 32768);
        CHECK(bo.release() == kIOReturnSuccess);
        CHECK(g_cache_mode_bytes.size() == 2 && g_cache_mode_bytes[1] == 32768);
        CHECK(fixture.live.empty() && fixture.metadata.empty());
    }

    /* 3. System BO prepareSystem + allocateSystem on 16K CPU with 4K logical size. */
    {
        NativeAdrenoSystemPages prep{};
        CHECK(NativeAdrenoMemory::prepareSystem(12288, false, &prep, 0, false) == kIOReturnSuccess);
        CHECK(prep.bytes == 12288 && prep.backing_bytes == 16384 && prep.held());
        NativeAdrenoMemory sbo;
        CHECK(sbo.allocateSystem(12288, 40, 12288, false, &prep, false) == kIOReturnSuccess);
        CHECK(!prep.held() && sbo.bytes() == 12288 && sbo.backingBytes() == 16384);
        CHECK(sbo.spanCount() == 1 && sbo.spans()[0].bytes == 12288);
        CHECK(sbo.backingSpanCount() == 1 && sbo.backingSpans()[0].bytes == 16384);
        NativeAdrenoSystemPages deferred{};
        CHECK(sbo.releaseSystemInto(&deferred) == kIOReturnSuccess);
        CHECK(deferred.held() && deferred.bytes == 12288 && deferred.backing_bytes == 16384);
        NativeAdrenoMemory::discardSystem(&deferred);
        CHECK(fixture.live.empty() && fixture.metadata.empty());
    }

    /* 4. Task import with 4K sub-page offsets inside 16K CPU pages (prepareImport + importTask). */
    {
        void *const task = reinterpret_cast<void *>(0x42);
        NativeAdrenoPreparedImport pi{};
        CHECK(NativeAdrenoMemory::prepareImport(task, 0x10001000, 0x5000, 40, 0x5000, &pi) == kIOReturnSuccess);
        CHECK(pi.held() && pi.bytes == 0x5000 && pi.span_count == 5);
        NativeAdrenoMemory imp;
        CHECK(imp.importTask(task, 0x10001000, 0x5000, 40, 0x5000, &pi) == kIOReturnSuccess);
        CHECK(!pi.held() && imp.imported() && imp.bytes() == 0x5000 && imp.spanCount() == 5);
        CHECK(imp.release() == kIOReturnSuccess);
        CHECK(fixture.imports_live == 0 && fixture.metadata.empty());
    }

    /* 5. NativeAdrenoTablePages + NativeAdrenoVm on 16K CPU + 4K GPU SMMU (including 64K contig & 2 MiB L2 blocks!). */
    {
        reset_mmio();
        const ArmSmmu4KIo io{ g_mmio, SMMU_BYTES, rd32, rd64, wr32, wr64, bar };
        NativeAdrenoTablePages tables;
        ArmSmmu4KLiveArena arena{};
        ArmSmmu4KLiveState state{};
        ArmSmmu4KLiveVisibility vis{};
        CHECK(NativeAdrenoPrepareSmmuMemory(&tables, 44, 40, 0, UINT64_C(1) << 40, 0, size_t((UINT64_C(1) << 40) / 4096), &arena, &state, &vis) == kIOReturnSuccess);
        CHECK(tables.pageCount() == 1 && tables.backingBytes() == 16384);
        /* Full 16 KiB CPU page overlap detection around the 4 KiB SMMU root table. */
        const uint64_t root_pa = tables.pagePhysical(0);
        CHECK(tables.overlaps(root_pa + 12288, 4096));
        CHECK(!tables.overlaps(root_pa + 16384, 4096));

        ArmSmmu4KContextConfig ctx{ &arena.config, nullptr, &state.tables, nullptr, 0x4c017e18u, 0x1433u, 0x12, 1, 1, 1, 0 };
        ArmSmmu4KProgramResult pr{};
        CHECK(ArmSmmu4KProgramDisabledContext(&io, 0, &ctx, 4, &pr) == ArmSmmu4KSuccess);
        ArmSmmu4KStream routes[2] = { {0, 0}, {1, 1} };
        ArmSmmu4KStreamState sstate{};
        ArmSmmu4KStreamResult sres{};
        CHECK(ArmSmmu4KAttachStreams(&io, &sstate, routes, 2, 0, &ctx, &sres) == ArmSmmu4KSuccess);

        NativeAdrenoVm vm;
        NativeAdrenoVmRegion lower{ &tables, &arena, &state };
        CHECK(vm.attach(&io, &ctx, &sstate, &lower, nullptr, 1024, 4096) == kIOReturnSuccess);

        fixture.mode = Contiguous;
        fixture.next_physical = 0x40000000; /* 2 MiB aligned! */
        NativeAdrenoMemory bo2m, bo64k, bo4k;
        CHECK(bo2m.allocate(0x200000, 40, true, 0x200000) == kIOReturnSuccess);
        CHECK(bo64k.allocate(0x10000, 40, true, 0x10000) == kIOReturnSuccess);
        CHECK(bo4k.allocate(0x1000, 40, true, 0x1000) == kIOReturnSuccess);
        CHECK(bo4k.bytes() == 0x1000 && bo4k.backingBytes() == 0x4000);

        uint64_t h2m = 0, h64k = 0, h4k = 0;
        CHECK(vm.map(&bo2m, 0, 0x400000, 3, 0, 2, &h2m) == kIOReturnSuccess);
        CHECK(vm.map(&bo64k, 0, 0x800000, 3, 0, 2, &h64k) == kIOReturnSuccess);
        CHECK(vm.map(&bo4k, 0, 0x820000, 3, 0, 2, &h4k) == kIOReturnSuccess);
        CHECK(tables.backingBytes() == tables.pageCount() * 16384);

        CHECK(vm.unmap(h4k) == kIOReturnSuccess);
        CHECK(vm.unmap(h64k) == kIOReturnSuccess);
        CHECK(vm.unmap(h2m) == kIOReturnSuccess);
        CHECK(vm.detach() == kIOReturnSuccess);
        CHECK(bo4k.release() == kIOReturnSuccess && bo64k.release() == kIOReturnSuccess && bo2m.release() == kIOReturnSuccess);
        CHECK(tables.release() == kIOReturnSuccess && tables.backingBytes() == 0);
        CHECK(fixture.live.empty() && fixture.metadata.empty());
    }

    /* 6. GPU <-> DPU scanout sync: GlobalImportIndex::auditScanoutPages + RecoveryDrain + PageIndex. */
    {
        NativeAdrenoGlobalImportIndex idx;
        void *const task = reinterpret_cast<void *>(0x99);
        fixture.next_physical = 0x50000000;
        NativeAdrenoMemory surf;
        CHECK(surf.importTask(task, 0x20000000, 16384, 40, 16384) == kIOReturnSuccess);
        idx.trackMap(&surf);
        CHECK(idx.liveImports() == 1 && !idx.hasPartialAlias());

        uint64_t fake_ptes[5]{};
        for (unsigned i = 0; i < 4; ++i) fake_ptes[i] = surf.spans()[i].physical | 3u;
        fake_ptes[4] = 0;
        NativeAdrenoScanoutSurface key{ surf.spans()[0].physical, surf.spans()[2].physical, surf.spans()[3].physical, 0x100000u, 4u, 77u };
        CHECK(idx.auditScanoutPages(key, fake_ptes) == NativeAdrenoScanoutDisjoint);
        CHECK(idx.auditScanoutPages(key, fake_ptes) == NativeAdrenoScanoutCached);

        /* Partial sub-range alias invalidates proof cache and detects Mixed! */
        fixture.next_physical = surf.spans()[1].physical;
        NativeAdrenoMemory partial;
        CHECK(partial.importTask(task, 0x21000000, 4096, 40, 4096) == kIOReturnSuccess);
        idx.trackMap(&partial);
        CHECK(idx.hasPartialAlias() && !idx.scanoutProofCached(77u));
        CHECK(idx.auditScanoutPages(key, fake_ptes) == NativeAdrenoScanoutMixed);

        native_adreno_scanout::PageIndex pidx;
        CHECK(pidx.build(key, fake_ptes));
        CHECK(pidx.overlaps(partial.spans(), partial.spanCount(), 0, 4096));

        idx.trackUnmap(&partial);
        idx.trackUnmap(&surf);
        CHECK(idx.liveImports() == 0 && !idx.hasPartialAlias());
        CHECK(partial.release() == kIOReturnSuccess && surf.release() == kIOReturnSuccess);

        native_adreno_scanout::RecoveryDrain drain{};
        CHECK(drain.ready(0, 10, 10));
        CHECK(!drain.ready(1, 20, 15));
        CHECK(drain.ready(1, 25, 20));
    }

    /* 7. Kernel "UBW0" anchor unpair + "UBWC" kIOReturnNoResources + in-place "UBW4" unpair before busy guard. */
    {
        reset_mmio();
        const ArmSmmu4KIo io{ g_mmio, SMMU_BYTES, rd32, rd64, wr32, wr64, bar };
        NativeAdrenoTablePages tables;
        ArmSmmu4KLiveArena arena{};
        ArmSmmu4KLiveState state{};
        ArmSmmu4KLiveVisibility vis{};
        CHECK(NativeAdrenoPrepareSmmuMemory(&tables, 44, 40, 0, UINT64_C(1) << 40, 0, size_t((UINT64_C(1) << 40) / 4096), &arena, &state, &vis) == kIOReturnSuccess);
        ArmSmmu4KContextConfig ctx{ &arena.config, nullptr, &state.tables, nullptr, 0x4c017e18u, 0x1433u, 0x12, 1, 1, 1, 0 };
        ArmSmmu4KProgramResult pr{};
        CHECK(ArmSmmu4KProgramDisabledContext(&io, 0, &ctx, 4, &pr) == ArmSmmu4KSuccess);
        ArmSmmu4KStream routes[2] = { {0, 0}, {1, 1} };
        ArmSmmu4KStreamState sstate{};
        ArmSmmu4KStreamResult sres{};
        CHECK(ArmSmmu4KAttachStreams(&io, &sstate, routes, 2, 0, &ctx, &sres) == ArmSmmu4KSuccess);

        NativeAdrenoVm vm;
        NativeAdrenoVmRegion lower{ &tables, &arena, &state };
        CHECK(vm.attach(&io, &ctx, &sstate, &lower, nullptr, 1024, 4096) == kIOReturnSuccess);

        static uint32_t ring_buf[2048]{}, fence_buf[256]{}, cp_rptr = 0;
        NativeAdrenoRingIo rio{ nullptr,
            [](void *, uint32_t, uint32_t) { return 0; },
            [](void *, uint32_t reg, uint32_t *v) { *v = (reg == 0x0806) ? cp_rptr : 0u; return 0; },
            [](void *) { return 0; }, nullptr, nullptr };
        NativeAdrenoRingCache rcache{ nullptr,
            [](void *, const volatile uint32_t *, size_t) { return 0; },
            [](void *, volatile uint32_t *, size_t) { return 0; } };
        NativeAdrenoRing ring;
        CHECK(ring.attach(&rio, &rcache, ring_buf, sizeof(ring_buf), 0x100000, fence_buf, sizeof(fence_buf), 0x108000) == kIOReturnSuccess);
        NativeAdrenoSubmit submit;
        CHECK(submit.attach(&vm, &ring) == kIOReturnSuccess);

        NativeAdrenoUserClient client;
        CHECK(client.open(NativeAdrenoAbiVersion, &vm, &submit, &ring, 44, 40) == kIOReturnSuccess);

        void *const task = reinterpret_cast<void *>(0x77);
        fixture.mode = Contiguous;
        fixture.next_physical = 0x60000000;
        NativeAdrenoAbiBoImport impReq{};
        NativeAdrenoAbiBoAllocReply anchorRep{}, compRep{}, ubw4Rep{}, ownedRep{};
        impReq.address = 0x30000000; impReq.bytes = 16384;
        CHECK(client.importBo(&impReq, task, &anchorRep) == kIOReturnSuccess);
        const uint64_t anchor_pa = 0x60000000;

        fixture.next_physical = 0x61000000;
        impReq.address = 0x31000000; impReq.bytes = 16384;
        CHECK(client.importBo(&impReq, task, &compRep) == kIOReturnSuccess);

        fixture.next_physical = 0x62000000;
        impReq.address = 0x32000000; impReq.bytes = 16384;
        CHECK(client.importBo(&impReq, task, &ubw4Rep) == kIOReturnSuccess);
        const uint64_t ubw4_pa = 0x62000000;

        NativeAdrenoAbiBoAlloc ownedReq{ 16384, 12, 0 };
        CHECK(client.allocBo(&ownedReq, &ownedRep) == kIOReturnSuccess);

        /* Set normal user metadata on anchor first to prove "UBW0" never corrupts normal metadata. */
        NativeAdrenoAbiMetadata meta{}, outMeta{};
        meta.handle = anchorRep.handle; meta.bytes = 4; std::memcpy(meta.text, "NORM", 4);
        CHECK(client.setMetadata(&meta) == kIOReturnSuccess);

        /* Pair companion via "UBWC"; verify kIOReturnNoResources when companion registry is full. */
        g_ubwc_ready = true;
        g_companion_note_ok = false;
        NativeAdrenoAbiMetadata pairMeta{};
        pairMeta.handle = anchorRep.handle; pairMeta.bytes = 28;
        std::memcpy(pairMeta.text, "UBWC", 4);
        std::memcpy(pairMeta.text + 4, &compRep.handle, sizeof(compRep.handle));
        static constexpr uint32_t ubwc_dims[4] = { 4096u, 1024u, 64u, 16384u };
        std::memcpy(pairMeta.text + 12, ubwc_dims, sizeof(ubwc_dims));
        CHECK(client.setMetadata(&pairMeta) == kIOReturnNoResources);

        g_companion_note_ok = true;
        g_last_companion_anchor = 0; g_last_companion_desc = nullptr;
        CHECK(client.setMetadata(&pairMeta) == kIOReturnSuccess);
        CHECK(g_last_companion_anchor == anchor_pa && g_last_companion_desc != nullptr);

        /* "UBW0" exact 4-byte wire format on anchor BO calls native_adreno_clear_ubwc_by_anchor(anchor_pa). */
        g_last_cleared_anchor = 0; g_cleared_anchor_calls = 0;
        NativeAdrenoAbiMetadata unpair{};
        unpair.handle = anchorRep.handle; unpair.bytes = 4; unpair.reserved = 0;
        std::memcpy(unpair.text, "UBW0", 4);
        CHECK(client.setMetadata(&unpair) == kIOReturnSuccess);
        CHECK(g_cleared_anchor_calls == 1 && g_last_cleared_anchor == anchor_pa);

        /* Idempotent repeat call & works cleanly even when g_ubwc_ready == false. */
        g_ubwc_ready = false;
        CHECK(client.setMetadata(&unpair) == kIOReturnSuccess);
        CHECK(g_cleared_anchor_calls == 2 && g_last_cleared_anchor == anchor_pa);

        /* Anchor normal metadata ("NORM") and companion metadata ("UBWC") are completely preserved! */
        NativeAdrenoAbiMetadata getReq{ anchorRep.handle, NativeAdrenoAbiMetadataBytes, 0, {} };
        CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess &&
              outMeta.bytes == 4 && std::memcmp(outMeta.text, "NORM", 4) == 0);
        getReq.handle = compRep.handle;
        CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess &&
              outMeta.bytes == 4 && std::memcmp(outMeta.text, "UBWC", 4) == 0);

        /* In-place "UBW4" anchor BO can ALSO be unpaired cleanly via "UBW0" (runs BEFORE the UBW4 busy guard). */
        g_ubwc_ready = true;
        NativeAdrenoAbiMetadata ubw4Meta{};
        ubw4Meta.handle = ubw4Rep.handle; ubw4Meta.bytes = 20;
        std::memcpy(ubw4Meta.text, "UBW4", 4);
        std::memcpy(ubw4Meta.text + 4, ubwc_dims, sizeof(ubwc_dims));
        CHECK(client.setMetadata(&ubw4Meta) == kIOReturnSuccess && g_last_ubw4_pa == ubw4_pa);
        unpair.handle = ubw4Rep.handle;
        g_last_cleared_ubw4_pa = 0;
        CHECK(client.setMetadata(&unpair) == kIOReturnSuccess);
        CHECK(g_cleared_anchor_calls == 2 && g_last_cleared_ubw4_pa == ubw4_pa);
        getReq.handle = ubw4Rep.handle;
        CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0);
        g_last_cleared_ubw4_pa = 0;
        CHECK(client.setMetadata(&unpair) == kIOReturnSuccess);
        CHECK(g_last_cleared_ubw4_pa == 0 && g_cleared_anchor_calls == 3);

        /* Refusals: non-imported (owned) BO and invalid handle fail with kIOReturnBadArgument without calling hook. */
        unpair.handle = ownedRep.handle;
        CHECK(client.setMetadata(&unpair) == kIOReturnBadArgument && g_cleared_anchor_calls == 3);
        unpair.handle = 999999;
        CHECK(client.setMetadata(&unpair) == kIOReturnBadArgument && g_cleared_anchor_calls == 3);

        /* Companion freeBo() still cleanly calls native_adreno_clear_ubwc_by_companion() (idempotent). */
        g_cleared_companion_calls = 0; g_last_cleared_companion = nullptr;
        NativeAdrenoAbiBoFree freeReq{ compRep.handle };
        CHECK(client.freeBo(&freeReq) == kIOReturnSuccess);
        CHECK(g_cleared_companion_calls == 1 && g_last_cleared_companion != nullptr);

        /* 8. P3/P4 query flags (512 & 4096, bits 10..11 left untouched) + "UBWP" / "UBWR" / "UBWI" state protocol. */
        {
            static_assert(NativeAdrenoParamsScanoutCancelReturn == 512, "bit 9");
            static_assert(NativeAdrenoParamsUbwcCompanionState == 4096, "bit 12");
            static_assert(sizeof(NativeAdrenoAbiMetadata) == 80, "ABI metadata size unchanged");
            NativeAdrenoAbiParams qp{};
            /* M6: protocol support bit 4096 follows state_ready(), NOT live dpu_ubwc_ready(). */
            g_ubwc_state_ready = false;
            g_ubwc_ready = true;
            CHECK(client.query(&qp) == kIOReturnSuccess);
            CHECK((qp.flags & NativeAdrenoParamsScanoutCancelReturn) != 0);
            CHECK((qp.flags & NativeAdrenoParamsUbwcCompanionState) == 0);
            CHECK((qp.flags & (1024u | 2048u)) == 0);

            g_ubwc_state_ready = true;
            g_ubwc_ready = false;
            CHECK(client.query(&qp) == kIOReturnSuccess);
            CHECK((qp.flags & NativeAdrenoParamsScanoutCancelReturn) != 0);
            CHECK((qp.flags & NativeAdrenoParamsUbwcCompanionState) != 0);
            CHECK((qp.flags & (1024u | 2048u)) == 0);
            g_ubwc_ready = true;
            CHECK(client.query(&qp) == kIOReturnSuccess);
            CHECK((qp.flags & NativeAdrenoParamsUbwcCompanionState) != 0);
            CHECK((qp.flags & (1024u | 2048u)) == 0);

            g_ubwc_state.clear();
            g_pending_note_ok = true;
            fixture.next_physical = 0x64000000;
            impReq.address = 0x34000000; impReq.bytes = 16384;
            NativeAdrenoAbiBoAllocReply pAnchor{}, pComp1{}, pComp2{}, pSmall{};
            CHECK(client.importBo(&impReq, task, &pAnchor) == kIOReturnSuccess);
            fixture.next_physical = 0x65000000;
            impReq.address = 0x35000000; impReq.bytes = 16384;
            CHECK(client.importBo(&impReq, task, &pComp1) == kIOReturnSuccess);
            fixture.next_physical = 0x66000000;
            impReq.address = 0x36000000; impReq.bytes = 16384;
            CHECK(client.importBo(&impReq, task, &pComp2) == kIOReturnSuccess);
            fixture.next_physical = 0x67000000;
            impReq.address = 0x37000000; impReq.bytes = 4096;
            CHECK(client.importBo(&impReq, task, &pSmall) == kIOReturnSuccess);

            /* Alias import sharing pAnchor PA (for same-PA rejection). */
            NativeAdrenoAbiBoAllocReply pSamePa{};
            fixture.next_physical = 0x64000000;
            impReq.address = 0x38000000; impReq.bytes = 16384;
            CHECK(client.importBo(&impReq, task, &pSamePa) == kIOReturnSuccess);

            /* Read-only companion import (for readOnly rejection). */
            NativeAdrenoAbiBoAllocReply pReadOnly{};
            fixture.next_physical = 0x68000000;
            fixture.write_protected_imports = true;
            impReq.address = 0x39000000; impReq.bytes = 16384;
            CHECK(client.importBo(&impReq, task, &pReadOnly) == kIOReturnSuccess);
            fixture.write_protected_imports = false;

            auto makeUbwp = [](uint64_t anchor, uint64_t comp, uint32_t bytes, uint64_t gen) {
                NativeAdrenoAbiMetadata m{};
                m.handle = anchor; m.bytes = 36u;
                std::memcpy(m.text, "UBWP", 4);
                std::memcpy(m.text + 4, &comp, sizeof(comp));
                const uint32_t dims[4] = { ubwc_dims[0], ubwc_dims[1], ubwc_dims[2], bytes };
                std::memcpy(m.text + 12, dims, sizeof(dims));
                std::memcpy(m.text + 28, &gen, sizeof(gen));
                return m;
            };
            auto makeUbwTag = [](const char tag[4], uint64_t anchor, uint64_t gen) {
                NativeAdrenoAbiMetadata m{};
                m.handle = anchor; m.bytes = 12u;
                std::memcpy(m.text, tag, 4);
                std::memcpy(m.text + 4, &gen, sizeof(gen));
                return m;
            };

            /* UBWP validation failures. */
            auto badZeroGen = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 0u);
            CHECK(client.setMetadata(&badZeroGen) == kIOReturnBadArgument);
            auto badSelf = makeUbwp(pAnchor.handle, pAnchor.handle, 16384u, 1u);
            CHECK(client.setMetadata(&badSelf) == kIOReturnBadArgument);
            auto badSamePa = makeUbwp(pAnchor.handle, pSamePa.handle, 16384u, 1u);
            CHECK(client.setMetadata(&badSamePa) == kIOReturnBadArgument);
            auto badRo = makeUbwp(pAnchor.handle, pReadOnly.handle, 16384u, 1u);
            CHECK(client.setMetadata(&badRo) == kIOReturnBadArgument);
            auto badSmall = makeUbwp(pAnchor.handle, pSmall.handle, 16384u, 1u);
            CHECK(client.setMetadata(&badSmall) == kIOReturnBadArgument);
            auto noPixelRow = makeUbwp(pAnchor.handle, pComp1.handle, 4096u, 1u);
            CHECK(client.setMetadata(&noPixelRow) == kIOReturnNoResources);
            auto badOwned = makeUbwp(ownedRep.handle, pComp1.handle, 16384u, 1u);
            CHECK(client.setMetadata(&badOwned) == kIOReturnBadArgument);
            CHECK(g_ubwc_state.empty());

            g_ubwc_ready = false;
            auto ubwp1 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 11u);
            CHECK(client.setMetadata(&ubwp1) == kIOReturnUnsupported);
            g_ubwc_ready = true;
            g_pending_note_ok = false;
            CHECK(client.setMetadata(&ubwp1) == kIOReturnNoResources);
            g_pending_note_ok = true;

            /* Set normal metadata on anchor and pair comp1 as pending gen=11. */
            meta = {}; meta.handle = pAnchor.handle; meta.bytes = 4u; std::memcpy(meta.text, "ANCH", 4);
            CHECK(client.setMetadata(&meta) == kIOReturnSuccess);
            CHECK(client.setMetadata(&ubwp1) == kIOReturnSuccess);
            CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 11u && !g_ubwc_state[0].ready);
            getReq.handle = pComp1.handle;
            CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 12u &&
                  std::memcmp(outMeta.text, "UBWP", 4) == 0);
            /* Ordinary setMetadata on pending companion is refused with kIOReturnBusy. */
            NativeAdrenoAbiMetadata clobber{};
            clobber.handle = pComp1.handle; clobber.bytes = 4u; std::memcpy(clobber.text, "NOPE", 4);
            CHECK(client.setMetadata(&clobber) == kIOReturnBusy);

            /* UBWR validation + stale gen vs matching gen commit. */
            auto ubwr0 = makeUbwTag("UBWR", pAnchor.handle, 0u);
            CHECK(client.setMetadata(&ubwr0) == kIOReturnBadArgument);
            auto ubwrOwned = makeUbwTag("UBWR", ownedRep.handle, 11u);
            CHECK(client.setMetadata(&ubwrOwned) == kIOReturnBadArgument);
            auto ubwrStale = makeUbwTag("UBWR", pAnchor.handle, 10u);
            CHECK(client.setMetadata(&ubwrStale) == kIOReturnNotFound);
            CHECK(!g_ubwc_state[0].ready);
            auto ubwrOk = makeUbwTag("UBWR", pAnchor.handle, 11u);
            g_ubwc_ready = false;
            CHECK(client.setMetadata(&ubwrOk) == kIOReturnUnsupported);
            g_ubwc_ready = true;
            CHECK(client.setMetadata(&ubwrOk) == kIOReturnSuccess);
            CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 11u && g_ubwc_state[0].ready);

            /* Replace with successor comp2 gen=12; stale UBWI(gen=11) MUST fail and keep comp2 intact. */
            auto ubwp2 = makeUbwp(pAnchor.handle, pComp2.handle, 16384u, 12u);
            CHECK(client.setMetadata(&ubwp2) == kIOReturnSuccess);
            CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 12u && !g_ubwc_state[0].ready);
            getReq.handle = pComp1.handle;
            CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
            auto ubwi0 = makeUbwTag("UBWI", pAnchor.handle, 0u);
            CHECK(client.setMetadata(&ubwi0) == kIOReturnBadArgument);
            auto ubwiOwned = makeUbwTag("UBWI", ownedRep.handle, 12u);
            CHECK(client.setMetadata(&ubwiOwned) == kIOReturnBadArgument);
            auto ubwiStale = makeUbwTag("UBWI", pAnchor.handle, 11u);
            CHECK(client.setMetadata(&ubwiStale) == kIOReturnNotFound);
            CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 12u && !g_ubwc_state[0].ready);
            getReq.handle = pComp2.handle;
            CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 12u);

            /* Matching UBWI(gen=12) works even when g_ubwc_ready == false and clears comp2 metadata. */
            g_ubwc_ready = false;
            auto ubwiOk = makeUbwTag("UBWI", pAnchor.handle, 12u);
            CHECK(client.setMetadata(&ubwiOk) == kIOReturnSuccess);
            CHECK(g_ubwc_state.empty());
            getReq.handle = pComp2.handle;
            CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
            /* Anchor normal metadata remains untouched. */
            getReq.handle = pAnchor.handle;
            CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 4u &&
                  std::memcmp(outMeta.text, "ANCH", 4) == 0);

            /* M6: Older DPU (state_ready=false, dpu_ubwc_ready=true) refuses UBWP/UBWR/UBWI cleanly. */
            g_ubwc_state_ready = false;
            g_ubwc_ready = true;
            auto ubwpOld = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 20u);
            auto ubwrOld = makeUbwTag("UBWR", pAnchor.handle, 20u);
            auto ubwiOld = makeUbwTag("UBWI", pAnchor.handle, 20u);
            CHECK(client.setMetadata(&ubwpOld) == kIOReturnUnsupported);
            CHECK(client.setMetadata(&ubwrOld) == kIOReturnUnsupported);
            CHECK(client.setMetadata(&ubwiOld) == kIOReturnUnsupported);
            g_ubwc_state_ready = true;

            /* m3: Malformed lengths for ALL reserved metadata magics are rejected before generic fallback. */
            auto checkBadLen = [&](const char tag[4], uint32_t badLen) {
                NativeAdrenoAbiMetadata m{};
                m.handle = pAnchor.handle;
                m.bytes = badLen;
                std::memcpy(m.text, tag, 4);
                CHECK(client.setMetadata(&m) == kIOReturnBadArgument);
            };
            checkBadLen("UBWP", 35u);
            checkBadLen("UBWP", 12u);
            checkBadLen("UBWR", 11u);
            checkBadLen("UBWR", 13u);
            checkBadLen("UBWI", 11u);
            checkBadLen("UBWI", 13u);
            checkBadLen("UBWC", 27u);
            checkBadLen("DPUQ", 5u);
            checkBadLen("UBW0", 5u);
            checkBadLen("UBW4", 19u);

            /* B3: Same-gen (gen=1) cross-client collision + same-owner gen reuse with different backing. */
            {
                NativeAdrenoUserClient clientB;
                CHECK(clientB.open(NativeAdrenoAbiVersion, &vm, &submit, &ring, 44, 40) == kIOReturnSuccess);
                CHECK(clientB.setScope(NativeAdrenoQueueRange, 0, 0) == kIOReturnSuccess);
                NativeAdrenoAbiBoAllocReply bAnchor{}, bComp{};
                fixture.next_physical = 0x64000000; /* same anchor PA as pAnchor */
                impReq.address = 0x3a000000; impReq.bytes = 16384;
                CHECK(clientB.importBo(&impReq, task, &bAnchor) == kIOReturnSuccess);
                fixture.next_physical = 0x69000000;
                impReq.address = 0x3b000000; impReq.bytes = 16384;
                CHECK(clientB.importBo(&impReq, task, &bComp) == kIOReturnSuccess);

                auto aPair = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 1u);
                CHECK(client.setMetadata(&aPair) == kIOReturnSuccess);
                CHECK(g_ubwc_state.size() == 1u && !g_ubwc_state[0].ready);

                /* Same-owner gen=1 reuse with a different companion descriptor is rejected. */
                auto aReuse = makeUbwp(pAnchor.handle, pComp2.handle, 16384u, 1u);
                CHECK(client.setMetadata(&aReuse) == kIOReturnBadArgument);

                /* Client B cannot hijack or overwrite A's active gen=1 pair. */
                auto bPair = makeUbwp(bAnchor.handle, bComp.handle, 16384u, 1u);
                CHECK(clientB.setMetadata(&bPair) == kIOReturnNoResources);
                g_owned_commit_calls = 0; g_owned_invalidate_calls = 0;
                auto bCommit = makeUbwTag("UBWR", bAnchor.handle, 1u);
                auto bInval = makeUbwTag("UBWI", bAnchor.handle, 1u);
                CHECK(clientB.setMetadata(&bCommit) == kIOReturnNotFound && g_owned_commit_calls == 0);
                CHECK(clientB.setMetadata(&bInval) == kIOReturnNotFound && g_owned_invalidate_calls == 0);
                CHECK(g_ubwc_state.size() == 1u && !g_ubwc_state[0].ready);

                /* After A invalidates gen=1 and B pairs gen=1, A's stale UBWR/UBWI(gen=1) cannot touch B. */
                auto aInval = makeUbwTag("UBWI", pAnchor.handle, 1u);
                auto aCommit = makeUbwTag("UBWR", pAnchor.handle, 1u);
                CHECK(client.setMetadata(&aInval) == kIOReturnSuccess && g_ubwc_state.empty());
                CHECK(clientB.setMetadata(&bPair) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                g_owned_commit_calls = 0; g_owned_invalidate_calls = 0;
                CHECK(client.setMetadata(&aCommit) == kIOReturnNotFound && g_owned_commit_calls == 0);
                CHECK(client.setMetadata(&aInval) == kIOReturnNotFound && g_owned_invalidate_calls == 0);
                CHECK(g_ubwc_state.size() == 1u && !g_ubwc_state[0].ready);
                CHECK(clientB.setMetadata(&bCommit) == kIOReturnSuccess && g_ubwc_state[0].ready);
                CHECK(clientB.setMetadata(&bInval) == kIOReturnSuccess && g_ubwc_state.empty());

                /* R2 M8: B (no local pair on anchor X) sends UBW0 -> A's owned pair survives; A's UBWI then succeeds
                 * and clears A's local companion metadata. */
                auto aPair2 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 2u);
                CHECK(client.setMetadata(&aPair2) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                NativeAdrenoAbiMetadata bUbw0{};
                bUbw0.handle = bAnchor.handle; bUbw0.bytes = 4u; std::memcpy(bUbw0.text, "UBW0", 4);
                g_cleared_anchor_calls = 0;
                CHECK(clientB.setMetadata(&bUbw0) == kIOReturnSuccess && g_cleared_anchor_calls == 1u);
                CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 2u && g_ubwc_state[0].owner != 0u);
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 12u &&
                      std::memcmp(outMeta.text, "UBWP", 4) == 0);
                auto aInval2 = makeUbwTag("UBWI", pAnchor.handle, 2u);
                CHECK(client.setMetadata(&aInval2) == kIOReturnSuccess && g_ubwc_state.empty());
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);

                /* R2 M8: a failed owned invalidation (registry entry already gone) reconciles local state only and
                 * never falls through to an anchor-wide removal that would erase another owner's successor. */
                auto aPair3 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 3u);
                CHECK(client.setMetadata(&aPair3) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                g_ubwc_state.clear();                          /* registry lost A's entry (e.g. DPU reset) */
                const TestUbwcStateEntry successor{999u, 0x64000000u, reinterpret_cast<void *>(0x1234), 0x77000000u,
                    ubwc_dims[3], ubwc_dims[0], ubwc_dims[1], ubwc_dims[2], 7u, true};
                g_ubwc_state.push_back(successor);
                g_cleared_anchor_calls = 0; g_cleared_companion_calls = 0;
                auto aInval3 = makeUbwTag("UBWI", pAnchor.handle, 3u);
                CHECK(client.setMetadata(&aInval3) == kIOReturnNotFound);
                CHECK(g_cleared_anchor_calls == 0u && g_cleared_companion_calls == 0u);
                CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].owner == 999u);
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                /* Same failed-invalidate path through UBW0 on an owned pair: no anchor-wide fallback. */
                auto aPair4 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 4u);
                g_ubwc_state.clear();
                CHECK(client.setMetadata(&aPair4) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                g_ubwc_state.clear();
                g_ubwc_state.push_back(successor);
                NativeAdrenoAbiMetadata aUbw0{};
                aUbw0.handle = pAnchor.handle; aUbw0.bytes = 4u; std::memcpy(aUbw0.text, "UBW0", 4);
                g_cleared_anchor_calls = 0;
                CHECK(client.setMetadata(&aUbw0) == kIOReturnSuccess && g_cleared_anchor_calls == 0u);
                CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].owner == 999u);
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                g_ubwc_state.clear();

                /* Legacy ownerId == 0 "UBWC" pair is still removed by UBW0. */
                NativeAdrenoAbiMetadata legacy{};
                legacy.handle = pAnchor.handle; legacy.bytes = 28u;
                std::memcpy(legacy.text, "UBWC", 4);
                std::memcpy(legacy.text + 4, &pComp1.handle, sizeof(pComp1.handle));
                std::memcpy(legacy.text + 12, ubwc_dims, sizeof(ubwc_dims));
                CHECK(client.setMetadata(&legacy) == kIOReturnSuccess && g_ubwc_state.size() == 1u && g_ubwc_state[0].owner == 0u);
                CHECK(client.setMetadata(&aUbw0) == kIOReturnSuccess && g_ubwc_state.empty());

                CHECK(clientB.releaseAll(nullptr, 0) == kIOReturnBadArgument);
                NativeAdrenoRingClock clkB{ nullptr, [](void *) -> uint64_t { return 0; }, nullptr };
                CHECK(clientB.releaseAll(&clkB, 1000) == kIOReturnSuccess);
            }

            /* M8: (1) UBW0 clears companion metadata + registry, (2) anchor-first freeBo clears companion metadata + registry,
             * (3) companion-first freeBo clears anchor pairing fields + registry. */
            {
                auto pUbw0 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 30u);
                CHECK(client.setMetadata(&pUbw0) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                NativeAdrenoAbiMetadata u0{};
                u0.handle = pAnchor.handle; u0.bytes = 4u; std::memcpy(u0.text, "UBW0", 4);
                CHECK(client.setMetadata(&u0) == kIOReturnSuccess && g_ubwc_state.empty());
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);

                /* Anchor-first freeBo(). */
                NativeAdrenoAbiBoAllocReply tmpAnchor{};
                fixture.next_physical = 0x6a000000;
                impReq.address = 0x3c000000; impReq.bytes = 16384;
                CHECK(client.importBo(&impReq, task, &tmpAnchor) == kIOReturnSuccess);
                auto pTmp = makeUbwp(tmpAnchor.handle, pComp1.handle, 16384u, 31u);
                CHECK(client.setMetadata(&pTmp) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                NativeAdrenoAbiBoFree freeAnchor{ tmpAnchor.handle };
                CHECK(client.freeBo(&freeAnchor) == kIOReturnSuccess && g_ubwc_state.empty());
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);

                /* Companion-first freeBo() clears anchor fields so subsequent UBWR/UBWI hit zero hook calls. */
                auto ubwp3 = makeUbwp(pAnchor.handle, pComp2.handle, 16384u, 13u);
                CHECK(client.setMetadata(&ubwp3) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                g_owned_invalidate_calls = 0;
                NativeAdrenoAbiBoFree freeComp2{ pComp2.handle };
                CHECK(client.freeBo(&freeComp2) == kIOReturnSuccess);
                CHECK(g_owned_invalidate_calls == 1u && g_ubwc_state.empty());
                g_owned_commit_calls = 0; g_owned_invalidate_calls = 0;
                auto afterCommit = makeUbwTag("UBWR", pAnchor.handle, 13u);
                auto afterInval = makeUbwTag("UBWI", pAnchor.handle, 13u);
                CHECK(client.setMetadata(&afterCommit) == kIOReturnNotFound && g_owned_commit_calls == 0);
                CHECK(client.setMetadata(&afterInval) == kIOReturnNotFound && g_owned_invalidate_calls == 0);
            }

            /* R3 M8: same-client duplicate anchor aliases. H1 (pAnchor) and H2 (pSamePa) import the same anchor PA. */
            {
                NativeAdrenoAbiBoAllocReply c2{};
                fixture.next_physical = 0x6b000000;
                impReq.address = 0x3d000000; impReq.bytes = 16384;
                CHECK(client.importBo(&impReq, task, &c2) == kIOReturnSuccess);
                g_ubwc_state.clear();
                auto h1c1 = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 40u);
                CHECK(client.setMetadata(&h1c1) == kIOReturnSuccess && g_ubwc_state.size() == 1u);
                /* Second alias handle is refused before the registry hook runs (no displacement of H1's pair). */
                auto h2c2 = makeUbwp(pSamePa.handle, c2.handle, 16384u, 41u);
                CHECK(client.setMetadata(&h2c2) == kIOReturnBusy);
                NativeAdrenoAbiMetadata h2legacy{};
                h2legacy.handle = pSamePa.handle; h2legacy.bytes = 28u;
                std::memcpy(h2legacy.text, "UBWC", 4);
                std::memcpy(h2legacy.text + 4, &c2.handle, sizeof(c2.handle));
                std::memcpy(h2legacy.text + 12, ubwc_dims, sizeof(ubwc_dims));
                CHECK(client.setMetadata(&h2legacy) == kIOReturnBusy);
                CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 40u && !g_ubwc_state[0].ready);
                getReq.handle = c2.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 12u &&
                      std::memcmp(outMeta.text, "UBWP", 4) == 0);
                /* H1's pair stays valid: commit succeeds. */
                auto h1commit = makeUbwTag("UBWR", pAnchor.handle, 40u);
                CHECK(client.setMetadata(&h1commit) == kIOReturnSuccess && g_ubwc_state[0].ready);
                /* After H1 is unpaired, H2 registers cleanly and C1 is reusable. */
                auto h1inval = makeUbwTag("UBWI", pAnchor.handle, 40u);
                CHECK(client.setMetadata(&h1inval) == kIOReturnSuccess && g_ubwc_state.empty());
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                CHECK(client.setMetadata(&h2c2) == kIOReturnSuccess && g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 41u);
                CHECK(client.setMetadata(&h1c1) == kIOReturnBusy); /* H1 is now the second alias */
                auto h2c1 = makeUbwp(pSamePa.handle, pComp1.handle, 16384u, 42u);
                CHECK(client.setMetadata(&h2c1) == kIOReturnSuccess && g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 42u);
                getReq.handle = c2.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 12u);
                auto h2inval = makeUbwTag("UBWI", pSamePa.handle, 42u);
                CHECK(client.setMetadata(&h2inval) == kIOReturnSuccess && g_ubwc_state.empty());
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess && outMeta.bytes == 0u);
                NativeAdrenoAbiBoFree freeC2{ c2.handle };
                CHECK(client.freeBo(&freeC2) == kIOReturnSuccess);
            }

            /* 9. Read-only 28-byte "UBWQ" companion-readiness query (M13-A cross-process verification). */
            {
                auto makeUbwq = [](uint64_t anchor, uint64_t comp) {
                    NativeAdrenoAbiMetadata m{};
                    m.handle = anchor; m.bytes = 28u;
                    std::memcpy(m.text, "UBWQ", 4);
                    std::memcpy(m.text + 4, &comp, sizeof(comp));
                    std::memcpy(m.text + 12, ubwc_dims, sizeof(ubwc_dims));
                    return m;
                };

                /* Malformed lengths rejected before generic storage fallback. */
                checkBadLen("UBWQ", 4u);
                checkBadLen("UBWQ", 12u);
                checkBadLen("UBWQ", 27u);
                checkBadLen("UBWQ", 29u);

                /* Validation failures: non-imported anchor/comp, self, same-PA, oversized meta[3]. */
                g_ubwc_state_ready = true;
                g_ubwc_ready = true;
                auto qOwnedAnchor = makeUbwq(ownedRep.handle, pComp1.handle);
                CHECK(client.setMetadata(&qOwnedAnchor) == kIOReturnBadArgument);
                auto qOwnedComp = makeUbwq(pAnchor.handle, ownedRep.handle);
                CHECK(client.setMetadata(&qOwnedComp) == kIOReturnBadArgument);
                auto qSelf = makeUbwq(pAnchor.handle, pAnchor.handle);
                CHECK(client.setMetadata(&qSelf) == kIOReturnBadArgument);
                auto qSamePa = makeUbwq(pAnchor.handle, pSamePa.handle);
                CHECK(client.setMetadata(&qSamePa) == kIOReturnBadArgument);
                auto qOversized = makeUbwq(pAnchor.handle, pSmall.handle);
                CHECK(client.setMetadata(&qOversized) == kIOReturnBadArgument);
                auto qMissingComp = makeUbwq(pAnchor.handle, 999999u);
                CHECK(client.setMetadata(&qMissingComp) == kIOReturnBadArgument);

                /* Capability / DPU readiness gates -> kIOReturnUnsupported. */
                auto qGoodA = makeUbwq(pAnchor.handle, pComp1.handle);
                g_ubwc_state_ready = false; g_ubwc_ready = true;
                CHECK(client.setMetadata(&qGoodA) == kIOReturnUnsupported);
                g_ubwc_state_ready = true; g_ubwc_ready = false;
                CHECK(client.setMetadata(&qGoodA) == kIOReturnUnsupported);
                g_ubwc_ready = true;

                /* Client A registers Pending companion (UBWP) -> UBWQ must return NotFound before UBWR. */
                g_ubwc_state.clear();
                auto qPairA = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 50u);
                CHECK(client.setMetadata(&qPairA) == kIOReturnSuccess);
                CHECK(client.setMetadata(&qGoodA) == kIOReturnNotFound);

                /* Second client (Client B, e.g. WindowServer) imports anchor + read-only companion BO + wrong-PA RO BO. */
                NativeAdrenoUserClient clientB;
                CHECK(clientB.open(NativeAdrenoAbiVersion, &vm, &submit, &ring, 44, 40) == kIOReturnSuccess);
                CHECK(clientB.setScope(NativeAdrenoQueueRange, 0, 0) == kIOReturnSuccess);
                NativeAdrenoAbiBoAllocReply bAnchor{}, bCompRo{}, bWrongCompRo{};
                fixture.next_physical = 0x64000000; /* pAnchor PA */
                impReq.address = 0x3e000000; impReq.bytes = 16384;
                CHECK(clientB.importBo(&impReq, task, &bAnchor) == kIOReturnSuccess);

                /* write_protected_imports fails the initial InOut prepare() after advancing fixture.next_physical by
                 * (2*bytes + 0x10000), then retries Out (read-only) at the advanced address; pre-offset so bCompRo
                 * lands at the exact physical address of pComp1. */
                fixture.write_protected_imports = true;
                const uint64_t comp1Pa = client.memoryOf(pComp1.handle)->spans()[0].physical;
                fixture.next_physical = comp1Pa - (2u * 16384u + 0x10000u);
                impReq.address = 0x3f000000; impReq.bytes = 16384;
                CHECK(clientB.importBo(&impReq, task, &bCompRo) == kIOReturnSuccess);
                CHECK(clientB.memoryOf(bCompRo.handle) && clientB.memoryOf(bCompRo.handle)->readOnly());
                CHECK(clientB.memoryOf(bCompRo.handle)->spans()[0].physical == comp1Pa);

                fixture.next_physical = 0x6c000000; /* different PA */
                impReq.address = 0x40000000; impReq.bytes = 16384;
                CHECK(clientB.importBo(&impReq, task, &bWrongCompRo) == kIOReturnSuccess);
                CHECK(clientB.memoryOf(bWrongCompRo.handle) && clientB.memoryOf(bWrongCompRo.handle)->readOnly());
                fixture.write_protected_imports = false;

                /* Attach user metadata on Client B's BOs to verify UBWQ mutates zero BO metadata. */
                NativeAdrenoAbiMetadata bMeta{};
                bMeta.handle = bAnchor.handle; bMeta.bytes = 4u; std::memcpy(bMeta.text, "BANC", 4);
                CHECK(clientB.setMetadata(&bMeta) == kIOReturnSuccess);
                bMeta.handle = bCompRo.handle; bMeta.bytes = 4u; std::memcpy(bMeta.text, "ROCP", 4);
                CHECK(clientB.setMetadata(&bMeta) == kIOReturnSuccess);

                /* Pending companion still NotFound from Client B with RO companion BO. */
                auto qGoodB = makeUbwq(bAnchor.handle, bCompRo.handle);
                CHECK(clientB.setMetadata(&qGoodB) == kIOReturnNotFound);

                /* Commit on Client A (UBWR) -> Client B RO UBWQ succeeds! */
                auto qCommitA = makeUbwTag("UBWR", pAnchor.handle, 50u);
                CHECK(client.setMetadata(&qCommitA) == kIOReturnSuccess);
                CHECK(clientB.setMetadata(&qGoodB) == kIOReturnSuccess);
                CHECK(client.setMetadata(&qGoodA) == kIOReturnSuccess);

                /* An identical pending registration preserves Ready. A stale generation,
                 * changed layout or legacy write cannot replace the committed entry. */
                CHECK(client.setMetadata(&qPairA) == kIOReturnSuccess);
                CHECK(clientB.setMetadata(&qGoodB) == kIOReturnSuccess);
                auto stale = makeUbwp(pAnchor.handle, pComp1.handle, 16384u, 49u);
                CHECK(client.setMetadata(&stale) == kIOReturnNoResources);
                auto changed = makeUbwp(pAnchor.handle, pComp1.handle, 8192u, 50u);
                CHECK(client.setMetadata(&changed) == kIOReturnNoResources);
                auto legacy = qGoodA;
                std::memcpy(legacy.text, "UBWC", 4);
                CHECK(client.setMetadata(&legacy) == kIOReturnNoResources);
                auto inPlace = ubw4Meta;
                inPlace.handle = pAnchor.handle;
                CHECK(client.setMetadata(&inPlace) == kIOReturnNoResources);
                CHECK(g_ubwc_state.size() == 1u && g_ubwc_state[0].gen == 50u && g_ubwc_state[0].ready);
                CHECK(clientB.setMetadata(&qGoodB) == kIOReturnSuccess);

                /* Vary each layout field separately, then try a different companion PA. */
                const uint32_t other[4] = { 8192u, 2048u, 128u, 8192u };
                for (unsigned i = 0; i < 4; ++i) {
                    auto mismatch = qGoodB;
                    std::memcpy(mismatch.text + 12 + i * sizeof(uint32_t), &other[i], sizeof(uint32_t));
                    CHECK(clientB.setMetadata(&mismatch) == kIOReturnNotFound);
                }
                auto qWrongComp = makeUbwq(bAnchor.handle, bWrongCompRo.handle);
                CHECK(clientB.setMetadata(&qWrongComp) == kIOReturnNotFound);

                /* Verify zero metadata mutation on Client A and Client B BOs. */
                getReq.handle = pAnchor.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess &&
                      outMeta.bytes == 4u && std::memcmp(outMeta.text, "ANCH", 4) == 0);
                getReq.handle = pComp1.handle;
                CHECK(client.getMetadata(&getReq, &outMeta) == kIOReturnSuccess &&
                      outMeta.bytes == 12u && std::memcmp(outMeta.text, "UBWP", 4) == 0);
                NativeAdrenoAbiMetadata bGetReq{ bAnchor.handle, NativeAdrenoAbiMetadataBytes, 0, {} };
                CHECK(clientB.getMetadata(&bGetReq, &outMeta) == kIOReturnSuccess &&
                      outMeta.bytes == 4u && std::memcmp(outMeta.text, "BANC", 4) == 0);
                bGetReq.handle = bCompRo.handle;
                CHECK(clientB.getMetadata(&bGetReq, &outMeta) == kIOReturnSuccess &&
                      outMeta.bytes == 4u && std::memcmp(outMeta.text, "ROCP", 4) == 0);

                /* After UBWI on Client A -> Client B's UBWQ returns NotFound. */
                auto qInvalA = makeUbwTag("UBWI", pAnchor.handle, 50u);
                CHECK(client.setMetadata(&qInvalA) == kIOReturnSuccess);
                CHECK(clientB.setMetadata(&qGoodB) == kIOReturnNotFound);
                CHECK(client.setMetadata(&qGoodA) == kIOReturnNotFound);

                NativeAdrenoRingClock clkB{ nullptr, [](void *) -> uint64_t { return 0; }, nullptr };
                CHECK(clientB.releaseAll(&clkB, 1000) == kIOReturnSuccess);
            }
        }

        NativeAdrenoRingClock clk{ nullptr, [](void *) -> uint64_t { return 0; }, nullptr };
        CHECK(client.releaseAll(&clk, 1000) == kIOReturnSuccess);
        CHECK(submit.detach() == kIOReturnSuccess && ring.detach() == kIOReturnSuccess && vm.detach() == kIOReturnSuccess);
        CHECK(tables.release() == kIOReturnSuccess);
        CHECK(fixture.live.empty() && fixture.imports_live == 0 && fixture.metadata.empty());
    }

    std::printf("PASS: 16 KiB CPU + 4 KiB GPU hybrid geometry, backing, system/import BOs, 16K-backed 4K SMMU tables (2M/64K/4K), GPU<->DPU scanout sync, and UBW0 anchor unpair\n");
    return 0;
}

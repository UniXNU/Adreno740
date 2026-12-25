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

extern "C" bool native_adreno_dpu_ubwc_ready(void) { return g_ubwc_ready; }
extern "C" bool native_adreno_is_dpu_scanout_surface(uint64_t pa) { return pa && pa == g_dpu_scanout_pa; }
extern "C" bool native_adreno_note_ubwc_surface(uint64_t pa, uint32_t, uint32_t, uint32_t, uint32_t) {
    g_last_ubw4_pa = pa;
    return true;
}
extern "C" bool native_adreno_note_ubwc_companion(uint64_t anchor, void *desc, uint32_t, uint32_t, uint32_t, uint32_t) {
    if (!g_companion_note_ok) return false;
    g_last_companion_anchor = anchor;
    g_last_companion_desc = desc;
    return true;
}
extern "C" void native_adreno_clear_ubwc_surface(uint64_t pa) { g_last_cleared_ubw4_pa = pa; }
extern "C" void native_adreno_clear_ubwc_by_companion(void *desc) {
    g_last_cleared_companion = desc;
    ++g_cleared_companion_calls;
}
extern "C" void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa) {
    g_last_cleared_anchor = anchor_pa;
    ++g_cleared_anchor_calls;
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
        uint32_t ubwc_dims[4] = { 1280u, 720u, 5120u, 16384u };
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

        NativeAdrenoRingClock clk{ nullptr, [](void *) -> uint64_t { return 0; }, nullptr };
        CHECK(client.releaseAll(&clk, 1000) == kIOReturnSuccess);
        CHECK(submit.detach() == kIOReturnSuccess && ring.detach() == kIOReturnSuccess && vm.detach() == kIOReturnSuccess);
        CHECK(tables.release() == kIOReturnSuccess);
        CHECK(fixture.live.empty() && fixture.imports_live == 0 && fixture.metadata.empty());
    }

    std::printf("PASS: 16 KiB CPU + 4 KiB GPU hybrid geometry, backing, system/import BOs, 16K-backed 4K SMMU tables (2M/64K/4K), GPU<->DPU scanout sync, and UBW0 anchor unpair\n");
    return 0;
}

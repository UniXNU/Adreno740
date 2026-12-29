/* SPDX-License-Identifier: MIT */
/* OBS-3 shadow submit manifest host unit tests (count-only; zero maintenance skipped). */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoUserClient.h"
#include "NativeAdrenoSubmitDiagnostic.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

extern "C" volatile uint32_t native_adreno_io_coherent;
extern "C" volatile uint32_t native_adreno_owned_coherent;
extern "C" volatile uint32_t native_adreno_coherent_skips[4];
extern "C" volatile uint32_t native_adreno_maint_all;
extern "C" volatile uint32_t native_adreno_maint_scoped;
extern "C" volatile uint32_t native_adreno_impw_seed_skip;
extern "C" volatile uint64_t native_adreno_obs3_stats[2][26];
extern "C" volatile uint64_t native_adreno_maint_kind[8][3];

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

static_assert(sizeof(NativeAdrenoAbiSubmitAccess) == 24, "SubmitAccess must be 24 B");
static_assert(sizeof(NativeAdrenoAbiSubmitManifest) == 4080, "SubmitManifest must be 4080 B");
static_assert(8 + sizeof(NativeAdrenoAbiSubmitManifest) <= 4096, "SubmitManifest + 8B tunnel <= 4096 B inline");

extern "C" void native_adreno_submit_rejected(uint32_t, uint32_t, uint32_t,
    uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {}

#define SMMU_BYTES 0x40000
#define CB 0x22000

struct MaintEvent {
    uint64_t addr;
    size_t bytes;
    NativeAdrenoCacheOperation op;
};
static uint64_t gPhysMaintCalls = 0;
static std::vector<MaintEvent> gPhysLog;
static std::vector<MaintEvent> gOwnedLog;

IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out)
{ CHECK(out); *out = {}; return kIOReturnSuccess; }

IOReturn NativeAdrenoMaintainOwnedPages(void *mapping, size_t bytes, NativeAdrenoCacheOperation op)
{
    CHECK(mapping && bytes && !(((uintptr_t)mapping | bytes) & 4095));
    CHECK(op == NativeAdrenoClean || op == NativeAdrenoCleanInvalidate || op == NativeAdrenoInvalidate);
    ++fixture.cache_calls;
    gOwnedLog.push_back({(uint64_t)(uintptr_t)mapping, bytes, op});
    return kIOReturnSuccess;
}

IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical, size_t bytes, NativeAdrenoCacheOperation op)
{
    CHECK(bytes && !((physical | bytes) & 4095));
    CHECK(op == NativeAdrenoClean || op == NativeAdrenoCleanInvalidate || op == NativeAdrenoInvalidate);
    ++gPhysMaintCalls;
    gPhysLog.push_back({physical, bytes, op});
    return kIOReturnSuccess;
}

IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *, size_t, bool)
{ return kIOReturnSuccess; }

IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *, size_t, uint32_t *)
{ return kIOReturnSuccess; }

static uint32_t mmio[SMMU_BYTES / 4];
static ArmSmmu4KIo smmuio;
static ArmSmmu4KStreamState streams;
static ArmSmmu4KStream routes[2] = {{2, 0}, {4, 1}};
static ArmSmmu4KStreamResult route_result;
static ArmSmmu4KContextConfig context;
static ArmSmmu4KContextImage context_image;

static int mread32(void *, size_t at, uint32_t *v) { *v = mmio[at / 4]; return 0; }
static int mread64(void *, size_t at, uint64_t *v) { std::memcpy(v, mmio + at / 4, 8); return 0; }
static int mwrite32(void *, size_t at, uint32_t v) { mmio[at / 4] = v; return 0; }
static int mwrite64(void *, size_t at, uint64_t v) { std::memcpy(mmio + at / 4, &v, 8); return 0; }
static int mbarrier(void *) { return 0; }

struct CpPeer {
    std::vector<uint32_t> regs;
    CpPeer() : regs(0x10000, 0) {}
};
static CpPeer cp;
static uint64_t clock_us = 1000;
static int cwrite(void *, uint32_t reg, uint32_t v) { cp.regs[reg] = v; return 0; }
static int cread(void *, uint32_t reg, uint32_t *v) { *v = cp.regs[reg]; return 0; }
static int cbarrier(void *) { return 0; }
static int cpublish(void *, const volatile uint32_t *, size_t) { return 0; }
static int cacquire(void *, volatile uint32_t *, size_t) { return 0; }
static uint64_t cnow(void *) { return clock_us; }
static int cidle(void *) { clock_us += 1000; return 0; }

struct Path {
    NativeAdrenoTablePages tables;
    ArmSmmu4KLiveArena arena;
    ArmSmmu4KLiveState state{};
    ArmSmmu4KLiveVisibility visibility;
    NativeAdrenoVm vm;
    NativeAdrenoRing ring;
    NativeAdrenoSubmit execbuf;
    NativeAdrenoUserClient client;
};

static uint32_t ringmem[8192], fencemem[1024];
static NativeAdrenoRingIo ringio{&cp, cwrite, cread, cbarrier, nullptr, nullptr};
static NativeAdrenoRingCache ringcache{&cp, cpublish, cacquire};
static NativeAdrenoRingClock ringclock{&cp, cnow, cidle};

static void smmuReset(void)
{
    std::memset(mmio, 0, sizeof(mmio));
    streams = (ArmSmmu4KStreamState){};
    smmuio = (ArmSmmu4KIo){nullptr, SMMU_BYTES, mread32, mread64, mwrite32, mwrite64, mbarrier};
    mmio[0x20 / 4] = (1u << 30) | (1u << 27) | (4u << 9) | 8;
    mmio[0x24 / 4] = 0x40000010;
    mmio[0x28 / 4] = 0x1433;
    mmio[0] = 0x436;
    for (unsigned i = 0; i < 8; ++i) mmio[(0xc00 + 4 * i) / 4] = 0x20000;
    mmio[0x800 / 4] = (1u << 31) | 9;
    mmio[0xc00 / 4] = 3;
}

static void resetObs3Stats()
{
    for (unsigned s = 0; s < 2; ++s)
        for (unsigned i = 0; i < 26; ++i)
            native_adreno_obs3_stats[s][i] = 0;
}

static void initPathSized(Path &p, unsigned stats_slot, size_t arena_bytes, size_t max_tables)
{
    smmuReset();
    cp = CpPeer{};
    clock_us = 1000;
    std::memset(ringmem, 0, sizeof(ringmem));
    std::memset(fencemem, 0, sizeof(fencemem));
    CHECK(NativeAdrenoPrepareSmmuMemory(&p.tables, 32, 40, 0x800000, arena_bytes, 0, max_tables,
                                        &p.arena, &p.state, &p.visibility) == kIOReturnSuccess);
    context = (ArmSmmu4KContextConfig){
        .lower = &p.arena.config, .lower_tables = &p.state.tables,
        .id0 = mmio[0x20 / 4], .id2 = mmio[0x28 / 4], .asid = 1, .coherent_walk = 1,
        .stall_on_fault = 0, .continue_after_fault = 1
    };
    ArmSmmu4KContextConfig actual = context;
    CHECK(ArmSmmu4KEncodeContext(&actual, &context_image) == ArmSmmu4KSuccess);
    mmio[0x1008 / 4] = context_image.cbar;
    mmio[0x1808 / 4] = context_image.cba2r;
    mmio[CB / 4] = context_image.sctlr;
    mmio[(CB + 0x10) / 4] = context_image.tcr2;
    mmio[(CB + 0x30) / 4] = context_image.tcr;
    std::memcpy(mmio + (CB + 0x20) / 4, &context_image.ttbr0, 8);
    std::memcpy(mmio + (CB + 0x28) / 4, &context_image.ttbr1, 8);
    mmio[(CB + 0x38) / 4] = context_image.mair0;
    CHECK(ArmSmmu4KAttachStreams(&smmuio, &streams, routes, 2, 2, &context, &route_result) == ArmSmmu4KSuccess);
    NativeAdrenoVmRegion lower = {&p.tables, &p.arena, &p.state};
    CHECK(p.vm.attach(&smmuio, &context, &streams, &lower, nullptr, 32, 1000) == kIOReturnSuccess);
    CHECK(p.ring.attach(&ringio, &ringcache, ringmem, sizeof(ringmem), 0x100000,
                        fencemem, sizeof(fencemem), 0x108000) == kIOReturnSuccess);
    CHECK(p.execbuf.attach(&p.vm, &p.ring) == kIOReturnSuccess);
    p.client.setStatsSlot(stats_slot);
    CHECK(p.client.open(NativeAdrenoAbiVersion, &p.vm, &p.execbuf, &p.ring, 32, 40) == kIOReturnSuccess);
}
static void initPath(Path &p, unsigned stats_slot) { initPathSized(p, stats_slot, 0x200000, 512); }

static uint64_t importWritable(Path &p, uint64_t addr, uint64_t bytes, uint64_t iova)
{
    NativeAdrenoAbiBoImport imp{addr, bytes};
    NativeAdrenoAbiBoAllocReply bo{};
    CHECK(p.client.importBo(&imp, current_task(), &bo) == kIOReturnSuccess);
    NativeAdrenoAbiBoMap map{bo.handle, iova, 3 /* read|write */, 0, 2 /* writeback */, 0};
    NativeAdrenoAbiBoMapReply mapped{};
    CHECK(p.client.mapBo(&map, &mapped) == kIOReturnSuccess);
    return bo.handle;
}

static uint32_t makePagesFlags(uint32_t pages, uint32_t access_flags)
{
    return (pages & NativeAdrenoAccessPageCountMask) | access_flags;
}

int main()
{
    native_adreno_io_coherent = 1;
    resetObs3Stats();

    Path p;
    initPath(p, 0 /* stats_slot_ == 0 -> WindowServer / render server */);

    /* 1. Query advertises NativeAdrenoParamsSubmitManifest. */
    NativeAdrenoAbiParams params{};
    CHECK(p.client.query(&params) == kIOReturnSuccess);
    CHECK((params.flags & NativeAdrenoParamsSubmitManifest) != 0);
    CHECK((params.flags & NativeAdrenoParamsSubmitManifestSeed) != 0);

    /* Allocate 1 IB BO (4 KiB) + 3 writable imported BOs: A (16 KiB), B (32 KiB), C (64 KiB). */
    NativeAdrenoAbiBoAlloc ib_alloc{4096, 12, 0};
    NativeAdrenoAbiBoAllocReply ib_bo{};
    CHECK(p.client.allocBo(&ib_alloc, &ib_bo) == kIOReturnSuccess);
    NativeAdrenoAbiBoMap ib_map{ib_bo.handle, 0x800000, 3, 0, 2, 0};
    NativeAdrenoAbiBoMapReply ib_mapped{};
    CHECK(p.client.mapBo(&ib_map, &ib_mapped) == kIOReturnSuccess);

    const uint64_t boA = importWritable(p, 0x10000000, 16384, 0x810000);
    const uint64_t boB = importWritable(p, 0x10100000, 32768, 0x820000);
    const uint64_t boC = importWritable(p, 0x10200000, 65536, 0x830000); (void)boC;
    /* Total live impw = 16 + 32 + 64 = 112 KiB */

    /* Tests 2..8 verify legacy count-only mode (gpu-maint-scoped=0); Test 9..10 verify default=1 & scoped=1. */
    native_adreno_maint_scoped = 0;
    /* 2. Legacy Method 5 submit: counts no_man, zero savings, identical physical maintenance. */
    NativeAdrenoAbiSubmit leg{};
    leg.buffer_count = 1;
    leg.buffers[0] = {ib_bo.handle, 0x800000, 256};
    NativeAdrenoAbiSubmitReply rep{};
    const uint64_t phys_before_leg = gPhysMaintCalls;
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmit, &leg, sizeof(leg), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    CHECK(rep.fence == 1);
    const uint64_t phys_delta_leg_submit = gPhysMaintCalls - phys_before_leg;
    CHECK(phys_delta_leg_submit > 0);
    fencemem[1] = 1;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    const uint64_t phys_delta_leg_total = gPhysMaintCalls - phys_before_leg;

    for (unsigned s = 0; s < 2; ++s) {
        CHECK(native_adreno_obs3_stats[s][0] == 1);  /* total */
        CHECK(native_adreno_obs3_stats[s][1] == 0);  /* with_manifest */
        CHECK(native_adreno_obs3_stats[s][2] == 0);  /* complete */
        CHECK(native_adreno_obs3_stats[s][3] == 1);  /* no_man */
        CHECK(native_adreno_obs3_stats[s][12] == 112); /* actual_sub_kib */
        CHECK(native_adreno_obs3_stats[s][13] == 112); /* scoped_sub_kib (fallback=actual) */
        CHECK(native_adreno_obs3_stats[s][16] == 112); /* actual_comp_kib */
        CHECK(native_adreno_obs3_stats[s][17] == 112); /* scoped_comp_kib */
        CHECK(native_adreno_obs3_stats[s][20] == 3);   /* max_care_impw */
    }

    /* 3. Method 19 complete manifest: A read subrange [4KiB, 12KiB) (8 KiB RO), B write [0, 16KiB) (16 KiB W), C untouched. */
    resetObs3Stats();
    NativeAdrenoAbiSubmitManifest man{};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    man.access_count = 2;
    man.manifest_seq = 42;
    man.accesses[0] = {boA, 1, makePagesFlags(2, NativeAdrenoAccessFlagRead), 0};  /* 8 KiB RO inside 16 KiB BO A */
    man.accesses[1] = {boB, 0, makePagesFlags(4, NativeAdrenoAccessFlagWrite), 0}; /* 16 KiB W inside 32 KiB BO B */

    const uint64_t phys_before_m19 = gPhysMaintCalls;
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    CHECK(rep.fence == 2);
    CHECK((gPhysMaintCalls - phys_before_m19) == phys_delta_leg_submit); /* COUNT-ONLY: ZERO maintenance skipped! */
    fencemem[1] = 2;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    CHECK((gPhysMaintCalls - phys_before_m19) == phys_delta_leg_total);  /* COUNT-ONLY: completion unchanged! */

    for (unsigned s = 0; s < 2; ++s) {
        CHECK(native_adreno_obs3_stats[s][0] == 1);   /* total */
        CHECK(native_adreno_obs3_stats[s][1] == 1);   /* with_manifest */
        CHECK(native_adreno_obs3_stats[s][2] == 1);   /* complete */
        CHECK(native_adreno_obs3_stats[s][12] == 112); /* actual_sub_kib */
        CHECK(native_adreno_obs3_stats[s][13] == 24);  /* scoped_sub_kib: 8 (A) + 16 (B) */
        CHECK(native_adreno_obs3_stats[s][14] == 48);  /* scoped_wholebo_kib: 16 (A) + 32 (B) */
        CHECK(native_adreno_obs3_stats[s][15] == 8);   /* scoped_ro_clean_kib: 8 (A is RO only!) */
        CHECK(native_adreno_obs3_stats[s][16] == 112); /* actual_comp_kib */
        CHECK(native_adreno_obs3_stats[s][17] == 16);  /* scoped_comp_kib: only B (WRITE, 16 KiB) */
        CHECK(native_adreno_obs3_stats[s][18] == 0);   /* alias_merged */
        CHECK(native_adreno_obs3_stats[s][19] == 2);   /* max_accesses_seen */
    }

    /* 4. Same-VM physical-page alias closure: BO D & BO E share identical physical pages! */
    const uint64_t shared_phys = fixture.next_physical;
    const uint64_t boD = importWritable(p, 0x10300000, 16384, 0x840000);
    fixture.next_physical = shared_phys; /* Force BO E to back onto the exact same physical pages as BO D */
    const uint64_t boE = importWritable(p, 0x10400000, 16384, 0x850000);
    (void)boE;
    /* Total live impw = 112 + 16 + 16 = 144 KiB */

    resetObs3Stats();
    man = {};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    man.access_count = 1;
    man.accesses[0] = {boD, 0, makePagesFlags(4, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    CHECK(rep.fence == 3);
    fencemem[1] = 3;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    /* BO E must be auto-promoted into resolved manifest -> scoped_sub = 16 (D) + 16 (E) = 32 KiB, comp = 32 KiB, alias_merged > 0 */
    CHECK(native_adreno_obs3_stats[0][2] == 1);
    CHECK(native_adreno_obs3_stats[0][12] == 144);
    CHECK(native_adreno_obs3_stats[0][13] == 32);
    CHECK(native_adreno_obs3_stats[0][17] == 32);
    CHECK(native_adreno_obs3_stats[0][18] >= 1);

    /* 5. Incomplete manifest (unbound + trunc): zero savings, exact reason bits recorded. */
    resetObs3Stats();
    man = {};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | ((1u << 0) << NativeAdrenoManifestReasonShift) | ((1u << 4) << NativeAdrenoManifestReasonShift);
    man.access_count = 1;
    man.accesses[0] = {boA, 0, makePagesFlags(4, NativeAdrenoAccessFlagRead), 0};
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    fencemem[1] = 4;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    CHECK(native_adreno_obs3_stats[0][1] == 1);
    CHECK(native_adreno_obs3_stats[0][2] == 0);
    CHECK(native_adreno_obs3_stats[0][4] == 1); /* unbound */
    CHECK(native_adreno_obs3_stats[0][8] == 1); /* trunc */
    CHECK(native_adreno_obs3_stats[0][12] == 144);
    CHECK(native_adreno_obs3_stats[0][13] == 144);
    CHECK(native_adreno_obs3_stats[0][17] == 144);

    /* 5b. Defense-in-depth: COMPLETE bit set with non-zero reason bit degrades complete to false. */
    resetObs3Stats();
    man = {};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags |
                         ((1u << 2) << NativeAdrenoManifestReasonShift);
    man.access_count = 1;
    man.accesses[0] = {boA, 0, makePagesFlags(4, NativeAdrenoAccessFlagRead), 0};
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    fencemem[1] = rep.fence;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    CHECK(native_adreno_obs3_stats[0][2] == 0);
    CHECK(native_adreno_obs3_stats[0][6] == 1); /* heap reason */
    CHECK(native_adreno_obs3_stats[0][13] == 144);

    /* 6. Unknown handle in manifest: count-only graceful degradation (does NOT fail GPU submit; sets inv_handle slot 11). */
    resetObs3Stats();
    man = {};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    man.access_count = 1;
    man.accesses[0] = {0xdeadbeefULL, 0, makePagesFlags(4, NativeAdrenoAccessFlagRead), 0};
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    fencemem[1] = rep.fence;
    CHECK(p.execbuf.retireCompleted() == kIOReturnSuccess);
    CHECK(native_adreno_obs3_stats[0][2] == 0);
    CHECK(native_adreno_obs3_stats[0][11] == 1); /* inv_handle */
    CHECK(native_adreno_obs3_stats[0][13] == 144);

    /* 7. Wire protocol rejections: access_count > 60, unknown manifest_flags, bad input size. */
    man = {};
    man.base = leg;
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    man.access_count = NativeAdrenoAbiMaxManifestAccesses + 1;
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnBadArgument);
    man.access_count = 0;
    man.manifest_flags = (1u << 31); /* unknown flag bit */
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnBadArgument);
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    CHECK(p.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man) - 1, &rep, sizeof(rep), &ringclock) == kIOReturnBadArgument);

    /* 8. Non-WS client (stats_slot_ == 1) updates [0] (all) only, NOT [1] (ws). */
    for (uint64_t h : {ib_bo.handle, boA, boB, boC, boD, boE}) {
        NativeAdrenoAbiBoFree fr{h};
        CHECK(p.client.freeBo(&fr) == kIOReturnSuccess);
    }
    CHECK(p.client.close() == kIOReturnSuccess);
    resetObs3Stats();
    Path p2;
    initPath(p2, 1 /* non-WS app */);
    NativeAdrenoAbiBoAllocReply ib2{};
    CHECK(p2.client.allocBo(&ib_alloc, &ib2) == kIOReturnSuccess);
    NativeAdrenoAbiBoMap ib2_map{ib2.handle, 0x800000, 3, 0, 2, 0};
    NativeAdrenoAbiBoMapReply ib2_mapped{};
    CHECK(p2.client.mapBo(&ib2_map, &ib2_mapped) == kIOReturnSuccess);
    const uint64_t boF = importWritable(p2, 0x10500000, 16384, 0x810000);
    man = {};
    man.base.buffer_count = 1;
    man.base.buffers[0] = {ib2.handle, 0x800000, 256};
    man.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
    man.access_count = 1;
    man.accesses[0] = {boF, 0, makePagesFlags(4, NativeAdrenoAccessFlagRead), 0};
    CHECK(p2.client.dispatch(NativeAdrenoMethodSubmitManifest, &man, sizeof(man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
    fencemem[1] = rep.fence;
    CHECK(p2.execbuf.retireCompleted() == kIOReturnSuccess);
    CHECK(native_adreno_obs3_stats[0][0] == 1 && native_adreno_obs3_stats[0][2] == 1);
    CHECK(native_adreno_obs3_stats[1][0] == 0 && native_adreno_obs3_stats[1][2] == 0);
    for (uint64_t h : {ib2.handle, boF}) {
        NativeAdrenoAbiBoFree fr{h};
        CHECK(p2.client.freeBo(&fr) == kIOReturnSuccess);
    }
    CHECK(p2.client.close() == kIOReturnSuccess);

    /* 9. OPT-A1: Scoped import rw cache maintenance (gpu-maint-scoped=0/1, RO clean-only,
     *    RW clean-invalidate, unmatched skip, alias closure, owned BO never skipped,
     *    incomplete fallback, gpu-maint-all=1 hard override). */
    {
        /* Block 9 exercises WC-distrusted owned ib3 (non-coherent owned BO mode). */
        const uint32_t saved_owned_9 = native_adreno_owned_coherent;
        native_adreno_owned_coherent = 0;
        resetObs3Stats();
        native_adreno_maint_all = 0;
        /* Verify default (no gpu-maint-scoped boot-arg -> 1 after #678/#681 KEEP). */
        native_adreno_maint_scoped = ~0u;
        Path p3;
        initPath(p3, 0 /* WS */);

        /* Allocate 1 owned IB BO (4 KiB) + 5 imported BOs.
         * IOMemoryDescriptor places page k at physical_base + 2 * 4096 * k. */
        NativeAdrenoAbiBoAllocReply ib3{};
        CHECK(p3.client.allocBo(&ib_alloc, &ib3) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap ib3_map{ib3.handle, 0x800000, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply ib3_mapped{};
        CHECK(p3.client.mapBo(&ib3_map, &ib3_mapped) == kIOReturnSuccess);

        const uint64_t physA = fixture.next_physical;
        const uint64_t sA = importWritable(p3, 0x10000000, 16384, 0x810000);
        const uint64_t physB = fixture.next_physical;
        const uint64_t sB = importWritable(p3, 0x10100000, 32768, 0x820000);
        const uint64_t physC = fixture.next_physical;
        const uint64_t sC = importWritable(p3, 0x10200000, 65536, 0x830000);
        const uint64_t physD = fixture.next_physical;
        const uint64_t sD = importWritable(p3, 0x10300000, 16384, 0x840000);
        /* Force sE page 0 to alias sD page 1 (physD + 0x2000). */
        const uint64_t physE = physD + 0x2000;
        fixture.next_physical = physE;
        const uint64_t sE = importWritable(p3, 0x10400000, 16384, 0x850000);
        fixture.next_physical = physD + 0x40000;

        /* Also distrust WC so owned ib3 enters WorkSubmit (!imported()) and MUST NOT be skipped! */
        p3.vm.distrustWriteCombined();

        auto sumPages = [](const std::vector<MaintEvent> &log, uint64_t base, uint32_t p0, uint32_t p1,
                           NativeAdrenoCacheOperation want_op, uint64_t *other_ops) {
            uint64_t bytes = 0;
            for (const auto &ev : log) {
                for (uint32_t k = p0; k < p1; ++k) {
                    const uint64_t pg = base + (uint64_t)k * 8192ULL;
                    if (ev.addr == pg && ev.bytes == 4096) {
                        if (ev.op == want_op) bytes += ev.bytes;
                        else if (other_ops) *other_ops += ev.bytes;
                    }
                }
            }
            return bytes;
        };

        /* 9a. Scoped complete submit + complete. */
        NativeAdrenoAbiSubmitManifest sman{};
        sman.base.buffer_count = 1;
        sman.base.buffers[0] = {ib3.handle, 0x800000, 256};
        sman.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        sman.access_count = 3;
        sman.accesses[0] = {sA, 1, makePagesFlags(2, NativeAdrenoAccessFlagRead), 0};
        sman.accesses[1] = {sB, 2, makePagesFlags(4, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        sman.accesses[2] = {sD, 0, makePagesFlags(2, NativeAdrenoAccessFlagWrite), 0};

        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p3.client.dispatch(NativeAdrenoMethodSubmitManifest, &sman, sizeof(sman), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        /* Verify submit physical maintenance:
         * - sA: ONLY pages [1..3) = 8 KiB with NativeAdrenoClean (RO!); pages 0 and 3 untouched!
         * - sB: ONLY pages [2..6) = 16 KiB with NativeAdrenoCleanInvalidate (RW); pages 0,1,6,7 untouched!
         * - sC: 0 bytes (unmatched skipped!)
         * - sD: pages [0..2) = 8 KiB with NativeAdrenoCleanInvalidate
         * - sE: page [0..1) = 4 KiB (physD + 0x2000) with NativeAdrenoCleanInvalidate (alias closed!)
         * - owned ib3 (4 KiB WC distrusted): maintained via physical pages (CleanInvalidate) -> NOT skipped! */
        uint64_t wrong_op = 0;
        CHECK(sumPages(gPhysLog, physA, 1, 3, NativeAdrenoClean, &wrong_op) == 8192 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physA, 0, 1, NativeAdrenoClean, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physA, 3, 4, NativeAdrenoClean, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physB, 2, 6, NativeAdrenoCleanInvalidate, &wrong_op) == 16384 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physB, 0, 2, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physB, 6, 8, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physC, 0, 16, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        /* sD page 0 maintained once (4 KiB); physD+0x2000 maintained twice (sD page 1 + aliased sE page 0 = 8 KiB); sD pages 2..3 untouched */
        CHECK(sumPages(gPhysLog, physD, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 4096 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physE, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 8192 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physD, 2, 4, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        /* Total maint bytes on submit = 8K (A) + 16K (B) + 8K (D) + 4K (E) + 4K (owned ib3) = 40 KiB (vs 148 KiB full!) */
        uint64_t total_sub_bytes = 0;
        for (const auto &ev : gPhysLog) total_sub_bytes += ev.bytes;
        for (const auto &ev : gOwnedLog) total_sub_bytes += ev.bytes;
        CHECK(total_sub_bytes == 40960);
        CHECK(native_adreno_obs3_stats[0][22] == 1 && native_adreno_obs3_stats[1][22] == 1); /* 1 skipped (sC) */

        /* Completion: ONLY GPU-written imported BOs (sB 16K, sD 8K, aliased sE 4K = 28 KiB).
         * sA (RO) and sC (unmatched) MUST be skipped (2 skipped)! */
        gPhysLog.clear(); gOwnedLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p3.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(sumPages(gPhysLog, physA, 0, 4, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physB, 2, 6, NativeAdrenoCleanInvalidate, &wrong_op) == 16384 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physC, 0, 16, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physD, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 4096 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physE, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 8192 && wrong_op == 0);
        uint64_t total_comp_bytes = 0;
        for (const auto &ev : gPhysLog) total_comp_bytes += ev.bytes;
        CHECK(total_comp_bytes == 28672);
        CHECK(native_adreno_obs3_stats[0][23] == 2 && native_adreno_obs3_stats[1][23] == 2); /* sA (RO) + sC (unmatched) */

        /* 9b. Incomplete manifest under gpu-maint-scoped=1 falls back to exact legacy full-table maintenance! */
        NativeAdrenoAbiSubmitManifest inc_man = sman;
        inc_man.manifest_flags = NativeAdrenoManifestFlagHasManifest | ((1u << 0) << NativeAdrenoManifestReasonShift);
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p3.client.dispatch(NativeAdrenoMethodSubmitManifest, &inc_man, sizeof(inc_man), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        uint64_t inc_sub_bytes = 0;
        for (const auto &ev : gPhysLog) inc_sub_bytes += ev.bytes;
        for (const auto &ev : gOwnedLog) inc_sub_bytes += ev.bytes;
        CHECK(inc_sub_bytes == 151552); /* 144 KiB imported + 4 KiB owned = 148 KiB */

        gPhysLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p3.execbuf.retireCompleted() == kIOReturnSuccess);
        uint64_t inc_comp_bytes = 0;
        for (const auto &ev : gPhysLog) inc_comp_bytes += ev.bytes;
        CHECK(inc_comp_bytes == 147456); /* 144 KiB all 5 imported BOs */

        /* 9c. gpu-maint-all=1 hard override forces full-table maintenance even with complete manifest & gpu-maint-scoped=1. */
        native_adreno_maint_all = 1;
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p3.client.dispatch(NativeAdrenoMethodSubmitManifest, &sman, sizeof(sman), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        uint64_t all_sub_bytes = 0;
        for (const auto &ev : gPhysLog) all_sub_bytes += ev.bytes;
        for (const auto &ev : gOwnedLog) all_sub_bytes += ev.bytes;
        CHECK(all_sub_bytes >= 151552);
        gPhysLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p3.execbuf.retireCompleted() == kIOReturnSuccess);
        uint64_t all_comp_bytes = 0;
        for (const auto &ev : gPhysLog) all_comp_bytes += ev.bytes;
        CHECK(all_comp_bytes == 147456);

        /* 9d. gpu-maint-scoped=0 matches legacy full-table maintenance bit-for-bit. */
        native_adreno_maint_all = 0;
        native_adreno_maint_scoped = 0;
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p3.client.dispatch(NativeAdrenoMethodSubmitManifest, &sman, sizeof(sman), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        uint64_t off_sub_bytes = 0;
        for (const auto &ev : gPhysLog) off_sub_bytes += ev.bytes;
        for (const auto &ev : gOwnedLog) off_sub_bytes += ev.bytes;
        CHECK(off_sub_bytes == 151552);
        gPhysLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p3.execbuf.retireCompleted() == kIOReturnSuccess);
        uint64_t off_comp_bytes = 0;
        for (const auto &ev : gPhysLog) off_comp_bytes += ev.bytes;
        CHECK(off_comp_bytes == 147456);

        /* 9e. Early freeBo()/unmap() of a GPU-written imported BO before retireCompleted() under gpu-maint-scoped=1:
         *     unmap() runs full acquireDeviceWrites on sB (32 KiB) and removes it from care_[],
         *     then retireCompleted() safely skips unmapped sB while still acquiring remaining live sD + aliased sE (12 KiB). */
        native_adreno_maint_all = 0;
        native_adreno_maint_scoped = 1;
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p3.client.dispatch(NativeAdrenoMethodSubmitManifest, &sman, sizeof(sman), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        /* Free/unmap sB BEFORE the job retires! */
        gPhysLog.clear();
        {
            NativeAdrenoAbiBoFree frB{sB};
            CHECK(p3.client.freeBo(&frB) == kIOReturnSuccess);
        }
        /* NativeAdrenoVm::unmap() must have performed full 32 KiB acquireDeviceWrites on sB. */
        CHECK(sumPages(gPhysLog, physB, 0, 8, NativeAdrenoCleanInvalidate, &wrong_op) == 32768 && wrong_op == 0);
        /* Now retire the in-flight job: must NOT crash/deref freed sB, and must still acquire sD (8 KiB) + aliased sE (4 KiB) = 12 KiB! */
        gPhysLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p3.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(sumPages(gPhysLog, physB, 0, 8, NativeAdrenoCleanInvalidate, &wrong_op) == 0 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physD, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 4096 && wrong_op == 0);
        CHECK(sumPages(gPhysLog, physE, 0, 1, NativeAdrenoCleanInvalidate, &wrong_op) == 8192 && wrong_op == 0);
        uint64_t early_comp_bytes = 0;
        for (const auto &ev : gPhysLog) early_comp_bytes += ev.bytes;
        CHECK(early_comp_bytes == 12288);
        native_adreno_maint_scoped = 0;
        native_adreno_owned_coherent = saved_owned_9;

        for (uint64_t h : {ib3.handle, sA, sC, sD, sE}) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p3.client.freeBo(&fr) == kIOReturnSuccess);
        }
        CHECK(p3.client.close() == kIOReturnSuccess);
    }

    /* 10. Zero-cap physical-alias tracker (NativeAdrenoPhysPageIndex + AliasEdge): Tests 10a..10d. */
    {
        auto sumPages10 = [](const std::vector<MaintEvent> &log, uint64_t phys_base, unsigned first_p,
                             unsigned end_p, NativeAdrenoCacheOperation expected_op, unsigned *wrong_op) {
            uint64_t total = 0;
            for (const auto &ev : log) {
                for (unsigned p_idx = first_p; p_idx < end_p; ++p_idx) {
                    const uint64_t pa = phys_base + (uint64_t)p_idx * 8192ULL;
                    if (ev.addr <= pa && pa + 4096ULL <= ev.addr + ev.bytes) {
                        if (ev.op == expected_op) total += 4096ULL;
                        else ++(*wrong_op);
                    }
                }
            }
            return total;
        };

        /* 10a. 70 ImportWritten BOs x 16 fragmented spans (1,120+ spans > old 64/512 caps),
         *      manifest references 4 -> complete==true, inc_alias==0, exact scoped submit/complete bytes. */
        resetObs3Stats();
        native_adreno_maint_all = 0;
        native_adreno_maint_scoped = 1;
        Path p10;
        initPathSized(p10, 0 /* WS */, 0x800000 /* 8 MiB */, 2048);

        NativeAdrenoAbiBoAllocReply ib10{};
        CHECK(p10.client.allocBo(&ib_alloc, &ib10) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap ib10_map{ib10.handle, 0x800000, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply ib10_mapped{};
        CHECK(p10.client.mapBo(&ib10_map, &ib10_mapped) == kIOReturnSuccess);

        std::vector<uint64_t> bo70;
        std::vector<uint64_t> phys70;
        bo70.reserve(70);
        phys70.reserve(70);
        for (uint32_t i = 0; i < 70; ++i) {
            phys70.push_back(fixture.next_physical);
            bo70.push_back(importWritable(p10, 0x20000000ULL + (uint64_t)i * 0x20000ULL,
                                          65536ULL /* 16 fragmented 4K spans */,
                                          0x810000ULL + (uint64_t)i * 0x10000ULL));
        }

        NativeAdrenoAbiSubmitManifest m10{};
        m10.base.buffer_count = 1;
        m10.base.buffers[0] = {ib10.handle, 0x800000, 256};
        m10.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        m10.access_count = 4;
        m10.accesses[0] = {bo70[3],  0, makePagesFlags(2, NativeAdrenoAccessFlagRead), 0};                               /* 8 KiB RO */
        m10.accesses[1] = {bo70[17], 4, makePagesFlags(2, NativeAdrenoAccessFlagRead), 0};                               /* 8 KiB RO */
        m10.accesses[2] = {bo70[42], 2, makePagesFlags(3, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0}; /* 12 KiB RW */
        m10.accesses[3] = {bo70[69], 8, makePagesFlags(3, NativeAdrenoAccessFlagWrite), 0};                              /* 12 KiB W */

        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 1 && native_adreno_obs3_stats[1][2] == 1); /* complete==true */
        CHECK(native_adreno_obs3_stats[0][9] == 0 && native_adreno_obs3_stats[1][9] == 0); /* inc_alias==0 */
        CHECK(native_adreno_obs3_stats[1][12] == 4480); /* 70*64 KiB imported care_[] */
        CHECK(native_adreno_obs3_stats[1][13] == 40);   /* 8+8+12+12 KiB scoped imported */
        CHECK(native_adreno_obs3_stats[1][15] == 16);   /* 16 KiB RO clean */
        CHECK(native_adreno_obs3_stats[1][22] == 66);   /* 66 unmatched BOs skipped */
        uint64_t sub10a_phys = 0;
        for (const auto &ev : gPhysLog) sub10a_phys += ev.bytes;
        CHECK(sub10a_phys == 40960ULL); /* 40 KiB exact imported maintenance */

        gPhysLog.clear(); gOwnedLog.clear();
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);
        uint64_t comp10a = 0;
        for (const auto &ev : gPhysLog) comp10a += ev.bytes;
        CHECK(comp10a == 24576ULL); /* 12 + 12 KiB GPU-written only */
        CHECK(native_adreno_obs3_stats[1][23] == 68); /* 66 unmatched + 2 RO skipped */

        for (uint64_t h : bo70) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess);
        }

        /* 10b. 2-way -> 3-way -> unmap first (kSlotUnknown) -> unmap second -> map 4th (rediscovery!) -> unmap all. */
        resetObs3Stats();
        const uint64_t physAlias = fixture.next_physical;
        const uint64_t b1 = importWritable(p10, 0x30000000ULL, 16384, 0x900000);
        fixture.next_physical = physAlias;
        const uint64_t b2 = importWritable(p10, 0x30010000ULL, 16384, 0x910000);

        /* Step 1: 2-way (b1, b2) */
        m10.access_count = 1;
        m10.accesses[0] = {b1, 0, makePagesFlags(2, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 1 && native_adreno_obs3_stats[0][18] >= 1);
        uint64_t b10b_bytes = 0;
        for (const auto &ev : gPhysLog) b10b_bytes += ev.bytes;
        CHECK(b10b_bytes == 16384ULL); /* b1[0..2] (8K) + aliased b2[0..2] (8K) */
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Step 2: 3-way (b1, b2, b3) */
        fixture.next_physical = physAlias;
        const uint64_t b3 = importWritable(p10, 0x30020000ULL, 16384, 0x920000);
        m10.accesses[0] = {b1, 0, makePagesFlags(1, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        b10b_bytes = 0;
        for (const auto &ev : gPhysLog) b10b_bytes += ev.bytes;
        CHECK(b10b_bytes == 12288ULL); /* b1[0] + b2[0] + b3[0] = 12 KiB */
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Step 3: unmap b1 (sets owner_slot = kSlotUnknown, count = 2); b2 <-> b3 edge MUST remain live! */
        { NativeAdrenoAbiBoFree fr{b1}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }
        m10.accesses[0] = {b2, 1, makePagesFlags(1, NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        b10b_bytes = 0;
        for (const auto &ev : gPhysLog) b10b_bytes += ev.bytes;
        CHECK(b10b_bytes == 8192ULL); /* b2[1] + b3[1] = 8 KiB */
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Step 4: unmap b2 (count drops 2 -> 1, owner_slot stays kSlotUnknown), then map b4 -> MUST rediscover b3! */
        { NativeAdrenoAbiBoFree fr{b2}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }
        fixture.next_physical = physAlias;
        const uint64_t b4 = importWritable(p10, 0x30030000ULL, 16384, 0x930000);
        m10.accesses[0] = {b4, 2, makePagesFlags(2, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        unsigned wrong10 = 0;
        CHECK(sumPages10(gPhysLog, physAlias, 2, 4, NativeAdrenoCleanInvalidate, &wrong10) == 16384ULL && wrong10 == 0);
        fencemem[1] = rep.fence;
        gPhysLog.clear();
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(sumPages10(gPhysLog, physAlias, 2, 4, NativeAdrenoCleanInvalidate, &wrong10) == 16384ULL && wrong10 == 0);

        /* Step 5: unmap b3 & b4 -> clean empty teardown (imported_count_ == 0) */
        { NativeAdrenoAbiBoFree fr{b3}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }
        { NativeAdrenoAbiBoFree fr{b4}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }

        /* 10c. Large fragmented aliased pair (72 x 72 = 5,184 > 4096): exact subrange via alias_scratch_ binary search! */
        resetObs3Stats();
        const uint64_t physBig = fixture.next_physical;
        const uint64_t bigA = importWritable(p10, 0x31000000ULL, 72ULL * 4096ULL, 0x980000);
        fixture.next_physical = physBig + 60ULL * 8192ULL; /* bigB[0..12) aliases bigA[60..72) */
        const uint64_t bigB = importWritable(p10, 0x32000000ULL, 72ULL * 4096ULL, 0xA00000);
        m10.access_count = 1;
        m10.accesses[0] = {bigA, 62, makePagesFlags(4, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 1 && native_adreno_obs3_stats[0][9] == 0);
        CHECK(native_adreno_obs3_stats[0][18] >= 4);
        /* Exact subrange: bigA[62..66] (16K) + bigB[2..6] (16K) = 32 KiB; zero maintenance on non-overlapping bigB pages! */
        uint64_t sub10c = 0;
        for (const auto &ev : gPhysLog) sub10c += ev.bytes;
        CHECK(sub10c == 32768ULL);
        wrong10 = 0;
        CHECK(sumPages10(gPhysLog, physBig, 62, 66, NativeAdrenoCleanInvalidate, &wrong10) == 32768ULL && wrong10 == 0);
        CHECK(sumPages10(gPhysLog, physBig, 60, 62, NativeAdrenoCleanInvalidate, &wrong10) == 0 && wrong10 == 0);
        CHECK(sumPages10(gPhysLog, physBig, 66, 72, NativeAdrenoCleanInvalidate, &wrong10) == 0 && wrong10 == 0);
        fencemem[1] = rep.fence;
        gPhysLog.clear();
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);
        uint64_t comp10c = 0;
        for (const auto &ev : gPhysLog) comp10c += ev.bytes;
        CHECK(comp10c == 32768ULL);
        { NativeAdrenoAbiBoFree fr{bigA}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }
        { NativeAdrenoAbiBoFree fr{bigB}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }

        /* 10d. Self-aliased BO widens safely to whole-BO; 255-way page saturation degrades to alias_uncertain
         *      without failing map(), and recovers cleanly once imported_count_ drops to 0. */
        resetObs3Stats();
        fixture.self_alias_imports = true;
        const uint64_t selfBo = importWritable(p10, 0x33000000ULL, 16384, 0xB00000);
        fixture.self_alias_imports = false;
        m10.access_count = 1;
        m10.accesses[0] = {selfBo, 0, makePagesFlags(1, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 1 && native_adreno_obs3_stats[0][9] == 0);
        uint64_t subSelf = 0;
        for (const auto &ev : gPhysLog) subSelf += ev.bytes;
        CHECK(subSelf == 16384ULL); /* widened from 4 KiB to full 16 KiB! */
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);
        { NativeAdrenoAbiBoFree fr{selfBo}; CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess); }

        /* Trigger genuine refcount saturation (255 imported BOs sharing one 4 KiB page): map() MUST NOT fail! */
        resetObs3Stats();
        const uint64_t physSat = fixture.next_physical;
        std::vector<uint64_t> satBos;
        satBos.reserve(255);
        for (uint32_t i = 0; i < 255; ++i) {
            fixture.next_physical = physSat;
            satBos.push_back(importWritable(p10, 0x34000000ULL + (uint64_t)i * 0x1000ULL,
                                            4096ULL, 0xC00000ULL + (uint64_t)i * 0x1000ULL));
        }
        m10.access_count = 1;
        m10.accesses[0] = {satBos[0], 0, makePagesFlags(1, NativeAdrenoAccessFlagRead), 0};
        gPhysLog.clear(); gOwnedLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 0); /* degraded -> incomplete */
        CHECK(native_adreno_obs3_stats[0][9] == 1); /* alias_uncertain */
        uint64_t subSat = 0;
        for (const auto &ev : gPhysLog) subSat += ev.bytes;
        CHECK(subSat == 255ULL * 4096ULL); /* safe whole-table fallback! */
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);

        for (uint64_t h : satBos) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess);
        }
        /* Recovery check: after imported_count_==0 reset, next clean import submits with complete==true! */
        resetObs3Stats();
        const uint64_t cleanBo = importWritable(p10, 0x35000000ULL, 16384, 0xE00000);
        m10.access_count = 1;
        m10.accesses[0] = {cleanBo, 0, makePagesFlags(2, NativeAdrenoAccessFlagRead), 0};
        gPhysLog.clear();
        CHECK(p10.client.dispatch(NativeAdrenoMethodSubmitManifest, &m10, sizeof(m10), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][2] == 1 && native_adreno_obs3_stats[0][9] == 0);
        uint64_t subClean = 0;
        for (const auto &ev : gPhysLog) subClean += ev.bytes;
        CHECK(subClean == 8192ULL);
        fencemem[1] = rep.fence;
        CHECK(p10.execbuf.retireCompleted() == kIOReturnSuccess);

        native_adreno_maint_scoped = 0;
        for (uint64_t h : {ib10.handle, cleanBo}) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p10.client.freeBo(&fr) == kIOReturnSuccess);
        }
        CHECK(p10.client.close() == kIOReturnSuccess);
    }

    /* Test 11: OPT-E1 per-surface producer fence tracking (exact match, non-match, read-only,
     * two-ring preemption isolation, cross-ring write, incomplete-manifest fallback). */
    {
        Path p11;
        initPath(p11, 0); /* WindowServer slot */
        /* Configure second preemption ring (ring=1) for two-ring isolation testing. */
        static uint32_t ring1mem[8192], fence1mem[1024];
        static uint8_t rec0[256], rec1[256], smmu0[64], smmu1[64];
        std::memset(ring1mem, 0, sizeof(ring1mem));
        std::memset(fence1mem, 0, sizeof(fence1mem));
        std::memset(rec0, 0, sizeof(rec0));
        std::memset(rec1, 0, sizeof(rec1));
        std::memset(smmu0, 0, sizeof(smmu0));
        std::memset(smmu1, 0, sizeof(smmu1));
        CHECK(p11.ring.setPreempt(0x140000, 0x142000, 0x110000) == kIOReturnSuccess);
        NativeAdrenoRing ring1;
        CHECK(ring1.attach(&ringio, &ringcache, ring1mem, sizeof(ring1mem), 0x120000,
                           fence1mem, sizeof(fence1mem), 0x128000) == kIOReturnSuccess);
        CHECK(ring1.setPreempt(0x141000, 0x143000, 0x130000) == kIOReturnSuccess);
        NativeAdrenoSubmit::PreemptSetup psetup{};
        psetup.io = NativeAdrenoPreemptIo{&cp, cwrite, cread, cbarrier, &cp, [](void *, uint32_t, uint32_t) -> int { return 0; }};
        psetup.pages.record[0] = 0x140000; psetup.pages.record[1] = 0x141000;
        psetup.pages.smmu_info[0] = 0x142000; psetup.pages.smmu_info[1] = 0x143000;
        psetup.pages.record_cpu[0] = rec0; psetup.pages.record_cpu[1] = rec1;
        psetup.pages.smmu_cpu[0] = smmu0; psetup.pages.smmu_cpu[1] = smmu1;
        psetup.now = cnow; psetup.clock = &cp;
        psetup.mode = 2;
        CHECK(p11.execbuf.setTableSwitching(2, [](void *, uint64_t) -> IOReturn { return kIOReturnSuccess; }, nullptr) == kIOReturnSuccess);
        CHECK(p11.execbuf.setPreemption(&p11.ring, &ring1, psetup, true) == kIOReturnSuccess);

        NativeAdrenoAbiBoAlloc ib11_a{4096, 12, 0};
        NativeAdrenoAbiBoAllocReply ib11{};
        CHECK(p11.client.allocBo(&ib11_a, &ib11) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap ib11m{ib11.handle, 0x800000, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply ib11mr{};
        CHECK(p11.client.mapBo(&ib11m, &ib11mr) == kIOReturnSuccess);

        /* Surface S (3 pages at iova 0x900000) & unrelated App BO B (3 pages at iova 0x910000). */
        const uint64_t surfBase = fixture.next_physical;
        const uint64_t surfS = importWritable(p11, 0x41000000ULL, 12288, 0x900000);
        const uint64_t appB  = importWritable(p11, 0x42000000ULL, 12288, 0x910000);
        const uint64_t sPa0 = surfBase;
        const uint64_t sPa1 = surfBase + 2ULL * 4096ULL;
        const uint64_t sPa2 = surfBase + 4ULL * 4096ULL;

        NativeAdrenoAbiQueueReply q0{}, q1{}, q2{};
        CHECK(p11.client.createQueue(&q0) == kIOReturnSuccess);
        CHECK(p11.client.createQueue(&q1) == kIOReturnSuccess);
        CHECK(p11.client.createQueue(&q2) == kIOReturnSuccess);

        /* A low job of its own memory takes ring=1, and its queue's next jobs follow it there while it runs. */
        NativeAdrenoAbiSubmitManifest mOwn{};
        mOwn.base.queue = q1.queue; mOwn.base.buffer_count = 1;
        mOwn.base.buffers[0] = {ib11.handle, 0x800000, 16};
        mOwn.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        NativeAdrenoAbiSubmitReply repOwn{};
        CHECK(p11.client.setPriority(2, 2) == kIOReturnSuccess);
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mOwn, sizeof(mOwn), &repOwn, sizeof(repOwn), &ringclock) == kIOReturnSuccess);
        CHECK(repOwn.fence == 1);

        /* 11a: Submit App job on ring=1 writing unrelated appB. */
        NativeAdrenoAbiSubmitManifest mApp{};
        mApp.base.queue = q1.queue; mApp.base.buffer_count = 1;
        mApp.base.buffers[0] = {ib11.handle, 0x800000, 16};
        mApp.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        mApp.manifest_seq = 1; mApp.access_count = 1;
        mApp.accesses[0] = {appB, 0, makePagesFlags(3, NativeAdrenoAccessFlagWrite), 0};
        NativeAdrenoAbiSubmitReply repApp{};
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mApp, sizeof(mApp), &repApp, sizeof(repApp), &ringclock) == kIOReturnSuccess);
        CHECK(repApp.fence == 2);

        /* 11b: Submit WS job on ring=0 writing scanout surface S (priority=0 -> high -> ring=0). */
        NativeAdrenoAbiSubmitManifest mWs{};
        mWs.base.queue = q0.queue; mWs.base.buffer_count = 1;
        mWs.base.buffers[0] = {ib11.handle, 0x800000, 16};
        mWs.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        mWs.manifest_seq = 2; mWs.access_count = 1;
        mWs.accesses[0] = {surfS, 0, makePagesFlags(3, NativeAdrenoAccessFlagWrite), 0};
        NativeAdrenoAbiSubmitReply repWs{};
        CHECK(p11.client.setPriority(0, 0) == kIOReturnSuccess); /* high -> ring 0 */
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mWs, sizeof(mWs), &repWs, sizeof(repWs), &ringclock) == kIOReturnSuccess);
        CHECK(repWs.fence == 3);

        /* Query for surface S while both jobs are pending: ring=0 target=3, ring=1 target=0 (NOT blocked by appB!). */
        NativeAdrenoSurfaceFenceInfo sfi{};
        CHECK(p11.execbuf.surfaceFenceProgress(sPa0, sPa1, sPa2, &sfi));
        CHECK(sfi.global_submitted == 3 && sfi.global_retired == 0);
        CHECK(sfi.surf_target[0] == 3 && sfi.surf_target[1] == 0);
        CHECK((sfi.flags & (1u << 0)) == 0); /* no fallback */
        CHECK((sfi.flags & (1u << 1)) != 0 && (sfi.flags & (1u << 2)) == 0);

        /* Now ring=0 completes fence 3 while ring=1 (fence 1) is STILL running:
         * global_retired stays 0 (< 3), yet surface S has ring_done[0] >= surf_target[0] and surf_target[1]==0! */
        fencemem[1] = 3;
        CHECK(p11.execbuf.surfaceFenceProgress(sPa0, sPa1, sPa2, &sfi));
        CHECK(sfi.global_retired == 0);
        CHECK(sfi.ring_done[0] == 3 && sfi.ring_done[1] == 0);
        CHECK(sfi.surf_target[0] == 0 && sfi.surf_target[1] == 0);

        /* 11c: Cross-ring write to surfS on ring=1 (matched via last_pa too) -> must capture surf_target[1]! */
        mApp.manifest_seq = 3;
        mApp.accesses[0] = {surfS, 0, makePagesFlags(3, NativeAdrenoAccessFlagWrite), 0};
        NativeAdrenoAbiSubmitReply repCross{};
        CHECK(p11.client.setPriority(2, 2) == kIOReturnSuccess);
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mApp, sizeof(mApp), &repCross, sizeof(repCross), &ringclock) == kIOReturnSuccess);
        CHECK(repCross.fence == 4);
        CHECK(p11.execbuf.surfaceFenceProgress(0x99999000ULL, 0ULL, sPa2, &sfi));
        CHECK(sfi.surf_target[1] == 4 && (sfi.flags & (1u << 2)) != 0);

        /* A ring=0 job that reads surfS waits for that writer: a compositor would show the surface before the frame is in it. */
        mWs.manifest_seq = 4;
        mWs.accesses[0] = {surfS, 0, makePagesFlags(3, NativeAdrenoAccessFlagRead), 0};
        CHECK(p11.client.setPriority(0, 0) == kIOReturnSuccess);
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mWs, sizeof(mWs), &repWs, sizeof(repWs), &ringclock) == kIOReturnBusy);
        CHECK(p11.client.blockedSurfaceFence() == 4 && !p11.client.blockedScanoutSurface());

        /* 11d: Incomplete manifest on ring=1 -> conservative fallback matches ANY surface! */
        fence1mem[1] = 4;
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mWs, sizeof(mWs), &repWs, sizeof(repWs), &ringclock) == kIOReturnSuccess);
        CHECK(repWs.fence == 5);
        fencemem[1] = 5;
        CHECK(p11.execbuf.retireCompleted() == kIOReturnSuccess);
        /* q1 has reached a surface: with nothing of it on ring=1, its next job takes ring=0 at any priority. */
        CHECK(p11.client.setPriority(2, 2) == kIOReturnSuccess);
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mOwn, sizeof(mOwn), &repOwn, sizeof(repOwn), &ringclock) == kIOReturnSuccess);
        CHECK(repOwn.fence == 6 && p11.ring.lastSubmitted() == 6);
        fencemem[1] = 6;
        CHECK(p11.execbuf.retireCompleted() == kIOReturnSuccess);
        mOwn.base.queue = q2.queue;
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmitManifest, &mOwn, sizeof(mOwn), &repOwn, sizeof(repOwn), &ringclock) == kIOReturnSuccess);
        CHECK(repOwn.fence == 7 && ring1.lastSubmitted() == 7);
        NativeAdrenoAbiSubmit mInc{};
        mInc.queue = q2.queue; mInc.buffer_count = 1;
        mInc.buffers[0] = {ib11.handle, 0x800000, 16};
        NativeAdrenoAbiSubmitReply repInc{};
        CHECK(p11.client.setPriority(2, 2) == kIOReturnSuccess);
        CHECK(p11.client.dispatch(NativeAdrenoMethodSubmit, &mInc, sizeof(mInc), &repInc, sizeof(repInc), &ringclock) == kIOReturnSuccess);
        CHECK(repInc.fence == 8);
        CHECK(p11.execbuf.surfaceFenceProgress(0x77777000ULL, 0ULL, 0ULL, &sfi));
        CHECK(sfi.surf_target[1] == 8 && (sfi.flags & (1u << 0)) != 0); /* fallback bit set */

        fence1mem[1] = 8;
        CHECK(p11.execbuf.retireCompleted() == kIOReturnSuccess);
        NativeAdrenoAbiQueue cq0{q0.queue}, cq1{q1.queue}, cq2{q2.queue};
        CHECK(p11.client.closeQueue(&cq0) == kIOReturnSuccess);
        CHECK(p11.client.closeQueue(&cq1) == kIOReturnSuccess);
        CHECK(p11.client.closeQueue(&cq2) == kIOReturnSuccess);
        for (uint64_t h : {ib11.handle, surfS, appB}) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p11.client.freeBo(&fr) == kIOReturnSuccess);
        }
        CHECK(p11.client.close() == kIOReturnSuccess);
    }

    /* ===== Test 12: M4.8 P0-B1 gpu-impw-seed-skip (cases 1..9) + Test 13: 3D-4 SurfaceGenTable ===== */
    {
        Path p12{};
        initPath(p12, 0); /* stats_slot=0 (WindowServer) */
        native_adreno_maint_scoped = 1;
        native_adreno_impw_seed_skip = 1;
        resetObs3Stats();
        NativeAdrenoAbiQueueReply q12{};
        CHECK(p12.client.createQueue(&q12) == kIOReturnSuccess);
        NativeAdrenoAbiBoAlloc ib_a{4096, 12, 0};
        NativeAdrenoAbiBoAllocReply ib12{};
        CHECK(p12.client.allocBo(&ib_a, &ib12) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap ib_m{ib12.handle, 0x800000, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply ib_mr{};
        CHECK(p12.client.mapBo(&ib_m, &ib_mr) == kIOReturnSuccess);

        const uint64_t physS1 = fixture.next_physical;
        const uint64_t boS1 = importWritable(p12, 0x30000000, 65536, 0x900000);
        const uint64_t boS2 = importWritable(p12, 0x31000000, 16384, 0x920000);
        auto makeSeedMan = [&](uint32_t seq, uint64_t h, uint32_t off_p, uint32_t cnt_p, uint32_t acc_bits, uint64_t cpu_tag) {
            NativeAdrenoAbiSubmitManifest m{};
            m.base.queue = q12.queue; m.base.buffer_count = 1;
            m.base.buffers[0] = {ib12.handle, 0x800000, 16};
            m.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
            m.manifest_seq = seq; m.access_count = 1;
            m.accesses[0] = {h, off_p, cnt_p | acc_bits, cpu_tag};
            return m;
        };
        const uint64_t tag1 = (1ULL << 63) | 100ULL;
        const uint64_t tag2 = (1ULL << 63) | 101ULL;
        NativeAdrenoAbiSubmitReply rep{};

        /* 12.1: First submit after map() ALWAYS cleans (last_cleaned_cpu_tag == 0). */
        uint64_t prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m1 = makeSeedMan(1, boS1, 0, 8, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m1, sizeof(m1), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        CHECK(native_adreno_obs3_stats[0][24] == 0);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.2: Second submit same cpu_tag + covered sub-range [2,6) READ -> SKIPS in mode=1! */
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m2 = makeSeedMan(2, boS1, 2, 4, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m2, sizeof(m2), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls);
        CHECK(native_adreno_obs3_stats[0][24] == 1 && native_adreno_obs3_stats[0][25] == 16);
        CHECK(native_adreno_obs3_stats[1][24] == 1 && native_adreno_obs3_stats[1][25] == 16);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.3a: Touching extension [8,12) -> cleans, merges to [0,12); then [0,12) skips! */
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m3a = makeSeedMan(3, boS1, 8, 4, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m3a, sizeof(m3a), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m3b = makeSeedMan(4, boS1, 0, 12, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m3b, sizeof(m3b), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.3b: Disjoint gap [14,16) -> cleans and replaces [14,16) (must NOT over-claim [12,14) gap!). */
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m3c = makeSeedMan(5, boS1, 14, 2, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m3c, sizeof(m3c), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m3d = makeSeedMan(6, boS1, 12, 2, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m3d, sizeof(m3d), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.4: Same cpu_tag + WRITE: cleans in mode=1, skips WorkSubmit in mode=2, WorkComplete ALWAYS runs! */
        auto m4a = makeSeedMan(7, boS1, 0, 16, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m4a, sizeof(m4a), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m4w = makeSeedMan(8, boS1, 0, 16, NativeAdrenoAccessFlagWrite, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m4w, sizeof(m4w), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        uint64_t compKibBefore = native_adreno_obs3_stats[0][17];
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][17] == compKibBefore + 64);

        native_adreno_impw_seed_skip = 2;
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        compKibBefore = native_adreno_obs3_stats[0][17];
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m4w, sizeof(m4w), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(native_adreno_obs3_stats[0][17] == compKibBefore + 64);
        native_adreno_impw_seed_skip = 1;

        /* 12.5: New cpu_tag (seed or cpu_write_gen bump) ALWAYS cleans. */
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m5 = makeSeedMan(9, boS1, 0, 16, NativeAdrenoAccessFlagRead, tag2);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m5, sizeof(m5), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.6: cpu_tag == 0 (non-IOSurface no-copy) NEVER skips. */
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        auto m6 = makeSeedMan(10, boS1, 0, 16, NativeAdrenoAccessFlagRead, 0);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m6, sizeof(m6), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.7: AliasEdge peer propagates with cpu_tag = 0 -> ALWAYS cleans peer. */
        auto m7prime = makeSeedMan(11, boS1, 0, 16, NativeAdrenoAccessFlagRead, tag2);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7prime, sizeof(m7prime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        const uint64_t savedPhys12 = fixture.next_physical;
        fixture.next_physical = physS1;
        const uint64_t boS1Alias = importWritable(p12, 0x30000000, 65536, 0x940000);
        fixture.next_physical = savedPhys12;
        auto m7aliasPrime = makeSeedMan(12, boS1Alias, 0, 16, NativeAdrenoAccessFlagRead, tag2);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7aliasPrime, sizeof(m7aliasPrime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7prime, sizeof(m7prime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] >= prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        NativeAdrenoAbiBoFree frAlias{boS1Alias};
        CHECK(p12.client.freeBo(&frAlias) == kIOReturnSuccess);

        /* 12.8: Incomplete fallback (!complete) resets last_cleaned_cpu_tag = 0. */
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7prime, sizeof(m7prime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        NativeAdrenoAbiSubmit mInc12{};
        mInc12.queue = q12.queue; mInc12.buffer_count = 1; mInc12.buffers[0] = {ib12.handle, 0x800000, 16};
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmit, &mInc12, sizeof(mInc12), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7prime, sizeof(m7prime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

        /* 12.9: gpu-impw-seed-skip=0 kill-switch disables skipping completely. */
        native_adreno_impw_seed_skip = 0;
        prevCleanCalls = native_adreno_maint_kind[NativeAdrenoKindImportWritten][0];
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &m7prime, sizeof(m7prime), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(native_adreno_maint_kind[NativeAdrenoKindImportWritten][0] == prevCleanCalls + 1);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        native_adreno_impw_seed_skip = 1;

        /* ===== Test 13: M4.8 3D-4 SurfaceGenTable + NativeAdrenoMethodGetSurfaceGen (20) ===== */
        auto queryGen = [&](uint64_t handle) {
            NativeAdrenoAbiSurfaceGenQuery q{handle};
            NativeAdrenoAbiSurfaceGenReply r{};
            CHECK(p12.client.dispatch(NativeAdrenoMethodGetSurfaceGen, &q, sizeof(q), &r, sizeof(r), &ringclock) == kIOReturnSuccess);
            return r.gen;
        };
        CHECK(queryGen(ib12.handle) == 0);
        const uint64_t gS2_0 = queryGen(boS2);
        CHECK(gS2_0 != 0 && (gS2_0 & 0xffffffffULL) == 0);
        auto mReadS2 = makeSeedMan(20, boS2, 0, 4, NativeAdrenoAccessFlagRead, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &mReadS2, sizeof(mReadS2), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        CHECK(queryGen(boS2) == gS2_0);
        const uint64_t gS1_before = queryGen(boS1);
        auto mWriteS2 = makeSeedMan(21, boS2, 0, 4, NativeAdrenoAccessFlagWrite, tag1);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &mWriteS2, sizeof(mWriteS2), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        const uint64_t gS2_1 = queryGen(boS2);
        CHECK(gS2_1 == gS2_0 + 1);
        CHECK(queryGen(boS1) == gS1_before);
        CHECK(p12.client.dispatch(NativeAdrenoMethodSubmit, &mInc12, sizeof(mInc12), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        const uint64_t gS2_2 = queryGen(boS2);
        CHECK((gS2_2 >> 32) == (gS2_1 >> 32) + 1 && (gS2_2 & 0xffffffffULL) == (gS2_1 & 0xffffffffULL));

        /* ===== Test 14: M4.8 Wave 2 R1-1 (coherent alloc skip) + R1-2 (unmap acquire skip) ===== */
        /* 14.1 R1-1: prepareSystem & allocateSystem skip zero-fill clean when coherent=true. */
        {
            const unsigned physBefore = gPhysMaintCalls;
            NativeAdrenoSystemPages sp{};
            CHECK(NativeAdrenoMemory::prepareSystem(16384, false, &sp, 0, true) == kIOReturnSuccess);
            CHECK(gPhysMaintCalls == physBefore && !sp.cleaned);
            NativeAdrenoMemory cohMem;
            CHECK(cohMem.allocateSystem(16384, 40, 16384, false, &sp, true) == kIOReturnSuccess);
            CHECK(gPhysMaintCalls == physBefore);
            CHECK(cohMem.release() == kIOReturnSuccess);
            /* Non-coherent default still cleans! */
            NativeAdrenoSystemPages sp2{};
            CHECK(NativeAdrenoMemory::prepareSystem(16384, false, &sp2, 0, false) == kIOReturnSuccess);
            CHECK(gPhysMaintCalls == physBefore + 1 && sp2.cleaned);
            NativeAdrenoMemory::discardSystem(&sp2);
        }

        /* 14.2 R1-2: impw BOs that were never GPU-written OR whose GPU writes retired skip unmap dc civac. */
        {
            const uint64_t boRo = importWritable(p12, 0x35000000, 16384, 0x960000);
            auto mRo = makeSeedMan(22, boRo, 0, 4, NativeAdrenoAccessFlagRead, tag1);
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &mRo, sizeof(mRo), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
            gPhysLog.clear();
            NativeAdrenoAbiBoFree frRo{boRo};
            CHECK(p12.client.freeBo(&frRo) == kIOReturnSuccess);
            CHECK(gPhysLog.empty()); /* 0 dc civac on unmap of READ-only impw BO */

            /* GPU-written impw BO whose job retired via acquireImportedScoped also skips unmap dc civac. */
            gPhysLog.clear();
            NativeAdrenoAbiBoFree frS2{boS2};
            CHECK(p12.client.freeBo(&frS2) == kIOReturnSuccess);
            CHECK(gPhysLog.empty());

            /* GPU-written impw BO unmapped while job is STILL unacquired (fail-safe) STILL runs dc civac! */
            const uint64_t boUnacq = importWritable(p12, 0x36000000, 16384, 0x970000);
            auto mW = makeSeedMan(23, boUnacq, 0, 4, NativeAdrenoAccessFlagWrite, tag1);
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &mW, sizeof(mW), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            gPhysLog.clear();
            NativeAdrenoAbiBoFree frUnacq{boUnacq};
            CHECK(p12.client.freeBo(&frUnacq) == kIOReturnSuccess);
            CHECK(!gPhysLog.empty());
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
        }

        /* 15.1 M4.9 (#767 Fix #3): Method 19 wire ABI discrimination (HasCpuTags=0 -> 60x16B legacy; HasCpuTags=1 -> 40x24B). */
        {
            /* Legacy 16 B layout: 2 entries at 16 B stride + boundary 60 ok / 61 rejected. */
            NativeAdrenoAbiSubmitManifest leg{};
            leg.base.queue = q12.queue;
            leg.base.buffer_count = 1;
            leg.base.buffers[0] = {ib12.handle, 0x800000, 16};
            leg.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete; /* HasCpuTags == 0 */
            leg.manifest_seq = 50;
            NativeAdrenoAbiSubmitAccessLegacy legEntries[NativeAdrenoAbiMaxManifestLegacyAccesses]{};
            for (uint32_t i = 0; i < 60; ++i) {
                legEntries[i] = {boS1, 0, 4u | NativeAdrenoAccessFlagRead};
            }
            leg.access_count = 60;
            memcpy(leg.accesses, legEntries, 60 * sizeof(NativeAdrenoAbiSubmitAccessLegacy));
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &leg, sizeof(leg), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);

            leg.access_count = 61;
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &leg, sizeof(leg), &rep, sizeof(rep), &ringclock) == kIOReturnBadArgument);

            /* Verify entry[1] at 16 B offset is parsed as a real GPU WRITE (not misread at 24 B stride!). */
            const uint64_t gBeforeLeg = queryGen(boS1);
            leg.access_count = 2;
            leg.manifest_seq = 51;
            legEntries[0] = {ib12.handle, 0, 1u | NativeAdrenoAccessFlagRead};
            legEntries[1] = {boS1, 0, 4u | NativeAdrenoAccessFlagWrite};
            memset(leg.accesses, 0, sizeof(leg.accesses));
            memcpy(leg.accesses, legEntries, 2 * sizeof(NativeAdrenoAbiSubmitAccessLegacy));
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &leg, sizeof(leg), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
            const uint64_t gAfterLeg = queryGen(boS1);
            CHECK(gAfterLeg != gBeforeLeg && (gAfterLeg >> 32) == (gBeforeLeg >> 32));

            /* Seeded 24 B layout: 40 ok / 41 rejected. */
            NativeAdrenoAbiSubmitManifest seedM{};
            seedM.base.queue = q12.queue;
            seedM.base.buffer_count = 1;
            seedM.base.buffers[0] = {ib12.handle, 0x800000, 16};
            seedM.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
            seedM.manifest_seq = 52;
            for (uint32_t i = 0; i < 40; ++i) seedM.accesses[i] = {boS1, 0, 4u | NativeAdrenoAccessFlagRead, tag1};
            seedM.access_count = 40;
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &seedM, sizeof(seedM), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
            seedM.access_count = 41;
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &seedM, sizeof(seedM), &rep, sizeof(rep), &ringclock) == kIOReturnBadArgument);
        }

        /* 15.2 M4.9 (#767 Fix #4): SurfaceGenTable byte_len + device-global partial imported alias detection. */
        {
            CHECK(!p12.execbuf.hasPartialImportedAlias() && p12.execbuf.partialImportedAliasPages() == 0);
            /* Whole-IOSurface second import with identical {first,mid,last,byte_len} -> still 0 partial aliases! */
            fixture.next_physical = physS1;
            const uint64_t boWhole2 = importWritable(p12, 0x37000000, 65536, 0x980000);
            CHECK(!p12.execbuf.hasPartialImportedAlias() && p12.execbuf.partialImportedAliasPages() == 0);

            /* Partial sub-range import (4 KiB slice of physS1 16 KiB backing) -> triggers partial alias! */
            fixture.next_physical = physS1 + 8192;
            const uint64_t boPartial = importWritable(p12, 0x38000000, 4096, 0x990000);
            CHECK(p12.execbuf.hasPartialImportedAlias() && p12.execbuf.partialImportedAliasPages() == 1);

            /* GPU write to boPartial MUST bump overflow_gen so boS1 querySurfaceGen() changes! */
            NativeAdrenoAbiSurfaceGenQuery qS1{boS1};
            NativeAdrenoAbiSurfaceGenReply rBefore{}, rAfter{};
            CHECK(p12.client.dispatch(NativeAdrenoMethodGetSurfaceGen, &qS1, sizeof(qS1), &rBefore, sizeof(rBefore), &ringclock) == kIOReturnSuccess);
            auto mPart = makeSeedMan(53, boPartial, 0, 1, NativeAdrenoAccessFlagWrite, tag1);
            CHECK(p12.client.dispatch(NativeAdrenoMethodSubmitManifest, &mPart, sizeof(mPart), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
            fencemem[1] = rep.fence; CHECK(p12.execbuf.retireCompleted() == kIOReturnSuccess);
            CHECK(p12.client.dispatch(NativeAdrenoMethodGetSurfaceGen, &qS1, sizeof(qS1), &rAfter, sizeof(rAfter), &ringclock) == kIOReturnSuccess);
            CHECK((rAfter.gen >> 32) > (rBefore.gen >> 32));

            /* Unmap all three sharing physS1 -> partial alias count returns cleanly to 0. */
            for (uint64_t h : {boPartial, boWhole2}) {
                NativeAdrenoAbiBoFree fr{h};
                CHECK(p12.client.freeBo(&fr) == kIOReturnSuccess);
            }
        }

        /* 15.3 M4.9 (R2-1): NativeAdrenoParamsStatusPage advertisement toggle. */
        {
            NativeAdrenoAbiParams qp{};
            NativeAdrenoUserClient::setStatusPageEnabled(false);
            CHECK(p12.client.query(&qp) == kIOReturnSuccess && !(qp.flags & NativeAdrenoParamsStatusPage));
            CHECK((qp.flags & NativeAdrenoParamsSubmitManifestFlex) != 0);
            NativeAdrenoUserClient::setStatusPageEnabled(true);
            CHECK(p12.client.query(&qp) == kIOReturnSuccess && (qp.flags & NativeAdrenoParamsStatusPage));
            NativeAdrenoUserClient::setStatusPageEnabled(false);
        }

        NativeAdrenoAbiQueue cq12{q12.queue};
        CHECK(p12.client.closeQueue(&cq12) == kIOReturnSuccess);
        for (uint64_t h : {ib12.handle, boS1}) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p12.client.freeBo(&fr) == kIOReturnSuccess);
        }
        CHECK(!p12.execbuf.hasPartialImportedAlias() && p12.execbuf.partialImportedAliasPages() == 0);
        CHECK(p12.client.close() == kIOReturnSuccess);
    }

    /* ===== Test 16: Method 21 NativeAdrenoMethodSubmitManifestFlex (120-BO WS composite + 168 max + rejections) ===== */
    {
        resetObs3Stats();
        native_adreno_maint_all = 0;
        native_adreno_maint_scoped = 1;
        native_adreno_impw_seed_skip = 1;

        Path p16{};
        initPathSized(p16, 0 /* WS */, 0x1000000 /* 16 MiB */, 4096);
        NativeAdrenoAbiBoAlloc ib_a{4096, 12, 0};
        NativeAdrenoAbiBoAllocReply ib16{};
        CHECK(p16.client.allocBo(&ib_a, &ib16) == kIOReturnSuccess);
        NativeAdrenoAbiBoMap ib_m{ib16.handle, 0x800000, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply ib_mr{};
        CHECK(p16.client.mapBo(&ib_m, &ib_mr) == kIOReturnSuccess);

        std::vector<uint64_t> bos(120, 0);
        for (uint32_t i = 0; i < 120; ++i) {
            bos[i] = importWritable(p16, 0x50000000ULL + (uint64_t)i * 0x10000ULL,
                                    16384ULL /* 4 pages */,
                                    0x900000ULL + (uint64_t)i * 0x10000ULL);
        }

        auto packFlex = [](const NativeAdrenoAbiSubmitManifestFlexHdr &hdr,
                           const NativeAdrenoAbiSubmitBuffer *ibs,
                           const NativeAdrenoAbiSubmitAccess *accs) {
            std::vector<uint8_t> buf(sizeof(hdr) +
                (size_t(hdr.buffer_count) + size_t(hdr.access_count)) * 24, 0);
            std::memcpy(buf.data(), &hdr, sizeof(hdr));
            if (hdr.buffer_count)
                std::memcpy(buf.data() + sizeof(hdr), ibs, size_t(hdr.buffer_count) * 24);
            if (hdr.access_count)
                std::memcpy(buf.data() + sizeof(hdr) + size_t(hdr.buffer_count) * 24,
                            accs, size_t(hdr.access_count) * 24);
            return buf;
        };

        const uint64_t ctag = (1ULL << 63) | 777ULL;
        NativeAdrenoAbiSubmitBuffer ibBuf{ib16.handle, 0x800000, 64};
        std::vector<NativeAdrenoAbiSubmitAccess> acc120(120);
        for (uint32_t i = 0; i < 119; ++i) {
            acc120[i] = {bos[i], 0, makePagesFlags(4, NativeAdrenoAccessFlagRead), ctag};
        }
        acc120[119] = {bos[119], 0, makePagesFlags(4, NativeAdrenoAccessFlagRead | NativeAdrenoAccessFlagWrite), ctag};

        NativeAdrenoAbiSubmitManifestFlexHdr hdr{};
        hdr.buffer_count = 1;
        hdr.access_count = 120;
        hdr.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        hdr.manifest_seq = 1;
        auto wire1 = packFlex(hdr, &ibBuf, acc120.data());
        CHECK(wire1.size() == 48 + 121 * 24);

        NativeAdrenoAbiSubmitReply rep{};
        gPhysLog.clear();
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wire1.data(), wire1.size(), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(rep.fence == 1);
        CHECK(native_adreno_obs3_stats[1][1] == 1 && native_adreno_obs3_stats[1][2] == 1); /* with_manifest & complete! */
        CHECK(native_adreno_obs3_stats[1][19] == 120); /* max_accesses_seen == 120 (> 40!) */
        CHECK(native_adreno_obs3_stats[1][24] == 0);   /* frame 1 cold clean */
        fencemem[1] = rep.fence;
        CHECK(p16.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Frame 2: same 119 RO cpu_tags -> ALL 119 RO surfaces MUST skip dc cvac (only 1 RW scanout surface cleaned)! */
        hdr.manifest_seq = 2;
        auto wire2 = packFlex(hdr, &ibBuf, acc120.data());
        gPhysLog.clear();
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wire2.data(), wire2.size(), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        CHECK(rep.fence == 2);
        CHECK(native_adreno_obs3_stats[1][2] == 2);
        CHECK(native_adreno_obs3_stats[1][24] == 119);        /* 119 seed skips! */
        CHECK(native_adreno_obs3_stats[1][25] == 119 * 16);   /* 119 * 16 KiB skipped! */
        uint64_t f2_bytes = 0;
        for (const auto &ev : gPhysLog) f2_bytes += ev.bytes;
        CHECK(f2_bytes == 16384ULL); /* ONLY bos[119] (16 KiB RW) cleaned on submit! */
        fencemem[1] = rep.fence;
        CHECK(p16.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Boundary capacities: 8 IBs + 160 accesses == 168 (4080 B) and 32 IBs + 136 accesses == 168 (4080 B). */
        std::vector<NativeAdrenoAbiSubmitBuffer> ibs32(32, ibBuf);
        std::vector<NativeAdrenoAbiSubmitAccess> acc160(160, acc120[0]);
        hdr.buffer_count = 8; hdr.access_count = 160; hdr.manifest_seq = 3;
        auto wireMaxAcc = packFlex(hdr, ibs32.data(), acc160.data());
        CHECK(wireMaxAcc.size() == NativeAdrenoAbiMaxManifestFlexWireBytes);
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wireMaxAcc.data(), wireMaxAcc.size(), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p16.execbuf.retireCompleted() == kIOReturnSuccess);

        hdr.buffer_count = 32; hdr.access_count = 136; hdr.manifest_seq = 4;
        auto wireMaxIb = packFlex(hdr, ibs32.data(), acc160.data());
        CHECK(wireMaxIb.size() == NativeAdrenoAbiMaxManifestFlexWireBytes);
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wireMaxIb.data(), wireMaxIb.size(), &rep, sizeof(rep), &ringclock) == kIOReturnSuccess);
        fencemem[1] = rep.fence; CHECK(p16.execbuf.retireCompleted() == kIOReturnSuccess);

        /* Strict wire rejections: 0 IBs, >32 IBs, >160 accesses, >168 sum, non-zero reserved, bad flags, mismatched size. */
        NativeAdrenoAbiSubmitReply badRep{0xdeadbeefULL};
        hdr.buffer_count = 0; hdr.access_count = 1;
        auto w0 = packFlex(hdr, ibs32.data(), acc160.data());
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, w0.data(), w0.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);
        CHECK(badRep.fence == 0xdeadbeefULL);

        hdr.buffer_count = 33; hdr.access_count = 0;
        std::vector<uint8_t> w33(48 + 33 * 24, 0);
        std::memcpy(w33.data(), &hdr, sizeof(hdr));
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, w33.data(), w33.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        hdr.buffer_count = 1; hdr.access_count = 161;
        std::vector<uint8_t> w161(48 + 162 * 24, 0);
        std::memcpy(w161.data(), &hdr, sizeof(hdr));
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, w161.data(), w161.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        hdr.buffer_count = 9; hdr.access_count = 160; /* sum 169 > 168 */
        std::vector<uint8_t> w169(48 + 169 * 24, 0);
        std::memcpy(w169.data(), &hdr, sizeof(hdr));
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, w169.data(), NativeAdrenoAbiMaxManifestFlexWireBytes, &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        hdr.buffer_count = 1; hdr.access_count = 1; hdr.reserved = 1;
        auto wRes = packFlex(hdr, &ibBuf, acc160.data());
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wRes.data(), wRes.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        hdr.reserved = 0; hdr.manifest_flags = (1u << 31);
        auto wFlg = packFlex(hdr, &ibBuf, acc160.data());
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wFlg.data(), wFlg.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        hdr.manifest_flags = NativeAdrenoManifestFlagHasManifest | NativeAdrenoManifestFlagComplete | NativeAdrenoManifestFlagHasCpuTags;
        auto wOk = packFlex(hdr, &ibBuf, acc160.data());
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wOk.data(), wOk.size() - 1, &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);
        wOk.resize(wOk.size() + 24, 0);
        CHECK(p16.client.dispatch(NativeAdrenoMethodSubmitManifestFlex, wOk.data(), wOk.size(), &badRep, sizeof(badRep), &ringclock) == kIOReturnBadArgument);

        for (uint64_t h : bos) {
            NativeAdrenoAbiBoFree fr{h};
            CHECK(p16.client.freeBo(&fr) == kIOReturnSuccess);
        }
        NativeAdrenoAbiBoFree frIb{ib16.handle};
        CHECK(p16.client.freeBo(&frIb) == kIOReturnSuccess);
        CHECK(p16.client.close() == kIOReturnSuccess);
    }

    std::printf("PASS: test_obs3_manifest (OBS-3 ABI/audit + OPT-A1 scoped + zero-cap alias tracker 10a..10d + OPT-E1 surface fence 11a..11d + M4.8 P0-B1 12.1..12.9 + 3D-4 SurfaceGenTable 13 + Wave2 R1-1/R1-2 14 + Method 21 SubmitManifestFlex 16)\n");
    return 0;
}

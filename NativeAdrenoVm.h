/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_VM_H
#define NATIVE_ADRENO_VM_H
#include "NativeAdrenoABI.h"
#include "NativeAdrenoSmmuMemory.h"
#include "ArmSmmu4KStreams.h"
#include "NativeAdrenoHandleIndex.h"
#include "NativeAdrenoPhysPageIndex.h"
struct NativeAdrenoVmRegion {
    NativeAdrenoTablePages *tables;
    ArmSmmu4KLiveArena *arena;
    ArmSmmu4KLiveState *state;
};
struct NativeAdrenoVmResult {
    ArmSmmu4KStatus operation,quarantine;
    size_t completed_spans;
    bool complete;
};
/* Kernel-owned BO mapping transactions, not a userspace ABI or GPU scheduler.
 * Attach only under the actual bank/ASID/stream and powered-MMIO lease, with
 * fault IRQ handling installed and empty native4K arenas already active.
 * The real table allocations, context/streams and BO objects remain retained
 * by the owning driver. No implicit destructor cleanup; detach must succeed.
 * Serialize all methods, table updates and submission under the DRIVER gate.
 * ALL masters must stay genuinely quiesced through each map/unmap transaction.
 * Job counts are lifetime accounting; neither they nor these APIs are fences.
 * Each active region is audited, including the unmodified peer. Partial failure
 * keeps every old/new BO reference, poisons both arenas and attempts to FAULT
 * only the owned streams. Uncertain resources require independent real reset.
 * No VM may be advertised to apps until per-client isolation, submission
 * validation/protection, genuine IRQ fences and reset are implemented. */
/* Board hook for sampleWord(): reads one aligned word of physical memory through a fresh uncached mapping; 0 on success. */
extern "C" int (*native_adreno_dram_read32)(uint64_t physical,uint32_t *value);
/* The board's reader through the kernel's cacheable physical aperture (null on the host: the BO's own mapping is read). */
extern "C" int (*native_adreno_cached_read32)(uint64_t physical,uint32_t *value);
/* Board hook for auditRange(): [physical, physical+bytes), whole 64-byte lines inside one page, as the cacheable physical aperture and
 * DRAM (a fresh uncached mapping) read it. A line that differs is cleaned and invalidated and DRAM read again: when DRAM then holds the
 * cached copy the line was dirty (*dirty), when DRAM is unchanged it was a stale clean copy (*stale). 0 on success. */
extern "C" int (*native_adreno_line_audit)(uint64_t physical,size_t bytes,uint32_t *dirty,uint32_t *stale);
/* What a mapping is, for the maintenance counters: the rows of native_adreno_maint_kind. */
enum NativeAdrenoMappingKind : unsigned {
    NativeAdrenoKindDriver,          /* the driver's own synchronized buffer (NativeAdrenoMemory::declareSynchronized) */
    NativeAdrenoKindSystemWc,        /* a user BO of system memory, write-combined */
    NativeAdrenoKindSystemCached,    /* a user BO of system memory with the default attribute */
    NativeAdrenoKindKernel,          /* kernel-mapped memory nobody declared synchronized (a contiguous user BO, a board's buffer) */
    NativeAdrenoKindImportRead,      /* an import the GPU only reads */
    NativeAdrenoKindImportWritten,   /* an import the GPU writes */
    NativeAdrenoKindImportUncached,  /* an import whose owner maps it non-cacheable */
    NativeAdrenoKindCount
};
/* CPU cache maintenance at submissions by kind of mapping: [kind][0] mappings maintained, [1] their KiB, [2] mappings left alone
 * (coherent, non-cacheable for the CPU, or synchronized by their writers). */
extern "C" volatile uint64_t native_adreno_maint_kind[8][3];
/* The passes over a VM's mappings: [0] submissions, [1] mappings their passes visited, [2] mappings the VMs held at those submissions,
 * [3] completions, [4] mappings their passes visited, [5] times every mapping was classified again (a mode changed), [6] mappings the
 * write-combine re-assertion visited. */
extern "C" volatile uint64_t native_adreno_maint_walk[8];
/* Synchronized driver memory left out of the maintenance at [0] a map and [1] an unmap. */
extern "C" volatile uint32_t native_adreno_sync_skips[2];
/* The audit of the synchronized driver buffers (NativeAdrenoVm::auditSynchronized): [0] audits, [1] lines compared, [2] dirty lines,
 * [3] stale clean lines, [4] the audit that found a dirty line or failed (0: never; from then on these buffers are maintained at every
 * map, unmap and submission again), [5] the last failure. */
extern "C" volatile uint32_t native_adreno_sync_audit[6];
/* gpu-maint-all=1 (read at the first use; ~0 until then), for a comparison on the machine: every pass visits every mapping of the VM
 * and the driver's own synchronized buffers are cleaned and invalidated at every map, unmap and submission like memory nobody
 * declared. */
extern "C" volatile uint32_t native_adreno_maint_all;
/* OPT-A1: gpu-maint-scoped=0/1 (read at first use; ~0 until then; default 1 after #678/#681 KEEP; overridden by gpu-maint-scoped=0 or gpu-maint-all=1). */
extern "C" volatile uint32_t native_adreno_maint_scoped;
/* M4.8 P0-B1: gpu-impw-seed-skip=0/1/2 (~0 until first use; default 2: skip WorkSubmit dc cvac on RO+RW
 * impw entries with matching cpu_tag and covered page range; 2: also skip WRITE WorkSubmit clean; 0: off).
 * WorkComplete acquireImportedScoped (dc civac) is never skipped in any mode. */
extern "C" volatile uint32_t native_adreno_impw_seed_skip;
/* OBS-3 submit manifest stats & OPT-A1 / P0-B1 scoped maintenance skip counters.
 * [0] = all processes, [1] = render server (WindowServer, stats_slot_ == 0).
 * Slots: 0 total, 1 with_manifest, 2 complete, 3 no_man, 4 unbound, 5 dgc, 6 heap,
 *        7 unres, 8 trunc, 9 alias_uncertain, 10 chunk_split, 11 inv_handle,
 *        12 actual_sub_kib, 13 scoped_sub_kib, 14 scoped_wholebo_kib, 15 scoped_ro_clean_kib,
 *        16 actual_comp_kib, 17 scoped_comp_kib, 18 alias_merged,
 *        19 max_accesses_seen, 20 max_care_impw_seen, 21 ws_pid,
 *        22 opt_a1_submit_skipped, 23 opt_a1_complete_skipped,
 *        24 p0b1_seed_skip_calls, 25 p0b1_seed_skip_kib. */
extern "C" volatile uint64_t native_adreno_obs3_stats[2][26];
struct NativeAdrenoManifestEntry {
    uint64_t vm_handle;
    uint32_t offset_pages;
    uint32_t page_count;
    uint8_t  access; /* bit0 READ, bit1 WRITE */
    uint64_t cpu_tag; /* M4.8 P0-B1: 0 = untracked/no-skip */
};
struct NativeAdrenoSubmitManifest {
    bool     has_manifest;
    bool     complete;
    bool     has_cpu_tags;
    uint32_t reasons; /* bits 0..7 wire reasons, bit 8 kernel_invalid_handle */
    uint32_t count;
    uint64_t seq;
    NativeAdrenoManifestEntry entries[NativeAdrenoAbiMaxManifestFlexAccesses];
};
static_assert(__is_trivially_copyable(NativeAdrenoSubmitManifest), "manifest snapshot trivially copyable");
/* OPT-E1: physical page identity of a GPU-written mapping captured at submit time. */
struct NativeAdrenoWriteTarget {
    uint64_t first_pa;
    uint64_t mid_pa;
    uint64_t last_pa;
    uint64_t byte_len;
};
class NativeAdrenoVm final {
    enum : uint8_t { AliasSelf = 1, AliasOwned = 2 };
    struct AliasEdge { uint32_t a, b; }; /* symmetric live imported alias pair (a < b, mappings_[] indices) */
    struct Mapping {
        NativeAdrenoMemory *memory=nullptr;
        uint64_t handle=0,iova=0;
        size_t spans=0,mapped_spans=0;
        unsigned permissions=0,writeback=0,shareability=0,jobs=0,upper=0;
        uint32_t care=UINT32_MAX;   /* its place in care_ (UINT32_MAX: not there) */
        uint8_t kind=0,work=0;      /* NativeAdrenoMappingKind, and the Work bits it was counted with */
        uint8_t alias_flags=0;      /* AliasSelf | AliasOwned */
        uint32_t alias_peers=0;     /* incident count in alias_edges_ */
        uint64_t phys_min=0,phys_max=0; /* [min physical, max physical+bytes) of mapped spans */
        uint64_t last_cleaned_cpu_tag=0; /* M4.8 P0-B1: last cpu_tag cleaned by publishForDevice */
        uint32_t cleaned_lo_page=0,cleaned_hi_page=0; /* half-open 4 KiB page range [lo, hi) cleaned for tag */
        uint32_t gpu_write_jobs=0; /* M4.8 R1-2: submitted GPU-write jobs not yet retired via acquireImported* */
        uint32_t maint_pins=0;     /* Active unlocked acquireDeviceWrites() passes pinning this mapping against unmap */
    };
    /* What the passes owe a mapping in the current mode: cleaning before a submission, invalidating after a completion, a look at
     * its pages' write-combined attribute; and how the counters took it (coherent at a submission, and at a completion). */
    enum : uint8_t {WorkSubmit=1,WorkComplete=2,WorkReassert=4,WorkAny=7,CountedCoherent=8,CountedCoherentWrite=16};
    /* The mappings a pass has work for (mappings_ slots, in no order): a submission, a completion and the re-assertion visit these
     * instead of every mapping. A render server holds thousands of write-combined BOs none of which a pass touches, and a pass per
     * submission over all of them is time under the driver's lock that grows with the client, not with its work. The list follows the
     * mode (IO coherence, the write-combined trust, the synchronized trust, gpu-maint-all): sync() classifies every mapping again when
     * the mode changed. */
    uint32_t *care_=nullptr;
    size_t care_count_=0;
    size_t kind_count_[NativeAdrenoKindCount]{},kind_work_[NativeAdrenoKindCount]{};   /* mapped objects by kind, and those with WorkSubmit */
    size_t submit_skips_=0,complete_skips_=0;   /* the mappings a submission and a completion leave alone as coherent */
    uint32_t vm_maint_pins_=0;                  /* total active maint_pins across mappings_ (O(1) submit conflict fastpath) */
    size_t reassert_count_=0;   /* M4.8 R1-3: live mappings with WorkReassert in care_ */
    uint32_t mode_=UINT32_MAX;
    uint32_t mode() const;
    void sync();
    void enlist(Mapping *);
    void delist(Mapping *);
    Mapping *mappings_=nullptr;
    NativeAdrenoHandleIndex index_;   /* live handle -> its mappings_ slot */
    NativeAdrenoPhysPageIndex phys_index_; /* lazy 4 KiB pfn4 -> owner/refcount for live imported mappings */
    AliasEdge *alias_edges_=nullptr;
    size_t alias_edges_count_=0,alias_edges_capacity_=0;
    uint32_t imported_count_=0,imported_aliases_owned_=0;
    bool alias_degraded_=false;
    bool addAliasEdge(uint32_t s1,uint32_t s2);
    void removeAliasEdgesFor(uint32_t slot);
    void trackImportedMap(Mapping *record,uint32_t my_slot,bool owns_any);
    void trackImportedUnmap(Mapping *record,uint32_t my_slot);
    size_t free_hint_=0;   /* no free mappings_ slot below it */
    size_t high_=0;   /* no live mappings_ slot at or above it: the walks over every mapping stop there */
    size_t class_spans_[16]{};   /* mapped spans per alias class, so a map counts the other classes without a walk */
    size_t import_spans_[16]{};   /* the imported mappings' ranges per alias class */
    NativeAdrenoVmRegion regions_[2]{};
    ArmSmmu4KLiveVisibility visibility_[2]{};
    ArmSmmu4KIo io_{};
    ArmSmmu4KContextConfig *context_=nullptr;
    ArmSmmu4KStreamState *streams_=nullptr;
    /* The mapped objects of each region by GPU address (mappings_ slots, the lower region's first): a map finds its place and a free
     * hole there. It replaced a sorted list of every mapped span (one per 4 KiB page of system memory, about a million), whose insert
     * moved the list's tail and whose growth copied it under the driver's lock (i fc8d9e7fe: BoMap held it up to 70 ms, 3.0 s in all). */
    uint32_t *order_=nullptr;
    size_t order_count_[2]{};
    /* One mapping's spans as the table transaction takes them, and the kit's physical-alias sort scratch
     * (ArmSmmu4KLiveArena::alias_scratch) for them: capacity_ entries each, grown to the largest mapping. */
    ArmSmmu4KRange *changes_=nullptr;
    uint32_t *alias_scratch_=nullptr;
    size_t capacity_=0,lower_count_=0,upper_count_=0,objects_=0;
    /* Both tables grow on demand with no limit but memory (a VM per GPU process: most use a few hundred objects; a fixed table filled up
     * at 1024, then 4096 mappings: int-237, i567). */
    size_t mapping_capacity_=0;
    bool growScratch(size_t needed);
    void freeTables();
    bool growMappings();
    unsigned budget_=0;
    uint64_t next_handle_=1;
    bool attached_=false,poisoned_=false,distrust_write_combined_=false,unusable_=false;
    uint64_t faults_=0,hangs_=0;
    bool fault_streams_=true;   /* a failure faults the bank's streams; off for a process table, whose streams are the kernel table's too */
    NativeAdrenoVmResult result_{};
    /* A region with the existing ranges the kit is told of: none for a map (its pages' leaves must be invalid, which the kit checks in
     * the table), the mapping's own for its unmap. The whole-verification update of a region is its first, which finds it empty. */
    ArmSmmu4KLiveRegion region(unsigned,const ArmSmmu4KRange *ranges=nullptr,size_t count=0) const;
    ArmSmmu4KStatus observe() const;
    /* The route check alone: the table walk is the update's own (it verifies every region before the first store and after the last), so
     * map/unmap pay a full extra audit only every 64th operation (int-139: 4 full walks of the 2 GiB aperture made every map 70 ms). */
    ArmSmmu4KStatus observeStreamsOnly() const;
    ArmSmmu4KStatus observeCheap();
    static ArmSmmu4KStatus notOurFault(ArmSmmu4KStatus,uint32_t word);
    unsigned since_audit_=0;
    bool (*oob_acquire_)(void *)=nullptr;
    void (*oob_release_)(void *)=nullptr;
    void *oob_cookie_=nullptr;
    IOReturn failAt(ArmSmmu4KStatus,unsigned line);
    Mapping *find(uint64_t);
    const Mapping *find(uint64_t) const;
    size_t orderBegin(unsigned upper) const {return upper?order_count_[0]:0;}
    size_t orderEnd(unsigned upper) const {return upper?order_count_[0]+order_count_[1]:order_count_[0];}
    /* The first mapping of the region whose last byte is at or past iova (orderEnd when none). */
    size_t orderAt(unsigned upper,uint64_t iova) const;
    void insert(Mapping *);
    bool erase(Mapping *);
    IOReturn preflight(const NativeAdrenoMemory *,unsigned,uint64_t,unsigned,unsigned,unsigned,bool exclusive,bool owns_any) const;
    bool exclusivePages(const NativeAdrenoMemory *,unsigned cls,bool owns_any) const;
public:
    NativeAdrenoVm()=default;
    ~NativeAdrenoVm()=default;
    NativeAdrenoVm(const NativeAdrenoVm &)=delete;
    NativeAdrenoVm &operator=(const NativeAdrenoVm &)=delete;
    IOReturn attach(const ArmSmmu4KIo *,ArmSmmu4KContextConfig *,ArmSmmu4KStreamState *,
        const NativeAdrenoVmRegion *lower,const NativeAdrenoVmRegion *upper,
        size_t first_spans,unsigned poll_budget);
    /* Frees CPU metadata only, with no BOs remaining. Never releases roots,
     * disables a bank or returns the platform lease; board lifecycle owns it. */
    IOReturn detach();
    IOReturn findAddress(unsigned upper,size_t bytes,uint64_t alignment,uint64_t *iova) const;
    IOReturn map(NativeAdrenoMemory *,unsigned upper,uint64_t iova,
        unsigned permissions,unsigned writeback,unsigned shareability,uint64_t *handle);
    IOReturn unmap(uint64_t handle);
    IOReturn holdJob(uint64_t handle);
    /* TLBIALL for the context bank plus TLBSYNC: drops every cached translation of the bank whatever its ASID. Unmap already
     * synchronizes by ASID; this is the stronger form the submit path uses before each submission (int-070: on sheng the CP read
     * zeros from an IB whose table entry and DRAM were both correct, after the address had been mapped to other pages before). */
    IOReturn invalidateTlb();
    /* Before every submission: cleans and invalidates the CPU caches over every mapped BO a CPU cache can hold a line of that the GPU
     * would not see (whole objects; imported ones through their physical pages). Lines are physically tagged, so this also reaches
     * lines a user mapping of the same pages left behind. Left alone: coherent mappings, memory no CPU mapping caches (write-combined
     * while trusted, imports their owner maps non-cacheable), and the driver's own synchronized buffers, whose
     * writers cleaned what they stored. Only the mappings with such work are visited. */
    IOReturn publishMapped();
    /* The submit path saw a CPU-cached word that DRAM did not hold yet in a client's BO: from now on write-combined BOs are maintained
     * like any other (sticky; the safe behaviour of int-070..097). */
    void distrustWriteCombined() {distrust_write_combined_=true;}
    bool writeCombinedTrusted() const {return !distrust_write_combined_;}
    /* After a submission completed: cleans and invalidates the CPU caches over every GPU-writable imported BO, so the owner's mapping
     * (an IOSurface) reads what the GPU wrote, not a line prefetched while the GPU ran. Jobs name only their IBs, so every such BO
     * is covered. int-071: an imported render target read back 672 of 4096 texels stale. */
    IOReturn acquireImported(const uint64_t *retiring_vm_next=nullptr,size_t retiring_count=0);
    bool maintainScopedEnabled() const;
    /* OPT-A1: manifest-scoped cache maintenance (falls back to full publishMapped/acquireImported
     * whenever !complete, gpu-maint-scoped=0, or gpu-maint-all=1; owned BOs are never skipped). */
    IOReturn publishMappedScoped(const NativeAdrenoSubmitManifest *resolved,bool is_ws);
    IOReturn acquireImportedScoped(const NativeAdrenoSubmitManifest &manifest,bool is_ws);
    /* Two-phase completion cache maintenance: collect & pin mappings under g.lock, run dc civac unlocked,
     * then unpin & finish accounting back under g.lock (never holds g.lock across multi-MiB dc civac). */
    struct AcquireItem {
        NativeAdrenoVm *vm=nullptr;
        uint64_t vm_handle=0;
        NativeAdrenoMemory *memory=nullptr;
        size_t offset=0;
        size_t bytes=0;
        uint32_t gpu_write_dec=0;
        IOReturn status=kIOReturnSuccess;
    };
    enum class AcquireCollect : uint8_t { DoneInline, Collected, Overflow, Error };
    bool needsAcquireWork(const NativeAdrenoSubmitManifest &manifest);
    bool needsAcquireWorkScoped(const uint64_t *write_handles,size_t write_count);
    AcquireCollect collectAcquireScoped(const NativeAdrenoSubmitManifest &manifest,bool is_ws,
        AcquireItem *out,size_t capacity,size_t *count);
    AcquireCollect collectAcquireScoped(const uint64_t *write_handles,size_t write_count,
        AcquireItem *out,size_t capacity,size_t *count);
    AcquireCollect collectAcquireFallback(uint64_t vm_next,AcquireItem *out,size_t capacity,size_t *count);
    IOReturn finishAcquireItem(uint64_t vm_handle,uint32_t gpu_write_dec,IOReturn item_status);
    void unpinAcquireItem(uint64_t vm_handle);
    bool hasPinnedConflict(const NativeAdrenoSubmitManifest *manifest,const uint64_t *ib_handles,size_t ib_count,bool cross_vm_retiring=false) const;
    /* Inline Method 5 scoped import maintenance (NativeAdrenoSubmitScopedImports): maintains non-imported
     * WorkSubmit mappings as publishMapped(), publishes only imported mappings in import_handles[0..import_count-1],
     * records GPU-written imports in gpu_write_handles[0..gpu_write_count-1], and invalidates only WorkComplete
     * imported mappings in write_handles[0..write_count-1] (falling back to full maintenance under gpu-maint-all=1). */
    IOReturn publishMappedScoped(const uint64_t *import_handles,size_t import_count,
                                 const uint64_t *gpu_write_handles=nullptr,size_t gpu_write_count=0);
    IOReturn acquireImportedScoped(const uint64_t *write_handles,size_t write_count);
    /* OBS-3 manifest resolution, same-VM physical-page alias closure, and audit counters. */
    void obs3AuditSubmit(const NativeAdrenoSubmitManifest *in,NativeAdrenoSubmitManifest *resolved,
                         int32_t owner_pid,bool is_ws);
    void obs3AuditComplete(const NativeAdrenoSubmitManifest &manifest,bool is_ws);
    /* OPT-E1: collect physical page signatures for all GPU-written BOs in a resolved manifest.
     * Returns false on incomplete manifest, unresolved handle, or overflow (>max_out) so the
     * caller conservatively falls back to global fence synchronization for this job. */
    bool collectWriteTargets(const NativeAdrenoSubmitManifest &resolved,
                             NativeAdrenoWriteTarget *out,uint8_t max_out,uint8_t *out_count) const;
    /* M4.8 3D-4: extract physical page identity for a live imported mapping handle. */
    bool describeSurfaceTarget(uint64_t handle,NativeAdrenoWriteTarget *out) const;
    static bool extractSurfaceTarget(const NativeAdrenoMemory *memory,NativeAdrenoWriteTarget *out);
    /* Diagnostic, never a proof of coherence: the 32-bit word at a mapped GPU address as the kernel's cacheable alias reads it
     * and, when the board installed native_adreno_dram_read32, as DRAM reads it through an uncached mapping (else ~0). */
    IOReturn sampleWord(uint64_t iova,uint32_t *cached,uint32_t *dram) const;
    /* Every line of [iova, iova+bytes) that lies in a write-combined BO, through native_adreno_line_audit: *dirty counts lines a CPU
     * cache held newer than DRAM (a client view that caches after all; each such line is written back by the audit), *stale clean
     * copies, *lines the lines compared. kIOReturnUnsupported without a board hook. int-099 sampled one word and wrote its line back
     * before reading DRAM, so it could never see a dirty line. */
    /* Before a submission while write-combined BOs are trusted: every page of every mapped write-combined BO that XNU set back to the
     * default attribute is write-combined again (and its lines written back); *reset counts the pages. */
    IOReturn reassertWriteCombined(uint32_t *reset) const;
    IOReturn auditRange(uint64_t iova,size_t bytes,uint32_t *lines,uint32_t *dirty,uint32_t *stale) const;
    /* The proof on the machine that the synchronized driver buffers hold no dirty line when a submission arrives: the first 32 KiB of
     * each one mapped here, through native_adreno_line_audit, counted as auditRange counts. The lines the comparison brought into the
     * cache are dropped again. kIOReturnUnsupported without a board hook. The caller (the first submissions) ends the trust on a dirty
     * line: native_adreno_sync_audit[4]. */
    IOReturn auditSynchronized(uint32_t *lines,uint32_t *dirty,uint32_t *stale) const;
    /* Up to `count` dwords at iova inside the mapping `handle`, for the submission log: through the kernel's mapping when the memory has
     * one, else through the board's cacheable physical reader (one load and one dropped line a word) and only without it through the
     * uncached one, which makes and removes a kernel mapping for every word. */
    IOReturn headWords(uint64_t handle,uint64_t iova,uint32_t *out,size_t count) const;
    /* Read-only description of a live mapping; never pins or extends it. */
    IOReturn describe(uint64_t handle,uint64_t *iova,size_t *bytes,unsigned *permissions) const;
    /* Up to `count` dwords of a mapped kernel-owned BO at a GPU address (through the kernel's own mapping), for the board log. */
    IOReturn peekWords(uint64_t iova,uint32_t *out,size_t count) const;
    /* The same after cleaning and invalidating the CPU cache lines over the words: a BO zeroed through the kernel's cacheable mapping keeps
     * clean lines of those zeros there, which a plain read returns instead of what the client wrote through its own mapping since. */
    IOReturn peekWordsUncached(uint64_t iova,uint32_t *out,size_t count) const;
    /* The physical address of the leaf descriptor that maps the page at target (the table walk coherence proof); false when none does. */
    bool leafPhysical(uint64_t target,uint64_t *physical) const;
    /* The context bank's fault record for the board log: FSR, FAR (lo, hi) and FSYNR0. Reads only; never clears a fault. */
    IOReturn faultState(uint32_t out[4]) const;
    /* Map handles count up and are never reused, so they order mappings in time: the next one, and the one over a GPU address (0: none). */
    uint64_t nextHandle() const {return next_handle_;}
    uint64_t handleAt(uint64_t iova) const;
    /* Only a scheduler's actual successful GPU completion may call this.
     * A timeout, interrupt bit alone or CPU-written timestamp is insufficient. */
    IOReturn retireJobAfterCompletion(uint64_t handle);
    bool poisoned() const {return poisoned_;}
    /* A GPU hang this VM's submission caused. As Metal does after a GPU restart, only the hung command buffer is lost: the process keeps
     * its device, its queued submissions run again and new ones are taken (msm instead makes the VM unusable, and the client then
     * reports its device lost; when that client was the render server, backboardd ended and SpringBoard's restart stalled, untagged-1f4ba0a24).
     * hangs() counts them; faults(), which a client turns into a lost device, stays for a VM whose table failed. */
    void noteHang(bool) {++hangs_;}
    uint64_t hangs() const {return hangs_;}
    uint64_t faults() const {return faults_;}
    bool unusable() const {return unusable_;}
    /* A process address space: its failure poisons only itself (its tables and BOs), never the streams the kernel table shares. */
    void keepStreamsOnFailure() {fault_streams_=false;}
    /* Optional refcounted board OOB hooks (e.g. GMU_OOB_GPU_SET for IFPC) guarding SMMU CB0 MMIO/TLBSYNC accesses. */
    void setOobHooks(bool (*acquire)(void *),void (*release)(void *),void *cookie=nullptr)
    {
        oob_acquire_=acquire && release?acquire:nullptr;
        oob_release_=acquire && release?release:nullptr;
        oob_cookie_=acquire && release?cookie:nullptr;
    }
    /* The lower region's table root with this VM's ASID in bits 63:48: what the bank's TTBR0 holds while the GPU runs this VM. */
    uint64_t ttbr0() const {return regions_[0].state && context_?regions_[0].state->tables.root_physical|(uint64_t)context_->asid<<48:0;}
    unsigned asid() const {return context_?context_->asid:0;}
    /* TLBIASID of this VM's ASID (its translations only), for an ASID about to be given to another table. */
    IOReturn invalidateAsid();
    size_t objectCount() const {return objects_;}
    /* The mapping a new one at iova would meet first (the first whose last byte is at or past iova), for the map failure record:
     * its address, bytes, handle, jobs in flight and kind. False when the address lies in no region or nothing is there. */
    bool occupant(uint64_t iova,uint64_t out[5]) const;
    size_t spanCount() const {return lower_count_+upper_count_;}
    NativeAdrenoVmResult lastResult() const {return result_;}
};
#endif

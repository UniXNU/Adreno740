/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_SUBMIT_H
#define NATIVE_ADRENO_SUBMIT_H
#include "NativeAdrenoPreempt.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoVm.h"
#include "NativeAdrenoGlobalImportIndex.h"
#include <string.h>

/* IBs of one submission: a whole frame, so the ring prologue (cache flush, idle wait, thread switch) runs once per frame. */
enum : size_t {NativeAdrenoSubmitMaxBuffers=160};
struct NativeAdrenoSubmitBuffer {
    uint64_t handle;
    uint64_t iova;
    size_t bytes;      /* Complete indirect-buffer range in bytes. */
};
struct NativeAdrenoSubmitImport {
    uint64_t handle;   /* VM mapping handle from NativeAdrenoVm::map */
    uint32_t mode;     /* 1 = read, 2 = DPU scanout write (skip CPU maint unless gpu-maint-all=1), 3 = read+write */
};
/* OPT-E1: per-surface producer fence query result for GopFramebuffer direct scanout. */
struct NativeAdrenoSurfaceFenceInfo {
    uint32_t global_submitted;
    uint32_t global_retired;
    uint32_t ring_done[2];
    uint32_t surf_target[2];   /* highest pending fence per ring that may write surface (0 = none) */
    uint32_t recovery_epoch;   /* increments on recover()/markPreemptDead() -> fallback to global */
    uint32_t detail_state;     /* 0=notpub, 1=trylock_busy, 2=ok, 3=unknown */
    uint32_t flags;            /* bit0=fallback_job, bit1=matched_r0, bit2=matched_r1, bit3=preemption_on */
};
/* M4.8 Component C: lock-free GPU fence-completion watch hooks for GopFramebuffer direct scanout. */
extern "C" void native_adreno_register_display_wake(void (*cb)(void *ctx),void *ctx);
extern "C" void native_adreno_arm_display_watch(uint32_t r0Target,uint32_t r1Target,uint32_t globalTarget,bool useSurface);
extern "C" void native_adreno_disarm_display_watch(void);
/* Lock-free hardware ring fence progress + recovery epoch reader for contended GopFramebuffer follow-up checks. */
extern "C" bool native_adreno_ring_done_lockfree(uint32_t ring_done[2],uint32_t *recovery_epoch);
/* Lock-free dual-ring (ring 0 and ring 1) submitted/hardware fence reader for GopFramebuffer. */
extern "C" bool native_adreno_both_rings_fences(uint32_t *r0_sub,uint32_t *r0_hw,uint32_t *r1_sub,uint32_t *r1_hw);
/* Coherence samples (int-070): [0] submissions sampled; [1..3] the last one's first IB word through the kernel's cacheable alias,
 * through DRAM before and through DRAM after the CPU cache maintenance of every mapped BO (~0 when unreadable); [4] samples whose
 * three values differ and [5..7] the first such sample. */
extern "C" volatile uint32_t native_adreno_coherence[8];
/* The write-combine audit (int-100), see NativeAdrenoSubmit.cpp, and the submission (1-based) that ended the trust; 0 = never. */
extern "C" volatile uint32_t native_adreno_wc_audit[6];
extern "C" volatile uint32_t native_adreno_wc_distrusted;
/* gpu-audit (NativeAdrenoSubmit.cpp): 0 the submissions run no line audit, 1 they do, ~0 the boot argument is not read yet. */
extern "C" volatile uint32_t native_adreno_audit_mode;
/* The jobs' GPU time, kept for every job at its retirement (NativeAdrenoSubmit::noteJobTime), with or without diag=1.
 * native_adreno_job_time: [0] jobs timed, [1] of them by the CP's stamps (gpu-timeline=1 or diag=1), [2] over 8 ms (one frame at
 * 120 Hz), [3] over 16 ms, [4] over 33 ms, [5] over 100 ms, [6] the longest (us), [7] rows written to native_adreno_slow_jobs.
 * A row of native_adreno_long_jobs (the 8 longest since boot, unordered) and of native_adreno_slow_jobs (the newest 16 over 8 ms, at
 * [n & 15]): [0] fence | IBs << 32 | ring << 40 | (priority + 1) << 44 | source << 52 (1 the CP's stamps: from after the prologue's
 * idle wait to after the job's IBs; 2 the driver's clock: from the later of its submission and the previous retirement seen on its
 * ring to its own, an upper bound) | replays << 56, [1] duration (us), [2] IB bytes, [3] pid | GPU role << 32 | GPU level at
 * submission << 40, [4] queue, [5] submission time (us), [6] submission to retirement seen (us), [7] the job's number in [0]. */
extern "C" volatile uint32_t native_adreno_job_time[8];
extern "C" volatile uint64_t native_adreno_long_jobs[8][8],native_adreno_slow_jobs[16][8];
/* The first stage of a stall (write pointer given again, translations dropped) and what the CP did before it: [0] the fence, [1] us
 * it had been pending, [2..7] the CP's progress (NativeAdrenoRing::progressState: IB1 base lo/hi, IB2 base lo/hi, IB1 and IB2 dwords
 * left) at the fence's first timed-out wait, [8..13] at the stage, [14..19] 500 us later, just before the stage acts, [20] bit 0: the
 * CP moved between the first wait and the stage, bit 1: it moved in the 500 us, bits 2 and 3: the same for the BV thread alone (its
 * read pointer, IB bases and dwords left: BR can stand still at a wait for BV while the visibility pass runs), [21] us from the stage to the job's retirement seen
 * (0: not yet), [22] the job's pid, [23] its IBs | ring << 16 | (priority + 1) << 24, [24] its IB bytes, [25] stages recorded. */
extern "C" volatile uint32_t native_adreno_stall_kick[26];
/* Count of bounded CP_CONTEXT_SWITCH_YIELD nudges issued to unstick an idle-parked preemption switch. */
extern "C" volatile uint32_t native_adreno_preempt_nudges;
/* A GPU restart after a hang (NativeAdrenoSubmit::recover): the board resets the GPU and brings the CP up again on the same ring (a6xx_recover
 * and hw_init), calling NativeAdrenoRing::restart(completed) between the reset and its CP init. Nonzero: the GPU could not be restarted. */
typedef IOReturn (*NativeAdrenoRestart)(void *cookie,NativeAdrenoRing *ring,uint32_t completed);
struct NativeAdrenoRecovery {
    uint32_t fence;            /* the fence the GPU hung on */
    uint32_t completed;        /* completed prefix installed before replay */
    uint32_t fault_status;     /* SMMU fault status captured before reset */
    uint32_t replayed;         /* submissions given to the ring again after the restart */
    NativeAdrenoVm *guilty;    /* the VM of the hung submission, null when no job held that fence */
    IOReturn status;
};
/* Each client's queues are one range of the shared queue space: client n owns [n << 32, (n + 1) << 32). */
enum : uint64_t {NativeAdrenoQueueRange=UINT64_C(1)<<32};
struct NativeAdrenoSubmitStats {
    uint32_t submissions,completed,timeouts,poisoned_jobs,hangs,restarts;
    size_t references_held,references_retired,peak_jobs;
};
/* Kernel-side execbuf: turns validated indirect buffers into one ring
 * submission and owns a device reference per distinct buffer until the
 * timestamp fence is actually observed. This is not a userspace ABI and not a
 * scheduler: as many jobs are outstanding as the ring has room for (a full
 * ring answers kIOReturnBusy, as msm waits for ring space), callers serialize
 * every method, and the ring/VM must already be attached to the same live context.
 * Buffers may be sub-ranges of a live VM mapping but never a different IOVA,
 * unmapped handle, table pool or a range that includes unreadable bytes.
 * A failed ring commit that poisons the ring keeps every reference and the
 * submit object unusable; only an independent reset may reclaim them. */
/* Boot argument gpu-recover, one bit each. */
enum NativeAdrenoRecoverMode : uint32_t {
    NativeAdrenoRecoverRetrySwitch = 1u,   /* try a ring switch again that was refused before the CP was told of it */
    NativeAdrenoRecoverIdle = 2u,          /* replay on the first ring without a GPU restart when the CP stands idle and healthy on it */
    NativeAdrenoRecoverAgain = 4u,         /* after a restart that failed, look again later instead of refusing everything for good */
    NativeAdrenoRecoverAll = NativeAdrenoRecoverRetrySwitch | NativeAdrenoRecoverIdle | NativeAdrenoRecoverAgain
};
/* Refused ring switches: [0] all, [1] no OOB window, [2] the first ring's preemption words not read in time, [3] those words not placed,
 * [4] a restore register refused, [5] the last one's IOReturn, [6] the longest time a switch was refused before it was made (us),
 * [7] switches made after a refusal. */
extern "C" volatile uint32_t native_adreno_switch_refused[8];
/* [0] recoveries without a GPU restart, [1] write pointers the hang check gave again. */
extern "C" volatile uint32_t native_adreno_idle_recover[2];

/* Submissions that waited for a surface's writer on the other ring: [0] how many, [1] the longest wait (us), [2] waits that ended without it.
 * [3] submissions whose priority names the second ring and that took the first because their queue reaches surfaces, [4] the last one's pid. */
extern "C" volatile uint32_t native_adreno_surface_waits[5];

class NativeAdrenoSubmit final {
public:
    /* Everything the switch needs beyond the rings: the GPU's register window for the trigger registers, the GPU addresses of
     * each ring's preemption record and SMMU info page, and the CPU mappings of those pages (the board's buffers), which are
     * rewritten before each switch: the incoming ring's record carries the write pointer the CP resumes at. */
    struct PreemptSetup {
        NativeAdrenoPreemptIo io{};
        NativeAdrenoPreemptRings pages{};
        uint64_t (*now)(void *)=nullptr;
        void *clock=nullptr;
        unsigned mode=1;   /* 1: only the low and disabled queues (priority 2, 3) take the second ring; 2: the normal ones (1) too */
    };
private:
    struct Job {
        uint32_t fence=0;
        size_t count=0;
        uint64_t handles[NativeAdrenoSubmitMaxBuffers]{};
        uint8_t handle_write_import[NativeAdrenoSubmitMaxBuffers]{};   /* nonzero for CPU-acquired GPU-writable scoped host imports (mode 3) */
        bool scoped_imports=false;
        uint64_t queue=0;
        bool active=false;
        bool retiring=false;  /* Claimed by two-phase unlocked acquireDeviceWrites() pass */
        uint64_t vm_next=0;   /* NativeAdrenoVm::nextHandle() at submission: a mapping with a handle from it on came later */
        NativeAdrenoVm *vm=nullptr;   /* the GPU address space (process page table) the job's buffers belong to */
        uint32_t context=0;           /* the ring context it ran in (NativeAdrenoRing::useContext) */
        uint64_t submit_us=0;         /* the clock when the write pointer moved (0: no clock), and the GPU level then (native_gpu_dcvs) */
        uint32_t level=0;
        int32_t owner=0;              /* the process that submitted it (nextOwner) */
        size_t word_count=0;          /* its ring words (the IB packets), kept to replay it after a GPU restart */
        uint32_t words[NativeAdrenoSubmitMaxBuffers*4]{};
        uint8_t ring=0;               /* the ring it went to (0 high, 1 low: NativeAdrenoSubmit's two rings) */
        int8_t priority=-1;           /* the Metal GPU priority its queue gave (-1: none) and the submitting task's GPU role (task_get_gpu_role) */
        uint8_t role=0;
        uint8_t loaded=0,flight=0;    /* the ring the CP ran when it was submitted, and whether a switch was in flight then */
        uint8_t replays=0;            /* how many GPU restarts replayed it */
        uint64_t replay_us=0;         /* when it was last given to the ring again (0: never) */
        uint32_t ib_bytes=0;          /* the bytes of its IBs (UINT32_MAX at most) */
        bool is_ws=false;             /* OBS-3: render-server client (stats_slot_ == 0) */
        NativeAdrenoSubmitManifest manifest{}; /* OBS-3 shadow snapshot for completion audit */
        enum : uint8_t {JobWriteMax=16};
        NativeAdrenoWriteTarget writes[JobWriteMax]{};
        uint8_t write_count=0;
        bool writes_complete=false;   /* OPT-E1: true iff all GPU writes captured in writes[] */
        bool surfaces=false;          /* it reaches memory other processes see (an IOSurface's), or did not say what it reaches */
        void reset() { memset(this,0,sizeof(*this)); priority=-1; }
    };
    static_assert(__is_trivially_copyable(Job), "Job::reset uses memset");
    /* The jobs, grown on demand; a job never moves. Iterates as Job &. */
    struct JobList {
        Job **items=nullptr;size_t count=0;
        struct It {Job **at;Job &operator*() const {return **at;}It &operator++() {++at;return *this;}bool operator!=(const It &o) const {return at!=o.at;}};
        It begin() const {return {items};}
        It end() const {return {items+count};}
    } jobs_;
    /* msm hangcheck state: the fence seen at the last check, the progress retries spent on it and the CP state then (a6xx_progress),
     * with the BV thread's (NativeAdrenoRing::bvProgressState): a visibility pass that BR waits for is progress too. */
    uint32_t hang_fence_=0,progress_retries_=0,last_cp_[6]{},last_bv_[5]{};
    bool madeProgress();
    NativeAdrenoVm *vm_=nullptr;   /* the default VM: the kernel's table, installed at bring-up */
    /* Page table switching between processes: mode 0 none (one table for everything), 1 the CPU writes TTBR0 while the GPU is idle,
     * 2 the CP switches in the ring (CP_SMMU_TABLE_UPDATE). table_vm_ is the VM whose table the GPU runs after the queued work. */
    unsigned table_mode_=0;
    NativeAdrenoVm *table_vm_=nullptr;
    void *table_cookie_=nullptr;
    IOReturn (*write_table_)(void *,uint64_t ttbr0)=nullptr;
    IOReturn useVm(NativeAdrenoVm *,const NativeAdrenoRingClock *,unsigned index=0);
    NativeAdrenoRing *ring_=nullptr;
    /* Ring 0 serves requested high priorities; ring 1 serves normal and low work in mode 2.
     * Queue ordering is preserved across priority changes. Board policy enables preemption. */
    NativeAdrenoRing *rings_[2]={nullptr,nullptr};
    unsigned ring_count_=0;
    NativeAdrenoPreempt preempt_{};
    bool preempt_on_=false;
    /* Which ring issued each fence (the two rings share one numbering): fence & (FenceMap-1) -> ring, tag -> its fence. */
    enum : uint32_t {FenceMap=8192};
    uint32_t *fence_tag_=nullptr;
    uint8_t *fence_ring_=nullptr;
    uint32_t fence_issued_=0;
    PreemptSetup preempt_setup_{};
    int32_t next_priority_=-1;    /* the Metal GPU priority of the next submission (-1: not given, the middle ring) */
    int32_t next_role_=0;         /* the GPU role of the task submitting next (only logged) */
    bool next_first_ring_=false;  /* the next submission's queue has reached an IOSurface: it takes the first ring */
    bool next_surfaces_=false;    /* the next submission reaches one itself */
    bool next_is_ws_=false;       /* OBS-3: true for render-server client */
    NativeAdrenoSubmitManifest pending_manifest_{}; /* off-stack scratch for obs3AuditSubmit */
    bool last_stranded_=false;
    uint32_t recovery_info_[4]={};   /* the last recovery: the hung job's ring (9: none), each ring's newest fence, the ring the CP ran */
    /* A switch refused before its STOP was written (GX not awake in time, the first ring's preemption words not read yet) changed nothing
     * the CP acts on: it is tried again (retry_since_us_, the first refusal) for as long as the switch watchdog allows. A switch that
     * cannot be made (that time is over, the write of STOP failed, or the CP did not finish one in time) leaves the second ring's jobs
     * without a CP to run them. The ring is then given up (preempt_dead_, with the reason) and recover() replays what it holds on the
     * first ring (stranded_: it starts from the oldest job that never ran). */
    uint64_t retry_since_us_=0;
    void (*retry_soon_)(void *)=nullptr;void *retry_cookie_=nullptr;
    uint32_t recover_mode_=NativeAdrenoRecoverAll;
    void switchRefused(uint32_t cause,IOReturn status,uint64_t now);
    void switchSettled(uint64_t now);
    /* A write pointer the register lost is given again this often before the hang check calls the ring hung. */
    enum : uint32_t {WptrRekickMax=3,RestartRetryFirstUs=1000000,RestartRetryMaxUs=32000000};
    uint32_t wptr_rekicks_=0;
    /* The numbering the last recovery without a restart went back to: a second one there means the CP is not healthy. */
    uint32_t idle_rebase_=0;bool idle_rebased_=false;
    /* A failed restart (NativeAdrenoRecoverAgain): when to look again, the wait before that, whether the hang was a stranded ring's. */
    bool restart_failed_=false,restart_stranded_=false;
    uint64_t restart_retry_at_=0;uint32_t restart_backoff_us_=0;
    bool cpIdleOnFirstRing();
    IOReturn restartFailed(bool stranded,const NativeAdrenoRingClock *clock);
    enum : uint32_t {PreemptSwitchTimeoutUs=1000000,PreemptStrandedUs=2000000,PreemptSeedTimeoutUs=2000,
        PreemptAgingDefaultUs=20000,PreemptAgingMinUs=1000,PreemptAgingMaxUs=1000000,PreemptAgingSliceUs=2000,
        PreemptMinSliceDefaultUs=1200,PreemptMinSliceMaxUs=4000,
        PreemptNudgeFirstUs=300,PreemptNudgeSecondUs=2000,PreemptNudgeMax=4};   /* switch watchdog 1 s; ring-1 aging default 20 ms */
    bool preempt_dead_=false,stranded_=false,aging_grant_=false;
    bool defer_submit_acquire_=false; /* When IRQ fencePass is active, submit() skips dc civac jobs */
    uint64_t low_service_us_=0,low_slice_until_=0;
    uint32_t dead_reason_=0,rescues_=0,recovery_epoch_=0;
    /* M4.8 3D-4: 256-slot zero-heap GPU write generation table keyed by {first_pa, mid_pa, last_pa}.
     * overflow_gen starts at 1 and increments on slot eviction, incomplete fallback submit, or recovery/reset. */
    enum : uint32_t { SurfaceGenSlots = 256 };
    struct SurfaceGenEntry {
        uint64_t first_pa=0,mid_pa=0,last_pa=0,byte_len=0;
        uint32_t gen=0;
        uint32_t lru=0;
    };
    SurfaceGenEntry surface_gen_[SurfaceGenSlots]{};
    uint32_t surface_gen_overflow_=1;
    uint32_t surface_gen_lru_=0;
    NativeAdrenoGlobalImportIndex global_imports_{};
    void resetSurfaceGenTable();
    void bumpSurfaceGenOverflow();
    void recordSurfaceWrites(const NativeAdrenoWriteTarget *writes,uint8_t count,bool complete);
    uint32_t preempt_aging_us_=PreemptAgingDefaultUs,preempt_min_slice_us_=PreemptMinSliceDefaultUs,preempt_nudges_=0;
    uint32_t dropped_jobs_=0;   /* jobs ended without retiring: their process's address space was out of use */
    void markPreemptDead(uint32_t reason);
    void checkDisplayWatch(bool forceWake=false);
    NativeAdrenoRing *ringOfFence(uint32_t fence) const;
    unsigned ringForPriority() const;
    unsigned ringForNext(uint64_t queue) const;
    bool completeSwitch();
    /* The oldest job on `index` that the ring's CP has not finished (its fence beyond what that ring last wrote); null when none. */
    const Job *pendingOn(unsigned index);
    void noteFence(uint32_t fence,uint8_t ring);
    /* The ring a job ran on (the first ring when there is one only). Everything that reads or writes that ring's registers goes
     * through it. */
    NativeAdrenoRing *ring(unsigned index=0) {return index<ring_count_?rings_[index]:ring_;}
    const NativeAdrenoRing *ring(unsigned index=0) const {return index<ring_count_?rings_[index]:ring_;}
    void driveSwitch(const NativeAdrenoRingClock *clock);
    /* The ring's wait for wait(): held, a fence a job holds (NativeAdrenoRing::wait), otherwise an earlier one (observeFence). With
     * two rings a wait that pauses drives the switch between them after every pause. */
    NativeAdrenoRingFence waitOnRing(NativeAdrenoRing *r,bool held,uint32_t fence,const NativeAdrenoRingClock *clock,
        uint32_t timeout_us,uint32_t *observed);
    NativeAdrenoSubmitStats stats_{};
    /* The CP's state for a fence that stopped advancing (native_adreno_stall); waited is the fence the timed-out wait was for. */
    void noteStall(uint32_t observed,const NativeAdrenoRingClock *clock,uint32_t waited);
    /* A retired job's GPU time into native_adreno_job_time and the two job tables (stamped: NativeAdrenoRing::timeline's status). */
    void noteJobTime(const Job &job,uint32_t stamped,uint64_t start,uint64_t end);
    /* noteStall's CP snapshot (native_adreno_stall, _stall_mem, _stall_ring), taken before the first stage acts. */
    void snapshot(uint32_t next,uint32_t waited,uint64_t now,uint64_t pending,NativeAdrenoRing *stalled);
    uint32_t stall_begin_cp_[6]{};   /* the CP's progress at the stalled fence's first timed-out wait */
    uint32_t stall_begin_bv_[5]{};   /* and the BV thread's */
    uint64_t ring_retired_us_[2]{};uint32_t ring_retired_fence_[2]{};   /* the newest retirement seen on each ring */
    bool attached_=false,poisoned_=false;
    uint32_t audit_tick_=0;   /* submissions since attach; every eighth one audits its IB lines */
    /* submit()'s distinct buffers and ring words: too large for the kernel stack at 160 IBs (callers serialize every method) */
    uint64_t scratch_handles_[NativeAdrenoSubmitMaxBuffers]{};
    uint8_t scratch_import_modes_[NativeAdrenoSubmitMaxBuffers]{};
    uint8_t scratch_write_imports_[NativeAdrenoSubmitMaxBuffers]{};
    uint64_t scratch_import_handles_[NativeAdrenoSubmitMaxBuffers]{};
    uint64_t scratch_gpu_write_handles_[NativeAdrenoSubmitMaxBuffers]{};
    uint64_t retire_handles_[NativeAdrenoSubmitMaxBuffers]{};
    uint32_t scratch_words_[NativeAdrenoSubmitMaxBuffers*4]{};
    Job *find(uint32_t fence);
    Job *free();
    IOReturn release(Job &,bool acquire_imports=true);
    IOReturn poison();
    int32_t next_owner_=0;
    /* The clock of the last submission, for the time a job is seen retired (release has no clock of its own). */
    uint64_t (*clock_now_)(void *)=nullptr;void *clock_cookie_=nullptr;
public:
    /* The process the next submission comes from, for the timeline (the user client sets it before each submit). */
    void nextOwner(int32_t pid) {next_owner_=pid;}
    /* Whether the next submission's queue has ever reached memory other processes see, and whether the submission does. The rings say
     * nothing of each other's work, and a surface's readers are other processes' queues, so such work takes the first ring. */
    void nextSurfaces(bool queue,bool submission) {next_first_ring_=queue || submission;next_surfaces_=submission;}
    /* The newest unfinished submission on the ring the next one does not take that writes a surface `manifest` reaches (0: none):
     * what msm's implicit synchronisation waits for. */
    uint32_t surfaceWriter(const NativeAdrenoVm *vm,const NativeAdrenoSubmitManifest &manifest,uint64_t queue);
    /* The Metal GPU priority of the next submission's queue (MTLGPUPriority: 0 high, 1 normal, 2 low, 3 disabled, 4 normal-high,
     * 5 real-time; -1 not given). Only low and disabled (2, 3) go to ring 1; the rest, the unspecified included, stay on ring 0. */
    void nextPriority(int32_t priority) {next_priority_=priority>=0 && priority<=5?priority:-1;}
    void nextRole(int32_t role) {next_role_=role;}
    /* What the driver does about a CP it cannot reach (NativeAdrenoRecoverMode), and the owner's hook for a refused switch: called with
     * the submission lock held, it asks for a completion pass soon, which tries the switch again. */
    void setRecoverMode(uint32_t mode) {recover_mode_=mode;}
    void setSwitchRetry(void (*soon)(void *),void *cookie) {retry_soon_=soon;retry_cookie_=cookie;}
    bool lastRecoveryStranded() const {return last_stranded_;}
    uint32_t recoveryInfo(unsigned i) const {return i<4?recovery_info_[i]:0;}
    uint32_t deadReason() const {return preempt_dead_?dead_reason_:0;}
    uint32_t preemptAgingUs() const {return preempt_aging_us_;}
    /* The second ring and the switch between them. Both rings must be attached, their records and SMMU info pages mapped; the
     * caller keeps those buffers alive. `on` false keeps the second ring out of use (the first ring alone, as before). The rings
     * must have been given their own preemption state (NativeAdrenoRing::setPreempt). */
    IOReturn setPreemption(NativeAdrenoRing *high,NativeAdrenoRing *low,const PreemptSetup &setup,bool on);
    bool preemption() const {return preempt_on_ && ring_count_>1;}
    NativeAdrenoPreemptStats preemptStats() const {return preempt_.stats();}
    /* The interrupt's side of a switch: the ring the CP moved to is the one whose write pointer is given again. Returns whether a
     * switch completed. Called from the GPU interrupt (native_adreno_preempt_irq). */
    bool preemptIrq();
    /* Global completed prefix for scanout: later completions on another ring cannot skip pending work. */
    bool fenceProgress(uint32_t *submitted,uint32_t *retired,uint32_t *rings=nullptr);
    /* Lock-free hardware ring fence progress reader & display-watch trigger (safe from hard IRQ and before g.lock). */
    bool hwRingDoneLockFree(uint32_t done[2],uint32_t *recovery_epoch=nullptr) const;
    void checkDisplayWatchLockFree();
    /* OPT-E1: global progress plus per-ring highest pending producer fence for a scanout surface
     * identified by physical pages (first_pa, mid_pa, last_pa). Falls back conservatively on any
     * job with !writes_complete or zero first_pa. */
    bool surfaceFenceProgress(uint64_t first_pa,uint64_t mid_pa,uint64_t last_pa,NativeAdrenoSurfaceFenceInfo *info);
    /* Whether a submission that may write the surface whose first page is first_pa has not been retired: its CPU lines are dropped only
     * then. state, zero at the first call for a surface, keeps [0], [1] the newest such submission of each ring at that call, which
     * later calls look no further than, and [2] whether one of them did not say what it writes. finished: the GPU is through with
     * every one that is left. */
    bool surfaceWritersLeft(uint64_t first_pa,uint32_t state[3],bool *finished);
    /* Whether the CP has still to write fence on the ring that issued it: true only for a fence a job holds (or, with one ring, one
     * that ring handed out) whose ring's fence word is below it. A fence of the other ring that is still pending does not count, unlike
     * the scanout's prefix. False for everything else (a retired or unknown fence, a poisoned object), where wait() has the answer.
     * No side effect: the check of a waiter before it sleeps and of the completion pass that wakes it. */
    bool fencePending(uint32_t fence);
    bool hasRetiringFenceAtOrBefore(uint32_t fence) const;
    bool isFenceRetiring(uint32_t fence) const {return hasRetiringFenceAtOrBefore(fence);}
    bool hasAnyRetiring() const;
    void setDeferSubmitAcquire(bool on) {defer_submit_acquire_=on;}
    /* The switch counters, the ring the CP runs, whether a switch is in flight and the control register as the hardware holds it. */
    /* A word of ring `index`'s preemption record as the CPU sees it now (the CP saves the read pointer, info and errno there). */
    uint32_t recordWord(unsigned index,uint32_t byte_offset) const
    {
        return index<NativeAdrenoPreemptRingCount?NativeAdrenoPreempt::recordWord(preempt_setup_.pages.record_cpu[index],byte_offset):0;
    }
    bool preemptStats(NativeAdrenoPreemptStats *stats,uint32_t *loaded,bool *in_flight,uint32_t *cntl,uint32_t *dead=nullptr,uint32_t *rescues=nullptr) const
    {
        if(!preemption())return false;
        if(dead)*dead=preempt_dead_?dead_reason_:0;
        if(rescues)*rescues=rescues_;
        *stats=preempt_.stats();*loaded=preempt_.loaded();*in_flight=preempt_.inFlight();*cntl=preempt_.readCntl();
        return true;
    }
    NativeAdrenoSubmit()=default;
    ~NativeAdrenoSubmit() {global_imports_.release();}
    NativeAdrenoSubmit(const NativeAdrenoSubmit &)=delete;
    NativeAdrenoSubmit &operator=(const NativeAdrenoSubmit &)=delete;
    IOReturn attach(NativeAdrenoVm *,NativeAdrenoRing *);
    /* Refuses while jobs are outstanding or poisoned; the caller must have
     * stopped the GPU and observed every fence before calling this. */
    IOReturn detach();
    /* queue is bookkeeping for one shared ring; it never reorders or isolates
     * submissions and is validated by the caller's open queue set. */
    IOReturn submit(const NativeAdrenoSubmitBuffer *,size_t,uint64_t queue,
        uint32_t *fence);
    /* The same for the buffers of one process's VM (null: the default VM); with table switching on, the GPU runs the job on that
     * VM's table. The clock is for the CPU switch's wait for the GPU to go idle. */
    void nextIsCompositor(bool ws) {next_is_ws_=ws;}
    IOReturn submit(NativeAdrenoVm *,const NativeAdrenoSubmitBuffer *,size_t,uint64_t queue,uint32_t *fence,
        const NativeAdrenoRingClock *,const NativeAdrenoSubmitManifest *manifest=nullptr);
    IOReturn submit(NativeAdrenoVm *,const NativeAdrenoSubmitBuffer *,size_t,uint64_t queue,uint32_t *fence,
        const NativeAdrenoRingClock *,bool scoped_imports,const NativeAdrenoSubmitImport *imports,size_t import_count,
        const NativeAdrenoSubmitManifest *manifest=nullptr);
    /* Turns on table switching (mode 1 or 2, see table_mode_); write installs a TTBR0 from the CPU (used by mode 1 and to leave a
     * table that is about to be freed). Only with no job outstanding. */
    IOReturn setTableSwitching(unsigned mode,IOReturn (*write)(void *,uint64_t),void *cookie);
    unsigned preemptionMode() const {return preempt_setup_.mode;}
    unsigned tableMode() const {return table_mode_;}
    /* Before a VM is freed: waits for every job, and when the GPU's table is that VM's, installs the default table from the CPU. */
    IOReturn forgetVm(NativeAdrenoVm *,const NativeAdrenoRingClock *,uint32_t timeout_us);
    NativeAdrenoVm *defaultVm() const {return vm_;}
    bool queueOutstanding(uint64_t queue) const;
    /* Queues [first, first+count): whether any of their jobs is outstanding, and a wait for every one of them (oldest first) that
     * leaves other queues' jobs alone. Each client of the shared ring owns one such range. */
    bool rangeOutstanding(uint64_t first,uint64_t count) const;
    IOReturn waitRange(uint64_t first,uint64_t count,const NativeAdrenoRingClock *,uint32_t timeout_us);
    /* Retires (without waiting) every job whose fence the CP has already passed, so completed work never pins buffers or
     * job slots just because nobody called wait(). */
    static constexpr size_t RetireBatchMaxJobs=8;
    static constexpr size_t RetireBatchMaxAcquires=32;
    struct RetireBatch {
        Job *jobs[RetireBatchMaxJobs]{};
        size_t job_count=0;
        NativeAdrenoVm::AcquireItem acquires[RetireBatchMaxAcquires]{};
        size_t acquire_count=0;
        uint32_t inline_retired=0;
        bool more=false;
    };
    IOReturn retireCompleted(bool skip_acquire_jobs=false);
    /* Two-phase unlocked retirement: beginRetireCompleted() retires zero-maint jobs inline and collects
     * pinned dc civac items for jobs needing cache invalidation; caller unlocks g.lock to run
     * acquireDeviceWrites(), then calls finishRetireCompleted() back under g.lock. */
    IOReturn beginRetireCompleted(RetireBatch *batch);
    IOReturn finishRetireCompleted(const RetireBatch &batch);
    void abortRetireBatch(RetireBatch &batch);
    /* Waits for every outstanding job in submission order and retires its references. */
    IOReturn waitAll(const NativeAdrenoRingClock *,uint32_t timeout_us);
    /* Polls the CP timestamp; on completion retires every buffer reference. A fence whose job was already retired (by
     * wait or retireCompleted) is checked against the ring and succeeds once the CP has passed it. */
    IOReturn wait(uint32_t fence,const NativeAdrenoRingClock *,uint32_t timeout_us);
    /* Wait for an earlier fence without touching job references; a timeout
     * leaves every job and reference exactly as they were. */
    IOReturn observeFence(uint32_t fence,const NativeAdrenoRingClock *,uint32_t timeout_us);
    /* msm's hangcheck_handler, for the caller to run every DRM_MSM_HANGCHECK_DEFAULT_PERIOD (500 ms): *hung when the ring fence did not move
     * since the last check while work is pending and the CP made no progress either (a6xx_progress: IB1/IB2 base and remaining words, at
     * most DRM_MSM_HANGCHECK_PROGRESS_RETRIES (3) checks in a row on one fence). */
    IOReturn hangCheck(bool *hung);
    /* Words of the memory of the oldest unfinished job, by its GPU address. Address 0: its process, its fence, the number of its ring
     * words and those words (the packets that name its command buffers). */
    IOReturn peekOldest(uint64_t iova,uint32_t *out,size_t count) const;
    /* A fault or hang retires the guilty fence and replays later jobs. A scheduling rescue replays every unfinished job from
     * oldest onward. fault_status selects fault recovery even when a ring switch stranded pending work. The guilty VM receives
     * noteHang; an unusable VM gets empty commands on replay. Callers serialize this with every other method. */
    IOReturn recover(NativeAdrenoRestart restart,void *cookie,const NativeAdrenoRingClock *,NativeAdrenoRecovery *,uint32_t fault_status=0);
    /* M4.8/M4.9 3D-4: query monotonic GPU write generation ((overflow_gen << 32) | entry_gen); 0 if invalid. */
    uint64_t querySurfaceGen(uint64_t first_pa,uint64_t mid_pa,uint64_t last_pa,uint64_t byte_len=0) const;
    /* M4.9 #767 Fix #4: device-global partial imported alias tracking across all client VMs. */
    void trackImportedSurfaceMap(const NativeAdrenoMemory *memory) {global_imports_.trackMap(memory);}
    void trackImportedSurfaceUnmap(const NativeAdrenoMemory *memory) {global_imports_.trackUnmap(memory);}
    bool hasPartialImportedAlias() const {return global_imports_.hasPartialAlias();}
    size_t partialImportedAliasPages() const {return global_imports_.partialAliasPages();}
    bool scanoutProofCached(uint64_t mapping_serial) const {return global_imports_.scanoutProofCached(mapping_serial);}
    NativeAdrenoScanoutPageProof auditScanoutPages(const NativeAdrenoScanoutSurface &key,const uint64_t *ptes) const {
        return global_imports_.auditScanoutPages(key,ptes);
    }
    /* M4.9 R2-1: software-retired fence status clamping strictly against ALL job.active entries
     * (NEVER advances past an active job before release(*job) + acquireImportedScoped() finished). */
    bool softwareFenceStatus(uint32_t *submitted,uint32_t *global_retired,uint32_t ring_retired[2]) const;
    bool bothRingsFencesLockFree(uint32_t *r0_sub,uint32_t *r0_hw,uint32_t *r1_sub,uint32_t *r1_hw) const;
    uint32_t recoveryEpoch() const {return recovery_epoch_;}
    bool preemptDead() const {return preempt_dead_;}
    bool poisoned() const {return poisoned_;}
    size_t outstanding() const;
    NativeAdrenoSubmitStats stats() const {return stats_;}
};
#endif

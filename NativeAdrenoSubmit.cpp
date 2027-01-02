#define NATIVE_GPU_TRACE_OPTIONAL
#include "NativeGpuTrace.h"
/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoSubmitDiagnostic.h"
#include "AdrenoPM4.h"
#include <IOKit/IOLib.h>

/* CP_INDIRECT_BUFFER is opcode 0x3f with a 3-word payload: 64-bit GPU address
 * and IB_SIZE in dwords (bits 0..19), exactly as the pinned adreno_pm4.xml
 * domain states and Linux msm_gem_submit.c converts the userspace byte size. */
enum : uint32_t {SubmitIndirectBuffer=0x3f,SubmitIbWords=3,
    SubmitMaxBuffers=(uint32_t)NativeAdrenoSubmitMaxBuffers,SubmitMaxIbBytes=0xfffffu*4u,
    SubmitAuditBytes=256u*1024u};   /* IB bytes the write-combine audit compares per submission */
extern "C" {volatile uint32_t native_adreno_coherence[8];}
/* IBs per submission: [0] submissions, [1] IBs, [2] the most in one, [3] submissions with more than 16 (one frame was several before). */
extern "C" {volatile uint32_t native_adreno_submit_ibs[4];}
/* The submission (1-based count) at which the write-combine audit found a dirty IB line or failed; 0 = never. */
extern "C" {volatile uint32_t native_adreno_wc_distrusted;}
/* The write-combine audit before each submission while trusted: [0] submissions audited, [1] IB lines compared, [2] dirty lines,
 * [3] stale clean lines, [4] the last audit failure (any failure also ends the trust), [5] pages found back at the default attribute
 * and write-combined again. */
extern "C" {volatile uint32_t native_adreno_wc_audit[6];}
extern "C" boolean_t PE_parse_boot_argn(const char *,void *,int);
/* The line audits before a submission (the write-combined IBs of the first 16, the synchronized driver buffers of the first 8 and of
 * every 1024th) are diagnostics: they detect a CPU cache that holds a line the GPU should have seen, and on one they switch to
 * maintaining every such buffer. They found none in int-141, i566, run67 or run68 (dirty=0 every time); the pool BOs have no
 * cacheable alias for them to compare at all, and the write-combine re-assertion, which corrects a page that went back to the default
 * attribute, still runs at every submission. In run68 the 8 audits of the synchronized buffers took 11.9 of the 12.1 ms the phase
 * spent over the session (1.5 ms each, under the driver's lock), and every 1024th submission paid one more. `gpu-audit=1` runs them
 * again as before; this word is 0 (off), 1 (on) or ~0 before the boot argument is read. */
extern "C" {volatile uint32_t native_adreno_audit_mode=~0u;}
static bool auditsWanted()
{
    if(native_adreno_audit_mode==~0u) {
        uint32_t on=0;PE_parse_boot_argn("gpu-audit",&on,sizeof on);
        native_adreno_audit_mode=on?1:0;
    }
    return native_adreno_audit_mode!=0;
}
/* Fence waits: [0] calls, [1] timeouts, [2] the fence of the last timed-out wait, [3] the fence value the GPU had written then, [4] the newest fence handed out,
 * [5] the newest completed, [6] waits for a fence no job holds (observeFence path), [7] the last fence refused as never submitted. */
extern "C" {volatile uint32_t native_adreno_fence_wait[8];}
extern "C" {volatile uint32_t native_adreno_stall_capture_status;}
/* The CP's state once a fence stopped advancing (NativeAdrenoRing::stallState): [0] the fence, [1] the timed-out waits of it so far, then
 * the ring's words. Taken at the 10th and again at the 1000th timed-out wait of the fence that is the next to complete. native_adreno_stall_mem
 * holds, from the same moment, the SMMU context's FSR, FAR (lo, hi) and FSYNR0, then for the BR IB1, the BV IB1 and the BV IB2 17 words: the
 * dword index in the IB where the 16 words that follow start (the IB1s are found from the ring packet before each read pointer, so the index
 * counts from the IB's start; for the BV IB2 only the fetch address is known and the index is 0xffff0000 + words before it), then the words.
 * The last 4: the map handle that was next when the stalled job was submitted, then the handles of the mappings under the BR IB1, the BV IB1
 * and the BV IB2 (0: unmapped). A handle at or above the first was mapped after the submission: its memory was freed and reused under the GPU. */
extern "C" {volatile uint32_t native_adreno_stall[2+NativeAdrenoRingStallWords];volatile uint32_t native_adreno_stall_mem[4+3*17+4];}
/* Which ring that snapshot is about, taken with it. The registers of native_adreno_stall are those of the ring the CP runs, and the
 * fence it names is the one after the waited ring's last written fence, which with two rings can be a fence of the other ring or one
 * already retired: [0] the fence the snapshot names, [1] the fence the timed-out wait was for, [2] that fence's ring (0 high, 1 low),
 * [3] the ring the CP runs, [4] a ring switch in flight, [5] jobs the CP has not finished on ring 0 and [6] on ring 1, [7] whether [0]
 * has a job (bit 0), that job's ring << 8 and its priority + 1 << 16, [8] us since the waited fence's job was submitted (0: no job or
 * no clock), [9] us the snapshot's fence had been pending. A waited fence on a ring the CP does not run, with the other ring busy or
 * idle, is a job waiting for the switch, not a CP that stopped. */
extern "C" {volatile uint32_t native_adreno_stall_ring[10];}
extern "C" {volatile uint32_t native_adreno_switch_timeout[2][30];volatile uint32_t native_adreno_switch_timeouts;volatile uint32_t native_adreno_preempt_nudges;}
extern "C" {volatile uint32_t native_adreno_switch_refused[8];volatile uint32_t native_adreno_idle_recover[2];
volatile uint32_t native_adreno_surface_waits[5];}
/* 16 words of the IB at start, from 12 dwords before the dword the thread has reached (size minus what remains). */
static void peekIb(const NativeAdrenoVm *vm,uint64_t start,uint32_t size,uint32_t remaining,volatile uint32_t *slot)
{
    uint32_t words[16]={};
    const uint32_t reached=remaining<=size?size-remaining:0,first=reached>12?reached-12:0;
    if(vm->peekWordsUncached(start+4ull*first,words,16))for(unsigned i=0;i<16;++i)words[i]=0xdeadbeef;
    slot[0]=first;
    for(unsigned i=0;i<16;++i)slot[1+i]=words[i];
}
/* 16 words around a fetch address whose IB start is unknown: from 12 words before it, or nearer when that crosses into no buffer. */
static void peekFetch(const NativeAdrenoVm *vm,uint64_t fetch,volatile uint32_t *slot)
{
    uint32_t words[16]={},before=12;
    while(before && vm->peekWordsUncached(fetch-4*before,words,16))before-=4;
    if(!before && vm->peekWordsUncached(fetch,words,16))for(unsigned i=0;i<16;++i)words[i]=0xdeadbeef;
    slot[0]=0xffff0000u+before;
    for(unsigned i=0;i<16;++i)slot[1+i]=words[i];
}
/* Where the stalled job's command buffers name the IB2 the thread stopped in: every IB1 of the job (the CP_INDIRECT_BUFFER packets
 * of its ring words) is read for a CP_INDIRECT_BUFFER whose low address word is the IB2 base register's. [0] how many were found,
 * [1] the IB1's place in the job, [2..3] its address, [4] the packet's dword offset in it, [5..10] the packet's four words and the
 * two before it, [11] IB1s read, [12] dwords read, [13] IB1s that could not be read. Nothing found with every IB1 read means the
 * address did not come from the job's commands. */
extern "C" {volatile uint32_t native_adreno_stall_find[14];}
/* The number of the hang the snapshot was taken at, 0 for one of an ordinary stall. A hang's snapshot stays until the next hang:
 * the stalls after it are short ones that end by themselves, and a hang the hang check finds has no waiter that would take one. */
extern "C" {volatile uint32_t native_adreno_stall_hang;}
static bool indirectBuffer(uint32_t header) {return (header>>28)==7u && ((header>>16)&0x7fu)==0x3fu && (header&0x3fffu)==3;}
/* Cap diagnostic IB scanning inside snapshot() (which runs under the driver lock) so a multi-megabyte IB1
 * never freezes GPU recovery and display presentation for minutes while reading DRAM word by word. */
static constexpr uint32_t kSnapshotMaxScanDwords=16384u;
static constexpr uint32_t kSnapshotIb2ShareDwords=8192u;
static constexpr uint32_t kSnapshotFocusHalfWindow=4096u;
static constexpr uint64_t kSnapshotMaxScanUs=50000ull;
struct SnapshotScanBudget {
    uint32_t dwords_left;
    uint64_t deadline_us;
    uint64_t (*now_fn)(void *);
    void *now_cookie;
    bool exhausted() const {
        if(!dwords_left)return true;
        return now_fn && deadline_us && now_fn(now_cookie)>=deadline_us;
    }
    uint32_t take(uint32_t want) {
        if(exhausted())return 0;
        const uint32_t n=want<dwords_left?want:dwords_left;
        dwords_left-=n;
        return n;
    }
};
/* Shared sequentially by findIb2() and findFault() inside snapshot() under the driver lock. */
static uint32_t g_snapshot_chunk[1024];
static void findIb2(const NativeAdrenoVm *vm,const uint32_t *ring_words,size_t ring_count,uint32_t ib2_low,
                    uint64_t focus_ib,uint32_t focus_reached,SnapshotScanBudget &budget)
{
    uint32_t out[14]={};
    uint32_t (&chunk)[1024]=g_snapshot_chunk;
    uint32_t index=0;
    auto scanRange=[&](uint64_t ib1,uint32_t start,uint32_t end,uint32_t ib_index) {
        uint32_t carry[2]={};
        for(uint32_t at=start;at<end && !budget.exhausted();) {
            const uint32_t want=end-at<1024u?end-at:1024u;
            const uint32_t take=budget.take(want);
            if(!take)break;
            if(vm->peekWordsUncached(ib1+4ull*at,chunk,take)) {++out[13];break;}
            out[12]+=take;
            for(uint32_t k=0;k+3<take;++k) {
                if(!indirectBuffer(chunk[k]) || chunk[k+1]!=ib2_low)continue;
                if(!out[0]) {
                    out[1]=ib_index;out[2]=(uint32_t)ib1;out[3]=(uint32_t)(ib1>>32);out[4]=at+k;
                    out[5]=k>=2?chunk[k-2]:carry[0];out[6]=k>=1?chunk[k-1]:carry[1];
                    for(unsigned w=0;w<4;++w)out[7+w]=chunk[k+w];
                }
                ++out[0];
            }
            carry[0]=chunk[take>=2?take-2:0];carry[1]=chunk[take-1];
            at+=take;
        }
    };
    for(size_t i=0;i+3<ring_count && index<256 && !budget.exhausted();++i) {
        if(!indirectBuffer(ring_words[i]))continue;
        const uint64_t ib1=(uint64_t)ring_words[i+2]<<32|ring_words[i+1];
        const uint32_t dwords=ring_words[i+3]&0xfffffu;
        i+=3;++out[11];
        if(focus_ib && ib1==focus_ib && dwords>2u*kSnapshotFocusHalfWindow) {
            const uint32_t reached=focus_reached<=dwords?focus_reached:dwords;
            const uint32_t win_lo=reached>kSnapshotFocusHalfWindow?reached-kSnapshotFocusHalfWindow:0u;
            const uint32_t win_hi=(dwords-reached>kSnapshotFocusHalfWindow)?reached+kSnapshotFocusHalfWindow:dwords;
            scanRange(ib1,win_lo,win_hi,index);
            if(win_lo>0u && !budget.exhausted())scanRange(ib1,0u,win_lo,index);
            if(win_hi<dwords && !budget.exhausted())scanRange(ib1,win_hi,dwords,index);
        } else {
            scanRange(ib1,0u,dwords,index);
        }
        ++index;
    }
    for(unsigned i=0;i<14;++i)native_adreno_stall_find[i]=out[i];
}
/* Where the stalled job's commands hold the faulting address: every IB1 of the job and every IB2 those name (up to 512) are read for
 * dwords equal to the fault's low address word. [0] matches, [1] of those followed by a 0 word (a 64-bit address with no upper word),
 * [2] level of the first match (1 IB1, 2 IB2), [3..4] that IB's address low/high, [5] the match's dword offset in it, [6..15] the eight
 * words before it, the match and the word after. [16] the nearest dword below the fault within 1 MiB followed by a 0 word (a base the
 * faulting fetch could have offset from), [17] its distance, [18] its level, [19..20] its IB, [21] its offset, [22..29] the six words
 * before it, it and the word after. [30] IBs read, [31] dwords read. The fault low word is searched only when its upper word is 0. */
extern "C" {volatile uint32_t native_adreno_stall_fault[32];}
static void findFault(const NativeAdrenoVm *vm,const uint32_t *ring_words,size_t ring_count,uint32_t far_low,
                      uint64_t focus_ib,uint32_t focus_reached,SnapshotScanBudget &budget)
{
    uint32_t out[32]={};
    uint32_t (&chunk)[1024]=g_snapshot_chunk;
    static uint64_t ib2s[512];static uint32_t ib2_size[512];
    uint32_t ib2_count=0,best=0xffffffffu;
    auto scanRange=[&](uint64_t ib,uint32_t start,uint32_t end,uint32_t level) {
        for(uint32_t at=start;at<end && !budget.exhausted();) {
            const uint32_t want=end-at<1024u?end-at:1024u;
            const uint32_t take=budget.take(want);
            if(!take)break;
            if(vm->peekWordsUncached(ib+4ull*at,chunk,take))return;
            out[31]+=take;
            for(uint32_t k=0;k<take;++k) {
                const uint32_t w=chunk[k],next=k+1<take?chunk[k+1]:1;
                if(level==1 && k+3<take && indirectBuffer(w) && ib2_count<512 && chunk[k+2]) {
                    ib2s[ib2_count]=(uint64_t)chunk[k+2]<<32|chunk[k+1];ib2_size[ib2_count++]=chunk[k+3]&0xfffffu;
                }
                if(w==far_low) {
                    if(!out[0]) {
                        out[2]=level;out[3]=(uint32_t)ib;out[4]=(uint32_t)(ib>>32);out[5]=at+k;
                        for(unsigned i=0;i<10;++i) {const int x=(int)k-8+(int)i;out[6+i]=x>=0 && x<(int)take?chunk[x]:0xdeadbeef;}
                    }
                    ++out[0];if(!next)++out[1];
                }
                if(w<far_low && far_low-w<=(1u<<20) && !next && far_low-w<best) {
                    best=far_low-w;out[16]=w;out[17]=best;out[18]=level;out[19]=(uint32_t)ib;out[20]=(uint32_t)(ib>>32);out[21]=at+k;
                    for(unsigned i=0;i<8;++i) {const int x=(int)k-6+(int)i;out[22+i]=x>=0 && x<(int)take?chunk[x]:0xdeadbeef;}
                }
            }
            at+=take;
        }
    };
    auto scan=[&](uint64_t ib,uint32_t dwords,uint32_t level) {
        if(budget.exhausted())return;
        ++out[30];
        if(level==1 && focus_ib && ib==focus_ib && dwords>2u*kSnapshotFocusHalfWindow) {
            const uint32_t reached=focus_reached<=dwords?focus_reached:dwords;
            const uint32_t win_lo=reached>kSnapshotFocusHalfWindow?reached-kSnapshotFocusHalfWindow:0u;
            const uint32_t win_hi=(dwords-reached>kSnapshotFocusHalfWindow)?reached+kSnapshotFocusHalfWindow:dwords;
            scanRange(ib,win_lo,win_hi,level);
            if(win_lo>0u && !budget.exhausted())scanRange(ib,0u,win_lo,level);
            if(win_hi<dwords && !budget.exhausted())scanRange(ib,win_hi,dwords,level);
        } else {
            scanRange(ib,0u,dwords,level);
        }
    };
    for(size_t i=0;i+3<ring_count && !budget.exhausted();++i) {
        if(!indirectBuffer(ring_words[i]))continue;
        scan((uint64_t)ring_words[i+2]<<32|ring_words[i+1],ring_words[i+3]&0xfffffu,1);
        i+=3;
    }
    for(uint32_t i=0;i<ib2_count && !budget.exhausted();++i)scan(ib2s[i],ib2_size[i],2);
    for(unsigned i=0;i<32;++i)native_adreno_stall_fault[i]=out[i];
}
static uint32_t stall_fence,stall_timeouts,stall_stage;   /* stage: 0 none yet, 1 write pointer given again, 2 translations dropped, 3 bus drained */
static uint64_t stall_began_us,stall_last_us;   /* the fence's first and latest timed-out wait */
/* How long fences stayed pending from their first timed-out wait to their last: [i] under 1 << i ms for i < 7, [7] 64 ms or more. */
extern "C" {volatile uint32_t native_adreno_fence_pending[8];}
/* What the stall handler tried: [0] attempts, [1] the fence of the last attempt, [2] attempts after which that fence completed, [3] the
 * timed-out waits that fence had seen when it did. */
/* [4] bus drains, [5] client halt acknowledge, [6] arbiter halt acknowledge, [7] the fence of the last drain, [8] drains after which that fence completed */
extern "C" {volatile uint32_t native_adreno_unstick[15];}
/* The IBs of the last submissions: [slot] fence, iova low/high, bytes, then the first 28 dwords of the first IB. The words are a
 * diagnostic (diag=1, zero otherwise) and are read through NativeAdrenoVm::headWords: the board's uncached reader makes and removes
 * a kernel mapping for every word, 28 pairs a submission under the driver's lock. */
extern "C" {volatile uint32_t native_adreno_ib_log[4][4+28];volatile uint32_t native_adreno_ib_log_count;}
/* Where an accepted submission's time under the driver's lock goes (us, summed; the clock is the caller's): [0] submissions timed,
 * [1] validation, retiring finished jobs and holding the buffers, [2] the write-combine re-assertion and the audits, [3] the pass
 * over the mappings with its cache maintenance (and every 64th time the coherence sample), [4] the submission log, [5] the table
 * switch, the ring and the job record, [6] all of it. A wait_fence before the submission is not in it. */
extern "C" {volatile uint64_t native_adreno_submit_us[8];}
extern "C" volatile uint32_t native_adreno_table_switches[8];
/* Where the last recover() stopped: [0] the step (1 fence read, 2 restart hook, 3 table write, 4 nop encode, 5 replay vm, 6 replay submit), [1] the IOReturn or value there, [2] fence, [3] last submitted. */
extern "C" {volatile uint32_t native_adreno_recover_trace[4];}
/* The jobs' timeline (the newest native_adreno_tl_cap retired, allocated at attach): [0] fence | indirect buffers << 32 | ring status << 58, [1] submit
 * time (us), [2] the CP's always-on counter before the job's buffers, [3] after them (19.2 MHz ticks; 0 when not stamped), [4] GPU level at submit |
 * the submitting pid << 32, [5] when the driver saw the job retired (us, the submission clock), [6] ring | (priority + 1) << 4 | GPU role << 8 |
 * ring the CP ran at submit << 16 | switch in flight << 20 | restarts that replayed it << 24, [7] when it was last replayed (us, 0 never).
 * native_adreno_tl_count is the total. */
/* diag=1, set by the service before any client attaches: the driver's diagnostics (the jobs' timeline, the CP stamps) run only then. */
extern "C" {extern volatile uint32_t native_adreno_diag;}
extern "C" {volatile uint64_t (*native_adreno_tl)[8]=nullptr;volatile uint32_t native_adreno_tl_cap=0;volatile uint32_t native_adreno_tl_count;}
/* The stall handler's actions (the newest 32): [0] time (us), [1] fence, [2] event (1 write pointer given again and translations dropped, 3 bus drain,
 * 4 snapshot, 0 the stall ended) | timed-out waits << 8, [3] time the fence had been pending (us), [4] read and write pointer before | after << 32 for
 * events 1 and 3, [5] client queue, [6] the job's first buffer handle | its buffer count << 48, [7] the sequence number. */
extern "C" {volatile uint64_t native_adreno_stall_log[32][8];volatile uint32_t native_adreno_stall_log_count;}
extern "C" volatile uint32_t native_gpu_dcvs[15] __attribute__((weak_import));
extern "C" {volatile uint32_t native_adreno_job_time[8];volatile uint64_t native_adreno_long_jobs[8][8],native_adreno_slow_jobs[16][8];
    volatile uint32_t native_adreno_stall_kick[26];}
static uint64_t stall_kick_us;   /* when the last first stage acted (us, the submission clock) */
/* Every retired job, whatever the diagnostics: the duration of a job from the CP's stamps when its ring wrote them, else from the
 * driver's clock (see native_adreno_job_time). The 8 longest since boot and the newest 16 over a 120 Hz frame name the job: its
 * process, queue, ring, priority, IBs and their size. */
void NativeAdrenoSubmit::noteJobTime(const Job &job,uint32_t stamped,uint64_t start,uint64_t end)
{
    const uint64_t now=clock_now_?clock_now_(clock_cookie_):0;
    const unsigned r=job.ring<2?job.ring:0;
    const bool newest=!ring_retired_fence_[r] || (int32_t)(job.fence-ring_retired_fence_[r])>0;
    uint64_t us=0;unsigned source=0;
    /* status 31: attached, stamps on, page big enough, acquired, slot read; the stamps count 19.2 MHz ticks. A slot whose end is not
     * after its start, or that spans more than a minute, is another fence's (64 slots) and is not used. */
    if(stamped==31 && end>start && end-start<UINT64_C(19200000)*60) {us=(end-start)*10/192;source=1;}
    else if(now && job.submit_us && now>=job.submit_us) {
        uint64_t began=job.submit_us;
        if(newest && ring_retired_us_[r]>began)began=ring_retired_us_[r];
        us=now-began;source=2;
    }
    if(now && newest) {ring_retired_fence_[r]=job.fence;ring_retired_us_[r]=now;}
    if(native_adreno_stall_kick[0]==job.fence && stall_kick_us && now>=stall_kick_us && !native_adreno_stall_kick[21])
        native_adreno_stall_kick[21]=(uint32_t)(now-stall_kick_us>UINT32_MAX?UINT32_MAX:now-stall_kick_us);
    if(!source)return;
    const uint32_t n=native_adreno_job_time[0];
    native_adreno_job_time[0]=n+1;
    if(source==1)native_adreno_job_time[1]=native_adreno_job_time[1]+1;
    if(us>8000)native_adreno_job_time[2]=native_adreno_job_time[2]+1;
    if(us>16000)native_adreno_job_time[3]=native_adreno_job_time[3]+1;
    if(us>33000)native_adreno_job_time[4]=native_adreno_job_time[4]+1;
    if(us>100000)native_adreno_job_time[5]=native_adreno_job_time[5]+1;
    if(us>native_adreno_job_time[6])native_adreno_job_time[6]=(uint32_t)(us>UINT32_MAX?UINT32_MAX:us);
    const uint64_t row[8]={(uint64_t)job.fence|(uint64_t)(job.word_count/4)<<32|(uint64_t)r<<40|(uint64_t)(uint8_t(job.priority+1)&0xff)<<44|
        (uint64_t)source<<52|(uint64_t)(job.replays<15?job.replays:15)<<56,us,job.ib_bytes,
        (uint64_t)(uint32_t)job.owner|(uint64_t)(job.role&0xff)<<32|(uint64_t)(job.level&0xffff)<<40,job.queue,job.submit_us,
        now>job.submit_us && job.submit_us?now-job.submit_us:0,n};
    unsigned slot=0;
    for(unsigned i=1;i<8;++i)if(native_adreno_long_jobs[i][1]<native_adreno_long_jobs[slot][1])slot=i;
    if(us>native_adreno_long_jobs[slot][1])for(unsigned k=0;k<8;++k)native_adreno_long_jobs[slot][k]=row[k];
    if(us>8000) {
        const uint32_t m=native_adreno_job_time[7];
        for(unsigned k=0;k<8;++k)native_adreno_slow_jobs[m&15][k]=row[k];
        native_adreno_job_time[7]=m+1;
    }
}
/* M4.8 Component C: lock-free one-shot display fence watch (GopFramebuffer <-> Adreno740). */
namespace {
struct DisplayWatch {
    void (*cb)(void *);
    void *ctx;
    uint32_t r0Target;
    uint32_t r1Target;
    uint32_t globalTarget;
    uint32_t useSurface;
    uint32_t armed;
    uint32_t seq;
    uint32_t inFlight;
    uint32_t lastSeq;
    uint32_t lastValid;
    uint32_t lastRingDone[2];
    uint32_t lastGlobalRetired;
};
DisplayWatch gDisplayWatch={};

bool displayWatchReached(uint32_t r0Target,uint32_t r1Target,uint32_t globalTarget,bool useSurface,
    const uint32_t ringDone[2],uint32_t globalRetired)
{
    if(useSurface) {
        const bool r0=(r0Target==0) || (int32_t(ringDone[0]-r0Target)>=0);
        const bool r1=(r1Target==0) || (int32_t(ringDone[1]-r1Target)>=0);
        return r0 && r1;
    }
    return int32_t(globalRetired-globalTarget)>=0;
}

void publishDisplayProgress(const uint32_t ringDone[2],uint32_t globalRetired)
{
    __atomic_fetch_add(&gDisplayWatch.lastSeq,1u,__ATOMIC_ACQ_REL);
    __atomic_store_n(&gDisplayWatch.lastRingDone[0],ringDone[0],__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastRingDone[1],ringDone[1],__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastGlobalRetired,globalRetired,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastValid,1u,__ATOMIC_RELAXED);
    __atomic_fetch_add(&gDisplayWatch.lastSeq,1u,__ATOMIC_RELEASE);
}

void resetDisplayProgress()
{
    __atomic_fetch_add(&gDisplayWatch.lastSeq,1u,__ATOMIC_ACQ_REL);
    __atomic_store_n(&gDisplayWatch.lastValid,0u,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastRingDone[0],0u,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastRingDone[1],0u,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.lastGlobalRetired,0u,__ATOMIC_RELAXED);
    __atomic_fetch_add(&gDisplayWatch.lastSeq,1u,__ATOMIC_RELEASE);
}

void fireDisplayWatchIfClaimed()
{
    uint32_t expected=1u;
    if(!__atomic_compare_exchange_n(&gDisplayWatch.armed,&expected,0u,false,__ATOMIC_ACQ_REL,__ATOMIC_RELAXED))
        return;
    // Dekker SEQ_CST pair with unregister: either unregister sees inFlight>0 and waits, or we see cb==nullptr.
    __atomic_fetch_add(&gDisplayWatch.inFlight,1u,__ATOMIC_SEQ_CST);
    void (*cb)(void *)=__atomic_load_n(&gDisplayWatch.cb,__ATOMIC_SEQ_CST);
    void *ctx=__atomic_load_n(&gDisplayWatch.ctx,__ATOMIC_ACQUIRE);
    if(cb)cb(ctx);
    __atomic_fetch_sub(&gDisplayWatch.inFlight,1u,__ATOMIC_RELEASE);
}
}
extern "C" void native_adreno_register_display_wake(void (*cb)(void *ctx),void *ctx)
{
    if(!cb) {
        __atomic_store_n(&gDisplayWatch.armed,0u,__ATOMIC_SEQ_CST);
        __atomic_store_n(&gDisplayWatch.cb,static_cast<void (*)(void *)>(nullptr),__ATOMIC_SEQ_CST);
        while(__atomic_load_n(&gDisplayWatch.inFlight,__ATOMIC_SEQ_CST)!=0u) {}
        __atomic_store_n(&gDisplayWatch.ctx,static_cast<void *>(nullptr),__ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&gDisplayWatch.armed,0u,__ATOMIC_RELEASE);
    __atomic_store_n(&gDisplayWatch.ctx,ctx,__ATOMIC_RELEASE);
    __atomic_store_n(&gDisplayWatch.cb,cb,__ATOMIC_RELEASE);
}
extern "C" void native_adreno_disarm_display_watch(void)
{
    __atomic_store_n(&gDisplayWatch.armed,0u,__ATOMIC_RELEASE);
}
extern "C" void native_adreno_arm_display_watch(uint32_t r0Target,uint32_t r1Target,uint32_t globalTarget,bool useSurface)
{
    __atomic_store_n(&gDisplayWatch.armed,0u,__ATOMIC_RELEASE);
    __atomic_fetch_add(&gDisplayWatch.seq,1u,__ATOMIC_ACQ_REL);
    __atomic_store_n(&gDisplayWatch.r0Target,r0Target,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.r1Target,r1Target,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.globalTarget,globalTarget,__ATOMIC_RELAXED);
    __atomic_store_n(&gDisplayWatch.useSurface,useSurface?1u:0u,__ATOMIC_RELAXED);
    __atomic_fetch_add(&gDisplayWatch.seq,1u,__ATOMIC_RELEASE);
    __atomic_store_n(&gDisplayWatch.armed,1u,__ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    for(unsigned attempt=0;attempt<4;++attempt) {
        const uint32_t ls1=__atomic_load_n(&gDisplayWatch.lastSeq,__ATOMIC_ACQUIRE);
        if(ls1&1u)continue;
        if(!__atomic_load_n(&gDisplayWatch.lastValid,__ATOMIC_RELAXED))break;
        const uint32_t done[2]={
            __atomic_load_n(&gDisplayWatch.lastRingDone[0],__ATOMIC_RELAXED),
            __atomic_load_n(&gDisplayWatch.lastRingDone[1],__ATOMIC_RELAXED),
        };
        const uint32_t retired=__atomic_load_n(&gDisplayWatch.lastGlobalRetired,__ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if(__atomic_load_n(&gDisplayWatch.lastSeq,__ATOMIC_ACQUIRE)!=ls1)continue;
        if(displayWatchReached(r0Target,r1Target,globalTarget,useSurface,done,retired))
            fireDisplayWatchIfClaimed();
        break;
    }
}
void NativeAdrenoSubmit::checkDisplayWatch(bool forceWake)
{
    if(!__atomic_load_n(&gDisplayWatch.cb,__ATOMIC_ACQUIRE))return;
    uint32_t submitted=0,retired=0,done[2]={0,0};
    const bool known=fenceProgress(&submitted,&retired,done);
    if(known)publishDisplayProgress(done,retired);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if(!__atomic_load_n(&gDisplayWatch.armed,__ATOMIC_ACQUIRE))return;
    if(forceWake) {
        fireDisplayWatchIfClaimed();
        return;
    }
    if(!known)return;
    const uint32_t s1=__atomic_load_n(&gDisplayWatch.seq,__ATOMIC_ACQUIRE);
    if(s1&1u)return;
    const uint32_t r0Target=__atomic_load_n(&gDisplayWatch.r0Target,__ATOMIC_RELAXED);
    const uint32_t r1Target=__atomic_load_n(&gDisplayWatch.r1Target,__ATOMIC_RELAXED);
    const uint32_t globalTarget=__atomic_load_n(&gDisplayWatch.globalTarget,__ATOMIC_RELAXED);
    const bool useSurface=__atomic_load_n(&gDisplayWatch.useSurface,__ATOMIC_RELAXED)!=0u;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if(__atomic_load_n(&gDisplayWatch.seq,__ATOMIC_ACQUIRE)!=s1)return;
    if(displayWatchReached(r0Target,r1Target,globalTarget,useSurface,done,retired))
        fireDisplayWatchIfClaimed();
}
bool NativeAdrenoSubmit::hwRingDoneLockFree(uint32_t done[2],uint32_t *recovery_epoch) const
{
    if(!done)return false;
    done[0]=done[1]=0;
    if(!__atomic_load_n(&attached_,__ATOMIC_ACQUIRE) || __atomic_load_n(&poisoned_,__ATOMIC_ACQUIRE))return false;
    const unsigned count=__atomic_load_n(&ring_count_,__ATOMIC_ACQUIRE);
    if(!count || count>2)return false;
    for(unsigned i=0;i<count;++i) {
        NativeAdrenoRing *const r=const_cast<NativeAdrenoRing *>(rings_[i]);
        if(!r || r->fenceValue(&done[i]))return false;
    }
    if(recovery_epoch)*recovery_epoch=__atomic_load_n(&recovery_epoch_,__ATOMIC_ACQUIRE);
    return true;
}
bool NativeAdrenoSubmit::bothRingsFencesLockFree(uint32_t *r0_sub,uint32_t *r0_hw,uint32_t *r1_sub,uint32_t *r1_hw) const
{
    if(!r0_sub || !r0_hw || !r1_sub || !r1_hw)return false;
    uint32_t done[2]={0,0};
    if(!hwRingDoneLockFree(done,nullptr))return false;
    const unsigned count=__atomic_load_n(&ring_count_,__ATOMIC_ACQUIRE);
    const uint32_t s0=rings_[0]?rings_[0]->lastSubmitted():0;
    const uint32_t s1=(count>1 && rings_[1])?rings_[1]->lastSubmitted():0;
    if(!s0 && !s1)return false;
    *r0_sub=s0;
    *r0_hw=s0?done[0]:0;
    *r1_sub=s1;
    *r1_hw=s1?done[1]:0;
    return true;
}
void NativeAdrenoSubmit::checkDisplayWatchLockFree()
{
    if(!__atomic_load_n(&gDisplayWatch.armed,__ATOMIC_ACQUIRE))return;
    if(!__atomic_load_n(&gDisplayWatch.cb,__ATOMIC_ACQUIRE))return;
    uint32_t done[2]={0,0};
    if(!hwRingDoneLockFree(done,nullptr))return;
    const uint32_t s1=__atomic_load_n(&gDisplayWatch.seq,__ATOMIC_ACQUIRE);
    if(s1&1u)return;
    const uint32_t r0Target=__atomic_load_n(&gDisplayWatch.r0Target,__ATOMIC_RELAXED);
    const uint32_t r1Target=__atomic_load_n(&gDisplayWatch.r1Target,__ATOMIC_RELAXED);
    const uint32_t globalTarget=__atomic_load_n(&gDisplayWatch.globalTarget,__ATOMIC_RELAXED);
    const bool useSurface=__atomic_load_n(&gDisplayWatch.useSurface,__ATOMIC_RELAXED)!=0u;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if(__atomic_load_n(&gDisplayWatch.seq,__ATOMIC_ACQUIRE)!=s1)return;
    bool reached=false;
    if(useSurface)reached=displayWatchReached(r0Target,r1Target,globalTarget,true,done,0);
    else if(__atomic_load_n(&ring_count_,__ATOMIC_ACQUIRE)==1u)reached=int32_t(done[0]-globalTarget)>=0;
    if(reached)fireDisplayWatchIfClaimed();
}
IOReturn NativeAdrenoSubmit::poison()
{
    __atomic_store_n(&poisoned_,true,__ATOMIC_RELEASE);return kIOReturnIOError;
}
NativeAdrenoSubmit::Job *NativeAdrenoSubmit::find(uint32_t fence)
{
    if(fence)for(auto &job:jobs_)if(job.active && job.fence==fence)return &job;
    return nullptr;
}
NativeAdrenoSubmit::Job *NativeAdrenoSubmit::free()
{
    for(auto &job:jobs_)if(!job.active)return &job;
    Job **items=IONewData(Job *,jobs_.count+1);
    Job *job=items?new Job:nullptr;
    if(!job) {if(items)IODeleteData(items,Job *,jobs_.count+1);return nullptr;}
    for(size_t i=0;i<jobs_.count;++i)items[i]=jobs_.items[i];
    items[jobs_.count]=job;
    if(jobs_.items)IODeleteData(jobs_.items,Job *,jobs_.count);
    jobs_.items=items;++jobs_.count;
    return job;
}
IOReturn NativeAdrenoSubmit::attach(NativeAdrenoVm *vm,NativeAdrenoRing *ring)
{
    if(attached_ || poisoned_ || vm_ || ring_)return kIOReturnBusy;
    if(!vm || !ring || vm->poisoned() || ring->poisoned())return kIOReturnBadArgument;
    vm_=vm;ring_=ring;rings_[0]=ring;__atomic_store_n(&ring_count_,1u,__ATOMIC_RELEASE);__atomic_store_n(&attached_,true,__ATOMIC_RELEASE);stats_={};table_vm_=vm;
    resetDisplayProgress();
    resetSurfaceGenTable();
    if(!native_adreno_tl && native_adreno_diag) {   /* the jobs' timeline is a diagnostic (diag=1) */
        const uint32_t cap=16384;
        volatile uint64_t (*memory)[8]=(volatile uint64_t (*)[8])IOMallocZero(sizeof(uint64_t)*8*cap);
        if(memory) {native_adreno_tl=memory;native_adreno_tl_cap=cap;}
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::setTableSwitching(unsigned mode,IOReturn (*write)(void *,uint64_t),void *cookie)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(mode>2 || (mode && !write) || outstanding())return kIOReturnBadArgument;
    table_mode_=mode;write_table_=write;table_cookie_=cookie;table_vm_=vm_;
    for(unsigned i=0;i<ring_count_;++i) {
        if(mode==2)ring(i)->tableInstalled(vm_->ttbr0());
        if(preemption() && ring(i)->resetExecutedTable(vm_->ttbr0()))return poison();
    }
    return kIOReturnSuccess;
}
/* Makes vm the table the GPU runs for the next submission. Mode 1: once every earlier job has finished, the CPU writes TTBR0 (the bank
 * caches translations per ASID, so the switch needs no TLB operation). Mode 2: the ring's next prologue carries the switch, which the CP
 * runs after every earlier submission. */
IOReturn NativeAdrenoSubmit::useVm(NativeAdrenoVm *vm,const NativeAdrenoRingClock *clock,unsigned index)
{
    if(!table_mode_)return kIOReturnSuccess;
    if(table_mode_==2) {ring(index)->useTable(vm->ttbr0());table_vm_=vm;return kIOReturnSuccess;}
    if(vm==table_vm_)return kIOReturnSuccess;
    if(!clock)return kIOReturnBadArgument;
    IOReturn status=waitAll(clock,2000000);
    if(status)return status;
    status=write_table_(table_cookie_,vm->ttbr0());
    if(status)return poison();
    native_adreno_table_switches[1]=native_adreno_table_switches[1]+1;
    table_vm_=vm;return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::forgetVm(NativeAdrenoVm *vm,const NativeAdrenoRingClock *clock,uint32_t timeout_us)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!vm || vm==vm_)return kIOReturnBadArgument;
    IOReturn status=waitAll(clock,timeout_us);
    if(status)return status;
    /* Serialize against any in-flight CP preemption switch before touching CB0 TTBR0 so CPU TTBR0 writes
     * never race the CP's SMMU_INFO restore. */
    if(preemption() && preempt_.inFlight()) {
        uint64_t (*const now_fn)(void *)=clock && clock->now_us?clock->now_us:(preempt_setup_.now?preempt_setup_.now:clock_now_);
        void *const now_cookie=clock && clock->now_us?clock->cookie:(preempt_setup_.now?preempt_setup_.clock:clock_cookie_);
        const uint64_t start=now_fn?now_fn(now_cookie):0;
        for(uint32_t polls=0;preempt_.inFlight() && !preempt_dead_;++polls) {
            driveSwitch(clock);
            if(!preempt_.inFlight() || preempt_dead_)break;
            if((now_fn && now_fn(now_cookie)-start>=timeout_us) || polls>=timeout_us)
                return kIOReturnTimeout;
            if(clock && clock->idle) {
                if(clock->idle(clock->cookie))return kIOReturnTimeout;
            } else {
                IODelay(1);
            }
        }
        if(preempt_.inFlight())return kIOReturnTimeout;
    }
    bool used=table_vm_==vm;
    for(unsigned i=0;i<ring_count_;++i) {
        used=used || ring(i)->table()==vm->ttbr0();
        uint64_t exec=0;
        if(preemption() && ring(i)->executedTable(&exec)==kIOReturnSuccess && exec==vm->ttbr0())used=true;
    }
    if(!used)return kIOReturnSuccess;
    /* The GPU is idle and every queued switch has run: the CPU puts the default table back. */
    status=write_table_?write_table_(table_cookie_,vm_->ttbr0()):kIOReturnNotReady;
    if(status)return poison();
    native_adreno_table_switches[1]=native_adreno_table_switches[1]+1;
    for(unsigned i=0;i<ring_count_;++i) {
        if(table_mode_==2)ring(i)->tableInstalled(vm_->ttbr0());
        if(preemption()) {
            if(ring(i)->resetExecutedTable(vm_->ttbr0()))return poison();
            if(preempt_setup_.pages.smmu_cpu[i])
                (void)NativeAdrenoPreempt::writeSmmuInfo(preempt_setup_.pages.smmu_cpu[i],
                    vm_->ttbr0(),uint32_t(vm_->ttbr0()>>48),0);
        }
    }
    table_vm_=vm_;return kIOReturnSuccess;
}
/* The two rings share one fence numbering: the fence's low bits name its ring in a table the switch fills as each ring issues
 * (FenceMap entries; a fence is 32 bits, so the table is indexed by its low bits and checked against the fence it holds). Fences of
 * the first ring alone (no preemption) go to it without a lookup. */
void NativeAdrenoSubmit::noteFence(uint32_t fence,uint8_t index)
{
    const uint32_t slot=fence&(FenceMap-1);
    fence_tag_[slot]=fence;fence_ring_[slot]=index;
}
NativeAdrenoRing *NativeAdrenoSubmit::ringOfFence(uint32_t fence) const
{
    if(!preemption())return rings_[0];
    for(const auto &job:jobs_)if(job.active && job.fence==fence)return rings_[job.ring];
    if(!fence_tag_)return nullptr;
    const uint32_t slot=fence&(FenceMap-1);
    if(fence_tag_[slot]==fence) {
        const uint8_t index=fence_ring_[slot];
        return index<ring_count_?rings_[index]:rings_[0];
    }
    /* Older than the table: the fence still names its ring by which ring issued it last (each ring's numbers rise). */
    if((int32_t)(fence-rings_[0]->lastSubmitted())<=0)return rings_[0];
    return ring_count_>1?rings_[1]:rings_[0];
}
/* The ring a submission of this priority goes to: high (0), normal-high (4) and real-time (5) to the first, the rest to the second.
 * A ring alone takes everything. */
unsigned NativeAdrenoSubmit::ringForPriority() const
{
    if(!preemption() || preempt_dead_ || table_mode_!=2)return 0;
    /* Mode 2 separates normal work from requested high priorities. */
    const int32_t p=next_priority_;
    return p==2 || p==3 || (preempt_setup_.mode>=2 && (p==1 || p<0))?1:0;
}
/* The ring the next submission of `queue` goes to. A priority change cannot overtake this queue's earlier submissions: it moves
 * rings once its outstanding prefix has completed. Queue IDs are globally scoped. */
unsigned NativeAdrenoSubmit::ringForNext(uint64_t queue) const
{
    if(!preemption())return 0;
    for(const auto &earlier:jobs_)if(earlier.active && earlier.queue==queue)return earlier.ring;
    return next_first_ring_?0:ringForPriority();
}
uint32_t NativeAdrenoSubmit::surfaceWriter(const NativeAdrenoVm *vm,const NativeAdrenoSubmitManifest &manifest,uint64_t queue)
{
    if(!attached_ || !vm || !preemption())return 0;
    const unsigned index=ringForNext(queue);
    uint32_t newest=0;
    for(unsigned other=0;other<ring_count_;++other) {
        uint32_t done=0;
        if(other==index || !ring(other) || ring(other)->fenceValue(&done))continue;
        for(const auto &job:jobs_) {
            if(!job.active || job.ring!=other || !job.surfaces || (int32_t)(job.fence-done)<=0 ||
               (newest && (int32_t)(job.fence-newest)<=0))continue;
            bool match=!job.writes_complete || !manifest.complete;
            for(uint32_t i=0;i<manifest.count && !match;++i) {
                NativeAdrenoWriteTarget use{};
                if(!vm->describeSurfaceTarget(manifest.entries[i].vm_handle,&use))continue;
                for(uint8_t k=0;k<job.write_count && !match;++k)
                    match=job.writes[k].first_pa==use.first_pa || job.writes[k].mid_pa==use.mid_pa || job.writes[k].last_pa==use.last_pa;
            }
            if(match)newest=job.fence;
        }
    }
    return newest;
}
const NativeAdrenoSubmit::Job *NativeAdrenoSubmit::pendingOn(unsigned index)
{
    NativeAdrenoRing *const r=ring(index);
    uint32_t done=0;
    if(!r || r->fenceValue(&done))return nullptr;
    const Job *first=nullptr;
    for(const auto &job:jobs_)
        if(job.active && job.ring==index && (int32_t)(job.fence-done)>0 && (!first || (int32_t)(job.fence-first->fence)<0))first=&job;
    return first;
}
/* Switch by requested priority. Queue FIFO is preserved at submission; explicit cross-queue waits are resolved by the client.
 * IB handles describe command storage, not the resources it accesses, so they cannot prove dependencies. */
void NativeAdrenoSubmit::driveSwitch(const NativeAdrenoRingClock *clock)
{
    (void)clock;
    if(!preemption())return;
    /* A switch the interrupt saw finish (or that finished while its handler could not take the lock) is taken first. */
    if(preempt_.inFlight()) {
        if(!completeSwitch()) {
            /* The CP never finished a switch: no more are tried (the restart in recover() brings the CP back). */
            if(!preempt_dead_ && preempt_.timedOut(PreemptSwitchTimeoutUs)) {
                uint32_t progress[6]={};
                (void)ring(0)->progressState(progress);
                {
                    /* The CP's state at a switch it never finished, for the first two: the stall words (as native_adreno_stall), the
                     * switch control word and rings, then the ring's progress words. */
                    const uint32_t n=native_adreno_switch_timeouts;
                    if(n<2) {
                        uint32_t words[NativeAdrenoRingStallWords]={};
                        (void)ring(0)->stallState(words);
                        volatile uint32_t *row=native_adreno_switch_timeout[n];
                        for(uint32_t i=0;i<NativeAdrenoRingStallWords && i<24;++i)row[i]=words[i];
                        /* and CP_CONTEXT_SWITCH_CNTL as it reads now (bit 0 set: the CP still says the switch runs), with the ring the
                         * CP was leaving and the one it was asked to load */
                        row[22]=preempt_.readCntl();row[23]=0x80000000u|preempt_.loaded()<<8|preempt_.next();
                        for(uint32_t i=0;i<6;++i)row[24+i]=progress[i];
                    }
                    native_adreno_switch_timeouts=n+1;
                }
                preempt_.noteTimeout(progress);
                markPreemptDead(2);
                return;
            }
            /* An MMIO STOP written just as the SQE finishes a ring and parks in waitin (RPTR == WPTR, RBBM_STATUS == 1) may
             * miss the STOP edge or stall in L1; re-arm STOP with a clean 0 -> cntl rising edge (escalating L1 -> L0) and nudge yield. */
            if(!preempt_dead_ && preempt_nudges_<PreemptNudgeMax) {
                const uint32_t threshold=preempt_nudges_==0?PreemptNudgeFirstUs:(PreemptNudgeSecondUs*preempt_nudges_);
                uint32_t hw_wptr=0;
                if(preempt_.timedOut(threshold) && preempt_.idleStuck(&hw_wptr)) {
                    NativeAdrenoRing *const loaded=ring(preempt_.loaded());
                    const uint32_t attempt=preempt_nudges_;
                    ++preempt_nudges_;
                    static const uint32_t kRearmCntl[4]={0x341u,0x101u,0x001u,0x341u};
                    (void)preempt_.rearm(kRearmCntl[attempt&3u]);
                    if(loaded && loaded->nudgePreemptYield(hw_wptr)==kIOReturnSuccess)
                        native_adreno_preempt_nudges=native_adreno_preempt_nudges+1;
                }
            }
            return;
        }
    }
    if(preempt_dead_)return;
    const uint32_t loaded=preempt_.loaded();
    const uint64_t now=clock_now_?clock_now_(clock_cookie_):0;
    if(loaded==1 && now && now<low_slice_until_ && pendingOn(1))return;
    /* Ring 0 is the high ring: while it has work the CP does not leave it for the low ring, and it takes the CP back from the low ring as
     * soon as it has some. The low ring's work still gets the GPU when the high ring is idle, and after it has waited PreemptAgingUs. */
    const Job *const high=pendingOn(0);
    for(unsigned i=0;i<ring_count_;++i) {
        if(i==loaded)continue;
        /* When refcounted OOB is active (IFPC), return cleanly to Ring 0 once Ring 1 drains idle so OOB releases and IFPC resumes. */
        const bool idle_return=(i==0 && loaded==1 && !pendingOn(1) && preempt_.hasOob());
        /* The oldest job waiting on `i` (one the ring's CP has not finished) and whether its buffers are clear of the running ring's. */
        const Job *const first=pendingOn(i);
        if(!first && !idle_return)continue;
        if(i!=0 && high) {
            const uint64_t since=first->submit_us>low_service_us_?first->submit_us:low_service_us_;
            if(!(now && since && now>since && now-since>preempt_aging_us_))continue;
        }
        /* The incoming ring's preemption record keeps what it was given at setup and what the CP saved into it when it switched the
         * ring out (read pointer, info, errno); only the write pointer the CP resumes at is given again before every switch. */
        NativeAdrenoRing *const incoming=ring(i);
        if(!incoming || !preempt_setup_.pages.record_cpu[i] || !preempt_setup_.pages.smmu_cpu[i])continue;
        /* Under IFPC (refcounted OOB installed), hold one OOB window BEFORE touching GX registers or Ring 0, and if Ring 0 was
         * idle (GX may have collapsed and wiped volatile SQE pseudo-registers), re-seed Ring 0's CP_SET_PSEUDO_REG + CP_SET_AMBLE
         * and wait for consumption before triggering 0 -> 1. */
        if(preempt_.hasOob()) {
            if(!preempt_.holdOob()) {switchRefused(1,kIOReturnNotReady,now);return;}
            if(loaded==0 && i==1 && !high) {
                uint64_t (*const now_fn)(void *)=clock && clock->now_us?clock->now_us:(preempt_setup_.now?preempt_setup_.now:clock_now_);
                void *const now_cookie=clock && clock->now_us?clock->cookie:(preempt_setup_.now?preempt_setup_.clock:clock_cookie_);
                const IOReturn seeded=ring(0)->restorePreemptState(now_fn,now_cookie,PreemptSeedTimeoutUs);
                if(seeded) {switchRefused(seeded==kIOReturnTimeout?2:3,seeded,now);return;}
            }
        }
        (void)incoming->writePreemptWptr(preempt_setup_.pages.record_cpu[i]);
        /* Restore the table at the saved CP position. Queued work may name a later VM. */
        uint64_t ttbr0=0;
        if(incoming->executedTable(&ttbr0)) {markPreemptDead(5);return;}
        (void)NativeAdrenoPreempt::writeSmmuInfo(preempt_setup_.pages.smmu_cpu[i],ttbr0,uint32_t(ttbr0>>48),0);
        if(preempt_.trigger(i,true)) {switchSettled(now);incoming->clearRestoreWptr();preempt_nudges_=0;aging_grant_=i==1 && high;ring(0)->setCurrent(false);ring(1)->setCurrent(false);return;}
        switchRefused(4,kIOReturnIOError,now);
        return;
    }
    /* Nothing waits for a switch any more: the window a refused one kept open is let go. */
    if(retry_since_us_ && !preempt_.inFlight() && preempt_.loaded()==0) {
        retry_since_us_=0;ring(0)->dropSeed();preempt_.releaseOob();
    }
}
/* a6xx_preempt_trigger has no refusal: its writes are repeated until the GMU's fence lets them through, and only a watchdog gives up. Here a
 * refused attempt ends with the CP still on its ring, so the next pass makes another; the OOB window stays open for it, which keeps GX on
 * and the words the first ring was given valid. */
void NativeAdrenoSubmit::switchRefused(uint32_t cause,IOReturn status,uint64_t now)
{
    preempt_.noteSkipped();
    native_adreno_switch_refused[0]=native_adreno_switch_refused[0]+1;
    if(cause<5)native_adreno_switch_refused[cause]=native_adreno_switch_refused[cause]+1;
    native_adreno_switch_refused[5]=uint32_t(status);
    const bool passing=status==kIOReturnTimeout || status==kIOReturnNoResources || cause==1 || (cause==4 && !preempt_.doubtful());
    if(!(recover_mode_&NativeAdrenoRecoverRetrySwitch) || !now || !passing) {markPreemptDead(1);return;}
    if(!retry_since_us_)retry_since_us_=now;
    if(now-retry_since_us_>PreemptSwitchTimeoutUs) {markPreemptDead(1);return;}
    if(retry_soon_)retry_soon_(retry_cookie_);
}
void NativeAdrenoSubmit::switchSettled(uint64_t now)
{
    if(!retry_since_us_)return;
    const uint64_t us=now>retry_since_us_?now-retry_since_us_:0;
    if(us>native_adreno_switch_refused[6])native_adreno_switch_refused[6]=uint32_t(us>UINT32_MAX?UINT32_MAX:us);
    native_adreno_switch_refused[7]=native_adreno_switch_refused[7]+1;
    retry_since_us_=0;
}
/* The interrupt's side: a completed switch makes its ring the loaded one and gives that ring's write pointer. */
bool NativeAdrenoSubmit::completeSwitch()
{
    if(!preemption() || !preempt_.inFlight())return false;
    if(!preempt_.complete())return false;
    NativeAdrenoRing *const now=ring(preempt_.loaded());
    for(unsigned i=0;i<ring_count_;++i)ring(i)->setCurrent(false);
    if(!now) {markPreemptDead(6);return false;}
    preempt_nudges_=0;
    now->setCurrent(true);
    const bool restored=now->restorePending();
    if(now->restoreWptr()) {markPreemptDead(6);return false;}
    if(restored)preempt_.noteRestoredWptr();
    if(!preempt_.releaseKeepalive()) {markPreemptDead(7);return false;}
    if(preempt_.loaded()==1) {
        low_service_us_=clock_now_?clock_now_(clock_cookie_):0;
        uint32_t slice_us=aging_grant_?PreemptAgingSliceUs:0;
        if(!aging_grant_ && preempt_min_slice_us_ && !pendingOn(0)) {
            slice_us=preempt_min_slice_us_;
        } else if(aging_grant_ && preempt_min_slice_us_>slice_us) {
            slice_us=preempt_min_slice_us_;
        }
        low_slice_until_=slice_us && low_service_us_?low_service_us_+slice_us:0;
    }
    aging_grant_=false;
    return true;
}
bool NativeAdrenoSubmit::preemptIrq()
{
    if(!completeSwitch())return false;
    // Work arriving during the switch is reconsidered as soon as it completes.
    driveSwitch(nullptr);return true;
}
bool NativeAdrenoSubmit::fenceProgress(uint32_t *submitted,uint32_t *retired,uint32_t *rings)
{
    if(!attached_ || poisoned_ || !submitted || !retired)return false;
    uint32_t done[2]={},issued=fence_issued_;
    for(unsigned i=0;i<ring_count_;++i) {
        if(ring(i)->fenceValue(&done[i]))return false;
        if((int32_t)(ring(i)->lastSubmitted()-issued)>0)issued=ring(i)->lastSubmitted();
    }
    uint32_t prefix=issued;
    for(const auto &job:jobs_)if(job.active && (int32_t)(job.fence-done[job.ring])>0 &&
        (int32_t)((job.fence-1)-prefix)<0)prefix=job.fence-1;
    if(rings){rings[0]=done[0];rings[1]=done[1];}
    *submitted=issued;*retired=prefix;return true;
}
bool NativeAdrenoSubmit::softwareFenceStatus(uint32_t *submitted,uint32_t *global_retired,uint32_t ring_retired[2]) const
{
    if(!attached_ || !submitted || !global_retired || !ring_retired)return false;
    uint32_t issued=fence_issued_;
    uint32_t r_ret[2]={ring(0)->lastSubmitted(),0};
    if(ring_count_>1) {
        const uint32_t r1_last=ring(1)->lastSubmitted();
        r_ret[1]=r1_last?r1_last:r_ret[0];
    } else {
        r_ret[1]=r_ret[0];
    }
    uint32_t g_ret=issued;
    for(const auto &job:jobs_) {
        if(!job.active)continue; /* ONLY false AFTER release(*job) + acquireImportedScoped() finished! */
        if((int32_t)((job.fence-1)-g_ret)<0)g_ret=job.fence-1;
        if(job.ring<2 && (int32_t)((job.fence-1)-r_ret[job.ring])<0)r_ret[job.ring]=job.fence-1;
    }
    if(ring_count_==1 || (ring_count_>1 && !ring(1)->lastSubmitted()))r_ret[1]=r_ret[0];
    *submitted=issued;
    *global_retired=g_ret;
    ring_retired[0]=r_ret[0];
    ring_retired[1]=r_ret[1];
    return true;
}
bool NativeAdrenoSubmit::surfaceFenceProgress(uint64_t first_pa,uint64_t mid_pa,uint64_t last_pa,NativeAdrenoSurfaceFenceInfo *info)
{
    if(!info)return false;
    *info={};
    if(!fenceProgress(&info->global_submitted,&info->global_retired,info->ring_done))return false;
    publishDisplayProgress(info->ring_done,info->global_retired);
    info->recovery_epoch=recovery_epoch_;
    if(preemption())info->flags|=(1u<<3);
    for(const auto &job:jobs_) {
        if(!job.active || job.ring>=2)continue;
        if((int32_t)(job.fence-info->ring_done[job.ring])<=0)continue;
        bool match=false;
        if(!job.writes_complete || !first_pa) {
            match=true;
            info->flags|=(1u<<0);
        } else {
            for(uint8_t k=0;k<job.write_count;++k) {
                const NativeAdrenoWriteTarget &w=job.writes[k];
                if(w.first_pa==first_pa || (mid_pa && w.mid_pa==mid_pa) || (last_pa && w.last_pa==last_pa)) {
                    match=true;
                    break;
                }
            }
        }
        if(match) {
            info->flags|=(job.ring==0?(1u<<1):(1u<<2));
            uint32_t &t=info->surf_target[job.ring];
            if(!t || (int32_t)(job.fence-t)>0)t=job.fence;
        }
    }
    return true;
}
bool NativeAdrenoSubmit::surfaceWritersLeft(uint64_t first_pa,uint32_t state[3],bool *finished)
{
    *finished=true;
    uint32_t done[2]={};
    for(unsigned i=0;i<ring_count_;++i)if(ring(i)->fenceValue(&done[i]))*finished=false;
    const bool first=!state[0] && !state[1];
    bool left=false;
    for(const auto &job:jobs_) {
        if(!job.active || job.ring>=2)continue;
        if(!first && (!state[job.ring] || (int32_t)(job.fence-state[job.ring])>0))continue;
        bool match=!job.writes_complete;
        for(uint8_t k=0;k<job.write_count && !match;++k)match=job.writes[k].first_pa==first_pa;
        if(!match)continue;
        left=true;
        if((int32_t)(job.fence-done[job.ring])>0)*finished=false;
        if(!first)continue;
        if(!job.writes_complete)state[2]=1;
        if(!state[job.ring] || (int32_t)(job.fence-state[job.ring])>0)state[job.ring]=job.fence;
    }
    return left;
}
bool NativeAdrenoSubmit::hasAnyRetiring() const
{
    if(!attached_)return false;
    for(const auto &job:jobs_)if(job.active && job.retiring)return true;
    return false;
}
bool NativeAdrenoSubmit::hasRetiringFenceAtOrBefore(uint32_t fence) const
{
    if(!attached_ || !fence)return false;
    int target_ring=-1;
    for(const auto &job:jobs_) {
        if(job.active && job.fence==fence) {
            if(job.retiring)return true;
            target_ring=(int)(job.ring<2?job.ring:0);
            break;
        }
    }
    if(target_ring<0) {
        uint32_t max_issued=fence_issued_;
        for(unsigned i=0;i<ring_count_;++i)
            if(rings_[i] && (int32_t)(rings_[i]->lastSubmitted()-max_issued)>0)max_issued=rings_[i]->lastSubmitted();
        if(!max_issued || (int32_t)(fence-max_issued)>0)return false;
        if(NativeAdrenoRing *const r=ringOfFence(fence))
            target_ring=(ring_count_>1 && r==rings_[1])?1:0;
    }
    for(const auto &job:jobs_) {
        if(!job.active || !job.retiring)continue;
        const int jring=(int)(job.ring<2?job.ring:0);
        if(target_ring>=0 && jring!=target_ring)continue;
        if((int32_t)(job.fence-fence)<=0)return true;
    }
    return false;
}
bool NativeAdrenoSubmit::fencePending(uint32_t fence)
{
    if(!attached_ || poisoned_ || !fence)return false;
    if(hasRetiringFenceAtOrBefore(fence))return true;
    const Job *const job=find(fence);
    /* Two rings: a fence without a job was retired (wait() succeeds at once) or never handed out (wait() refuses it). */
    if(preemption() && !job)return false;
    NativeAdrenoRing *const r=job?ring(job->ring):ringOfFence(fence);
    uint32_t done=0;
    if(!r || r->poisoned() || fence>r->lastSubmitted() || r->fenceValue(&done))return false;
    return done<fence;
}
IOReturn NativeAdrenoSubmit::setPreemption(NativeAdrenoRing *high,NativeAdrenoRing *low,const PreemptSetup &setup,bool on)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(outstanding())return kIOReturnBusy;
    if(!on) {
        if(preempt_.attached()) {
            if(preempt_.inFlight())return kIOReturnBusy;
            (void)preempt_.detach();
        }
        preempt_on_=false;__atomic_store_n(&ring_count_,1u,__ATOMIC_RELEASE);rings_[1]=nullptr;preempt_nudges_=0;return kIOReturnSuccess;
    }
    if(!high || !low || high==low)return kIOReturnBadArgument;
    if(!high->preemption() || !low->preemption())return kIOReturnBadArgument;
    for(unsigned i=0;i<NativeAdrenoPreemptRingCount;++i)
        if(!setup.pages.record_cpu[i] || !setup.pages.smmu_cpu[i] ||
           !setup.pages.record[i] || !setup.pages.smmu_info[i])return kIOReturnBadArgument;
    if(!fence_tag_)fence_tag_=static_cast<uint32_t *>(IOMallocZero(sizeof(uint32_t)*FenceMap));
    if(!fence_ring_)fence_ring_=static_cast<uint8_t *>(IOMallocZero(FenceMap));
    if(!fence_tag_ || !fence_ring_)return kIOReturnNoMemory;
    /* Each ring's SMMU info and record, filled once here (the switch rewrites them before every move). */
    for(unsigned i=0;i<NativeAdrenoPreemptRingCount;++i) {
        NativeAdrenoRing *const r=i==0?high:low;
        const uint64_t ttbr0=table_vm_->ttbr0();
        if(!NativeAdrenoPreempt::writeSmmuInfo(setup.pages.smmu_cpu[i],ttbr0,uint32_t(ttbr0>>48),0))return kIOReturnBadArgument;
        if(r->resetExecutedTable(ttbr0))return kIOReturnIOError;
        (void)r->writePreemptRecord(setup.pages.record_cpu[i]);
    }
    uint32_t aging=PreemptAgingDefaultUs;
    if(PE_parse_boot_argn("gpu-preempt-aging-us",&aging,sizeof aging)) {
        if(aging<PreemptAgingMinUs)aging=PreemptAgingMinUs;
        else if(aging>PreemptAgingMaxUs)aging=PreemptAgingMaxUs;
    }
    uint32_t min_slice=PreemptMinSliceDefaultUs;
#ifdef __APPLE__
    static const char kMinSliceArg[] __attribute__((section("__DATA_CONST,__const")))="gpu-preempt-min-slice-us";
#else
    static const char kMinSliceArg[]="gpu-preempt-min-slice-us";
#endif
    if(PE_parse_boot_argn(kMinSliceArg,&min_slice,sizeof min_slice)) {
        if(min_slice>PreemptMinSliceMaxUs)min_slice=PreemptMinSliceMaxUs;
    }
    preempt_aging_us_=aging;preempt_min_slice_us_=min_slice;preempt_nudges_=0;
    rings_[0]=high;rings_[1]=low;__atomic_store_n(&ring_count_,2u,__ATOMIC_RELEASE);
    gpuTraceEvent(GpuTraceConfig,0,2,setup.mode,table_mode_,PreemptSwitchTimeoutUs,preempt_aging_us_,PreemptAgingSliceUs);
    high->setCurrent(true);low->setCurrent(false);
    preempt_setup_=setup;low_service_us_=low_slice_until_=0;aging_grant_=false;
    const IOReturn attached_preempt=preempt_.attach(&setup.io,setup.pages,0,setup.now,setup.clock);
    if(attached_preempt) {__atomic_store_n(&ring_count_,1u,__ATOMIC_RELEASE);rings_[1]=nullptr;return attached_preempt;}
    preempt_on_=true;
    return kIOReturnSuccess;
}
extern "C" void fuxi_ramoops_note(const char *fmt,...) __attribute__((weak_import));
IOReturn NativeAdrenoSubmit::release(Job &job,bool acquire_imports)
{
    if(&fuxi_ramoops_note)fuxi_ramoops_note("G- %u",job.fence);
    IOReturn status=kIOReturnSuccess;
    NativeAdrenoVm *vm=job.vm?job.vm:vm_;
    /* A process's address space that was taken out of use keeps every buffer it mapped (NativeAdrenoVm::failAt), so its job has
     * nothing to give back; the job ends here and the other processes go on. The kernel's own address space failing stops all. */
    if(vm!=vm_ && vm->poisoned()) {++dropped_jobs_;native_adreno_recover_trace[0]=20;native_adreno_recover_trace[1]=dropped_jobs_;job.reset();return kIOReturnSuccess;}
    for(size_t i=0;i<job.count;++i) {
        IOReturn retired=vm->retireJobAfterCompletion(job.handles[i]);
        if(retired)status=retired;else ++stats_.references_retired;
    }
    if(status)return poison();
    if(acquire_imports) {
        if(job.scoped_imports) {
            size_t write_count=0;
            for(size_t i=0;i<job.count;++i)if(job.handle_write_import[i])retire_handles_[write_count++]=job.handles[i];
            if(vm->acquireImportedScoped(retire_handles_,write_count))return poison();
        } else {
            if(vm->acquireImportedScoped(job.manifest,job.is_ws))return poison();
        }
    }
    if(!job.scoped_imports)vm->obs3AuditComplete(job.manifest,job.is_ws);
    {
        uint64_t start=0,end=0;
        NativeAdrenoRing *r=ringOfFence(job.fence);
        const uint32_t stamped=r?r->timeline(job.fence,&start,&end):0;
        gpuTraceEvent(GpuTraceRetire,job.owner,job.fence,job.queue,job.ring,job.submit_us,start,end,stamped,job.replays);
        noteJobTime(job,stamped,start,end);
        if(native_adreno_tl_cap) {
            const uint32_t n=native_adreno_tl_count;volatile uint64_t *slot=native_adreno_tl[n&(native_adreno_tl_cap-1)];
            slot[0]=(uint64_t)job.fence|(uint64_t)job.count<<32|(uint64_t)stamped<<58;slot[1]=job.submit_us;
            slot[2]=start;slot[3]=end;slot[4]=(uint64_t)job.level|(uint64_t)(uint32_t)job.owner<<32;
            slot[5]=clock_now_?clock_now_(clock_cookie_):0;
            slot[6]=(uint64_t)job.ring|(uint64_t)uint8_t(job.priority+1)<<4|(uint64_t)job.role<<8|(uint64_t)job.loaded<<16|
                (uint64_t)job.flight<<20|(uint64_t)job.replays<<24;
            slot[7]=job.replay_us;
            native_adreno_tl_count=n+1;
        }
    }
    job.reset();return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::detach()
{
    if(poisoned_ || outstanding() || (preempt_.attached() && preempt_.inFlight()))return kIOReturnBusy;
    if(!attached_)return kIOReturnNotReady;
    if(preempt_.attached())(void)preempt_.detach();
    preempt_on_=false;__atomic_store_n(&ring_count_,1u,__ATOMIC_RELEASE);rings_[1]=nullptr;
    resetDisplayProgress();
    resetSurfaceGenTable();
    global_imports_.release();
    __atomic_store_n(&attached_,false,__ATOMIC_RELEASE);vm_=nullptr;ring_=nullptr;return kIOReturnSuccess;
}
bool NativeAdrenoSubmit::queueOutstanding(uint64_t queue) const
{
    return rangeOutstanding(queue,1);
}
bool NativeAdrenoSubmit::rangeOutstanding(uint64_t first,uint64_t count) const
{
    for(const auto &job:jobs_)if(job.active && job.queue-first<count)return true;
    return false;
}
size_t NativeAdrenoSubmit::outstanding() const
{
    size_t count=0;for(const auto &job:jobs_)if(job.active)++count;return count;
}
IOReturn NativeAdrenoSubmit::submit(const NativeAdrenoSubmitBuffer *buffers,size_t count,
    uint64_t queue,uint32_t *fence)
{
    return submit(nullptr,buffers,count,queue,fence,nullptr);
}
IOReturn NativeAdrenoSubmit::submit(NativeAdrenoVm *vm,const NativeAdrenoSubmitBuffer *buffers,size_t count,
    uint64_t queue,uint32_t *fence,const NativeAdrenoRingClock *clock,const NativeAdrenoSubmitManifest *manifest)
{
    return submit(vm,buffers,count,queue,fence,clock,false,nullptr,0,manifest);
}
IOReturn NativeAdrenoSubmit::submit(NativeAdrenoVm *vm,const NativeAdrenoSubmitBuffer *buffers,size_t count,
    uint64_t queue,uint32_t *fence,const NativeAdrenoRingClock *clock,
    bool scoped_imports,const NativeAdrenoSubmitImport *imports,size_t import_count,
    const NativeAdrenoSubmitManifest *manifest)
{
    const bool is_ws=next_is_ws_;next_is_ws_=false;
    if(!fence)return kIOReturnBadArgument;*fence=0;
    if(!vm)vm=vm_;
    NativeAdrenoVm *const vm_=vm;   /* this submission's VM: every vm_ below is the job's own */
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    /* msm_ioctl_gem_submit refuses a VM a hang made unusable. */
    if(vm->unusable())return kIOReturnNotPermitted;
    if(!buffers || !count || count>SubmitMaxBuffers)return kIOReturnBadArgument;
    if(scoped_imports && (import_count>SubmitMaxBuffers-count || (import_count && !imports)))return kIOReturnBadArgument;
    /* The phases' clock: each lap takes the time since the one before; an accepted submission adds them to native_adreno_submit_us. */
    uint64_t lap_us=clock && clock->now_us?clock->now_us(clock->cookie):0,laps[6]={};
    const uint64_t began_us=lap_us;
    auto lap=[&](unsigned slot) {
        if(!began_us)return;
        const uint64_t now=clock->now_us(clock->cookie);
        laps[slot]=now-lap_us;lap_us=now;
    };
    native_adreno_submit_ibs[0]=native_adreno_submit_ibs[0]+1;native_adreno_submit_ibs[1]=native_adreno_submit_ibs[1]+(uint32_t)count;
    if(count>native_adreno_submit_ibs[2])native_adreno_submit_ibs[2]=(uint32_t)count;
    if(count>16)native_adreno_submit_ibs[3]=native_adreno_submit_ibs[3]+1;
    /* Every buffer is validated against the live VM before any reference. */
    uint64_t *handles=scratch_handles_;size_t handle_count=0;
    uint8_t *import_modes=scratch_import_modes_;
    uint8_t *write_imports=scratch_write_imports_;
    uint64_t *import_handles=scratch_import_handles_;size_t import_handle_count=0;
    uint64_t *gpu_write_handles=scratch_gpu_write_handles_;size_t gpu_write_handle_count=0;
    uint32_t *words=scratch_words_;size_t word_count=0;
    uint64_t ib_bytes=0;
    static_assert(sizeof(scratch_words_)/sizeof(scratch_words_[0])>=SubmitMaxBuffers*(1+SubmitIbWords),"ring words");
    for(size_t i=0;i<count;++i) {
        const NativeAdrenoSubmitBuffer &buffer=buffers[i];
        if(!buffer.handle || !buffer.bytes || (buffer.bytes&3) || buffer.bytes>SubmitMaxIbBytes)
            return nativeAdrenoSubmitRejected(kIOReturnBadArgument,NativeAdrenoSubmitIbSize,
                uint32_t(i),buffer.handle,buffer.iova,buffer.bytes,0,SubmitMaxIbBytes);
        uint64_t iova=0;size_t bytes=0;unsigned permissions=0;
        IOReturn status=vm_->describe(buffer.handle,&iova,&bytes,&permissions);
        if(status)return nativeAdrenoSubmitRejected(status,NativeAdrenoSubmitMapping,
            uint32_t(i),buffer.handle,buffer.iova,buffer.bytes);
        if(!(permissions&ArmSmmu4KRead) || buffer.iova<iova ||
            buffer.iova-iova>bytes || buffer.bytes>bytes-(buffer.iova-iova))
            return nativeAdrenoSubmitRejected(kIOReturnBadArgument,NativeAdrenoSubmitRange,
                uint32_t(i),buffer.handle,buffer.iova,buffer.bytes,iova,bytes,permissions);
        uint32_t header=0;
        if(AdrenoPM4Type7(SubmitIndirectBuffer,SubmitIbWords,&header)!=AdrenoPM4Success)
            return poison();
        words[word_count++]=header;
        words[word_count++]=(uint32_t)buffer.iova;
        words[word_count++]=(uint32_t)(buffer.iova>>32);
        words[word_count++]=(uint32_t)(buffer.bytes/4);
        ib_bytes+=buffer.bytes;
        bool known=false;
        for(size_t j=0;j<handle_count;++j)if(handles[j]==buffer.handle) {known=true;break;}
        if(!known) {import_modes[handle_count]=0;handles[handle_count++]=buffer.handle;}
    }
    if(scoped_imports) {
        for(size_t i=0;i<import_count;++i) {
            const NativeAdrenoSubmitImport &imp=imports[i];
            if(!imp.handle || (imp.mode!=1u && imp.mode!=2u && imp.mode!=3u))
                return nativeAdrenoSubmitRejected(kIOReturnBadArgument,NativeAdrenoSubmitIbSize,
                    uint32_t(count+i),imp.handle,0,imp.mode);
            uint64_t iova=0;size_t bytes=0;unsigned permissions=0;
            IOReturn status=vm_->describe(imp.handle,&iova,&bytes,&permissions);
            if(status)return nativeAdrenoSubmitRejected(status,NativeAdrenoSubmitMapping,
                uint32_t(count+i),imp.handle,0,imp.mode);
            if(!(permissions&ArmSmmu4KRead))
                return nativeAdrenoSubmitRejected(kIOReturnBadArgument,NativeAdrenoSubmitRange,
                    uint32_t(count+i),imp.handle,0,imp.mode,iova,bytes,permissions);
            size_t slot=handle_count;
            for(size_t j=0;j<handle_count;++j)if(handles[j]==imp.handle) {slot=j;break;}
            if(slot==handle_count) {
                if(handle_count>=SubmitMaxBuffers)
                    return nativeAdrenoSubmitRejected(kIOReturnBadArgument,NativeAdrenoSubmitRequest,
                        uint32_t(count+i),imp.handle,iova,bytes,0,SubmitMaxBuffers,imp.mode);
                handles[handle_count]=imp.handle;
                import_modes[handle_count]=uint8_t(imp.mode);
                ++handle_count;
            } else {
                /* Bitwise OR merges duplicate entries conservatively: 1|2=3, 2|3=3, 1|3=3, 2|2=2, 1|1=1. */
                import_modes[slot]|=uint8_t(imp.mode);
            }
        }
        for(size_t j=0;j<handle_count;++j) {
            /* mode 1: read-only (publish before submit, skip acquire)
             * mode 2: DPU-scanout-only GPU write (hold VM ref, skip CPU publish & acquire unless gpu-maint-all=1)
             * mode 3: read+write (publish before submit + acquire on complete) */
            write_imports[j]=(import_modes[j]==3u)?1u:0u;
            if(import_modes[j]==1u || import_modes[j]==3u)import_handles[import_handle_count++]=handles[j];
            if(import_modes[j]==2u || import_modes[j]==3u)gpu_write_handles[gpu_write_handle_count++]=handles[j];
        }
    } else {
        for(size_t j=0;j<handle_count;++j)write_imports[j]=0;
    }
    /* Never run publishForDevice() (dc cvac) or enqueue GPU DMA while any unlocked dc civac is in flight
     * (excludes cross-VM owned<->imported physical aliases as well as same-VM pinned mappings). */
    if(hasAnyRetiring() || vm_->hasPinnedConflict(manifest,handles,handle_count))return kIOReturnBusy;
    IOReturn swept=retireCompleted(defer_submit_acquire_);
    if(swept)return nativeAdrenoSubmitRejected(swept,NativeAdrenoSubmitRetirement);
    if(defer_submit_acquire_ && outstanding()>=64) {
        swept=retireCompleted(false);
        if(swept)return nativeAdrenoSubmitRejected(swept,NativeAdrenoSubmitRetirement);
    }
    Job *job=free();
    if(!job && defer_submit_acquire_) {
        swept=retireCompleted(false);
        if(swept)return nativeAdrenoSubmitRejected(swept,NativeAdrenoSubmitRetirement);
        job=free();
    }
    if(!job)return hasAnyRetiring()?kIOReturnBusy:kIOReturnNoMemory;
    for(size_t i=0;i<handle_count;++i) {
        IOReturn status=vm_->holdJob(handles[i]);
        if(status) {
            const uint32_t rejected=uint32_t(i);const uint64_t handle=handles[i];
            while(i) {vm_->retireJobAfterCompletion(handles[--i]);++stats_.references_retired;}
            return nativeAdrenoSubmitRejected(status,NativeAdrenoSubmitReference,
                rejected,handle);
        }
        ++stats_.references_held;
    }
    lap(1);
    uint32_t value=0;
    /* int-070: the first IB word as the kernel's cacheable alias and DRAM see it before any maintenance, then DRAM after the CPU
     * caches over every mapped BO are cleaned and invalidated. The board shows the last submission's record on a stall. */
    uint32_t cached=~0u,before=~0u,ignored=0,after=~0u;
    /* Write-combined stores this CPU made before the call (the client's command words) complete before anything below. */
    __asm__ volatile("dsb sy":::"memory");
    /* int-098/099: with write-combined user BOs and no maintenance the CP stopped at the end of the first IB, as in int-065..069 when an
     * IB sat in a CPU cache. While write-combined BOs are trusted, every line of this submission's IBs is compared as a CPU cache and
     * DRAM hold it (bounded). A dirty line means a client view still caches its BOs: maintain every BO from now on, this submission
     * included (the audit already wrote the IB lines back; the rest of the BOs may hold more). */
    if(vm_->writeCombinedTrusted()) {
        /* int-100: the dirty IB page was back at XNU's default (cacheable) attribute. Write-combine every such page again first; the
         * pmap writes its lines back on the way, so the audit below should then find none. */
        uint32_t reset=0;
        IOReturn audited=vm_->reassertWriteCombined(&reset);
        native_adreno_wc_audit[5]=native_adreno_wc_audit[5]+reset;
        uint32_t lines=0,dirty=0,stale=0;size_t budget=SubmitAuditBytes;
        /* The re-assertion above is the correction and runs every time; the audit only detects. It found no dirty line in int-141's
         * 133798 nor in i566's 2765132 (1358 audits of every eighth submission, about 2 ms each under the publish lock, so every eighth
         * frame of every client waited), so only the first 16 submissions are compared, and only with gpu-audit=1. */
        ++audit_tick_;
        const bool audit_now=audit_tick_<=16 && auditsWanted();
        if(!audit_now)budget=0;
        for(size_t i=0;i<count && budget && !audited;++i) {   /* a failed re-assertion skips the audit and ends the trust */
            const size_t bytes=buffers[i].bytes<budget?(size_t)buffers[i].bytes:budget;
            audited=vm_->auditRange(buffers[i].iova,bytes,&lines,&dirty,&stale);budget-=bytes;
        }
        if(audit_now && audited!=kIOReturnUnsupported) {   /* no board hook (host): nothing to compare */
            native_adreno_wc_audit[0]=native_adreno_wc_audit[0]+1;
            native_adreno_wc_audit[1]=native_adreno_wc_audit[1]+lines;
            native_adreno_wc_audit[2]=native_adreno_wc_audit[2]+dirty;
            native_adreno_wc_audit[3]=native_adreno_wc_audit[3]+stale;
            if(audited)native_adreno_wc_audit[4]=audited;
        }
        if(dirty || (audited && audited!=kIOReturnUnsupported)) {
            vm_->distrustWriteCombined();
            native_adreno_wc_distrusted=native_adreno_coherence[0]+1;
        }
    }
    /* The driver's own buffers (ring, memptrs, SQE, preemption records) are not cleaned at every submission: their writers keep the
     * GPU's view current (NativeAdrenoMemory::declareSynchronized). The first 8 submissions and every 1024th after them compare the
     * head of each one as a CPU cache and DRAM hold it (the ring lines the submission before stored are among them); a dirty line (a
     * writer that stored through a cacheable mapping and did not clean) ends that trust for good, and from this submission on they
     * are cleaned every time. */
    if((native_adreno_submit_ibs[0]<=8 || !(native_adreno_submit_ibs[0]&1023)) && !native_adreno_sync_audit[4] && auditsWanted()) {
        uint32_t lines=0,dirty=0,stale=0;
        const IOReturn audited=vm_->auditSynchronized(&lines,&dirty,&stale);
        if(audited!=kIOReturnUnsupported) {   /* no board hook (host): nothing to compare */
            native_adreno_sync_audit[0]=native_adreno_sync_audit[0]+1;
            native_adreno_sync_audit[1]=native_adreno_sync_audit[1]+lines;
            native_adreno_sync_audit[2]=native_adreno_sync_audit[2]+dirty;
            native_adreno_sync_audit[3]=native_adreno_sync_audit[3]+stale;
            if(audited)native_adreno_sync_audit[5]=(uint32_t)audited;
            if(dirty || audited)native_adreno_sync_audit[4]=native_adreno_sync_audit[0];
        }
    }
    lap(2);
    /* The coherence sample reads the first IB's word through a fresh uncached mapping before and after the publication: every 64th
     * submission only (two such mappings per submission were CPU time on every frame). */
    static uint32_t coherence_turn;
    const bool sample=auditsWanted() && !(coherence_turn++&63);
    if(sample)(void)vm_->sampleWord(buffers[0].iova,&cached,&before);
    IOReturn status=kIOReturnSuccess;
    if(scoped_imports) {
        memset(&pending_manifest_,0,sizeof(pending_manifest_));
        status=vm_->publishMappedScoped(import_handles,import_handle_count,gpu_write_handles,gpu_write_handle_count);
    } else {
        vm_->obs3AuditSubmit(manifest,&pending_manifest_,next_owner_,is_ws);
        status=vm_->publishMappedScoped(&pending_manifest_,is_ws);
    }
    if(!status && sample) {
        (void)vm_->sampleWord(buffers[0].iova,&ignored,&after);
        native_adreno_coherence[0]=native_adreno_coherence[0]+1;
        native_adreno_coherence[1]=cached;native_adreno_coherence[2]=before;native_adreno_coherence[3]=after;
        if(cached!=before || before!=after) {
            if(!native_adreno_coherence[4]) {
                native_adreno_coherence[5]=cached;native_adreno_coherence[6]=before;native_adreno_coherence[7]=after;
            }
            native_adreno_coherence[4]=native_adreno_coherence[4]+1;
        }
    }
    /* No TLB invalidation before a submission: a map fills only invalid leaves (no TLB holds an invalid descriptor), an unmap drops
     * its own pages before it returns, and the tables above the leaves never change. The TLBIALL here emptied the GPU's TLB on every
     * submission (10944 in i568), so each frame began with page walks. A stalled fence still invalidates (below). */
    if(status) {
        for(size_t i=0;i<handle_count;++i) {vm_->retireJobAfterCompletion(handles[i]);++stats_.references_retired;}
        return nativeAdrenoSubmitRejected(status,NativeAdrenoSubmitPublish);
    }
    lap(3);
    /* The ring this job goes to (the first ring alone unless the board turned the switch on). */
    const unsigned index=ringForNext(queue);
    if(!index && next_first_ring_ && ringForPriority()) {
        native_adreno_surface_waits[3]=native_adreno_surface_waits[3]+1;
        if(next_owner_)native_adreno_surface_waits[4]=uint32_t(next_owner_);
    }
    NativeAdrenoRing *const target=ring(index);
    {
        const uint32_t slot=native_adreno_ib_log_count&3;uint32_t head[28]={};
        if(native_adreno_diag)(void)vm_->headWords(buffers[0].handle,buffers[0].iova,head,28);
        native_adreno_ib_log[slot][0]=target->lastSubmitted()+1;native_adreno_ib_log[slot][1]=(uint32_t)buffers[0].iova;
        native_adreno_ib_log[slot][2]=(uint32_t)(buffers[0].iova>>32);native_adreno_ib_log[slot][3]=(uint32_t)buffers[0].bytes;
        for(unsigned i=0;i<28;++i)native_adreno_ib_log[slot][4+i]=head[i];
        native_adreno_ib_log_count=native_adreno_ib_log_count+1;
    }
    lap(4);
    target->useContext(ring(0)->context());
    status=useVm(vm,clock,index);
    if(status) {
        for(size_t i=0;i<handle_count;++i) {vm_->retireJobAfterCompletion(handles[i]);++stats_.references_retired;}
        return nativeAdrenoSubmitRejected(status,NativeAdrenoSubmitTable,index,0,vm->ttbr0());
    }
    /* One numbering for both rings: a fence tells its own ring, and a switch's arrival retires the jobs queued behind it. */
    /* The board's earlier submissions (the CP init and the probes) numbered themselves on the first ring: the next number is above
     * every ring's newest, and above the last this object handed out. */
    uint32_t base=fence_issued_;
    for(unsigned i=0;i<ring_count_;++i)if((int32_t)(ring(i)->lastSubmitted()-base)>0)base=ring(i)->lastSubmitted();
    const uint32_t number=(value=base)+1;
    status=preemption()?target->submitFramed(words,word_count,number,&value):target->submitFramed(words,word_count,&value);
    if(status) {
        if(!value)fence_issued_=base;
        /* A poisoned ring may already have consumed the WPTR write, so the
         * referenced buffers cannot be retired here. */
        memset(&pending_manifest_,0,sizeof(pending_manifest_));
        if(target->poisoned()) {
            job->reset();++stats_.poisoned_jobs;
            for(size_t i=0;i<handle_count;++i){job->handles[i]=handles[i];job->handle_write_import[i]=write_imports[i];}
            job->scoped_imports=scoped_imports;
            job->count=handle_count;job->queue=queue;job->active=true;job->vm_next=vm_->nextHandle();job->vm=vm;
            return poison();
        }
        while(handle_count) {vm_->retireJobAfterCompletion(handles[--handle_count]);++stats_.references_retired;}
        /* No room in the ring yet: the caller waits for an earlier job and submits again. */
        return nativeAdrenoSubmitRejected(status==kIOReturnNoResources?kIOReturnBusy:status,
            NativeAdrenoSubmitRing,index,0,0,word_count,target->lastSubmitted(),base,number);
    }
    for(size_t i=0;i<handle_count;++i){job->handles[i]=handles[i];job->handle_write_import[i]=write_imports[i];}
    job->scoped_imports=scoped_imports;
    job->count=handle_count;job->fence=value;job->queue=queue;job->active=true;job->vm_next=vm_->nextHandle();job->vm=vm;
    job->context=target->context();job->word_count=word_count;job->ring=uint8_t(index);
    job->priority=int8_t(next_priority_);job->role=uint8_t(next_role_);
    job->ib_bytes=(uint32_t)(ib_bytes>UINT32_MAX?UINT32_MAX:ib_bytes);
    job->loaded=uint8_t(preemption()?preempt_.loaded():0);job->flight=preemption() && preempt_.inFlight()?1:0;
    if(preemption()) {fence_issued_=value;noteFence(value,uint8_t(index));}
    job->submit_us=clock && clock->now_us?clock->now_us(clock->cookie):0;
    if(clock && clock->now_us) {clock_now_=clock->now_us;clock_cookie_=clock->cookie;}
    job->level=&native_gpu_dcvs?native_gpu_dcvs[1]:0;
    job->owner=next_owner_;next_owner_=0;
    job->is_ws=is_ws;
    job->surfaces=next_surfaces_;
    job->write_count=0;
    if(scoped_imports) {
        bool complete=true;
        for(size_t j=0;j<handle_count;++j) {
            if(import_modes[j]!=2u && import_modes[j]!=3u)continue;
            NativeAdrenoWriteTarget wtarget{};
            if(!vm_->describeSurfaceTarget(handles[j],&wtarget)) {complete=false;break;}
            bool dup=false;
            for(uint8_t k=0;k<job->write_count;++k) {
                if(job->writes[k].first_pa==wtarget.first_pa && job->writes[k].mid_pa==wtarget.mid_pa &&
                   job->writes[k].last_pa==wtarget.last_pa && job->writes[k].byte_len==wtarget.byte_len) {dup=true;break;}
            }
            if(dup)continue;
            if(job->write_count>=Job::JobWriteMax) {complete=false;break;}
            job->writes[job->write_count++]=wtarget;
        }
        job->writes_complete=complete && !global_imports_.hasPartialAlias();
    } else {
        job->writes_complete=vm_->collectWriteTargets(pending_manifest_,job->writes,Job::JobWriteMax,&job->write_count);
    }
    recordSurfaceWrites(job->writes,job->write_count,job->writes_complete);
    memcpy(&job->manifest,&pending_manifest_,sizeof(job->manifest));memset(&pending_manifest_,0,sizeof(pending_manifest_));
    gpuTraceEvent(GpuTraceSubmit,job->owner,value,queue,index,job->priority,job->role,job->loaded,job->flight,job->context,job->submit_us,handle_count);
    for(size_t i=0;i<word_count;++i)job->words[i]=words[i];
    ++stats_.submissions;
    if(outstanding()>stats_.peak_jobs)stats_.peak_jobs=outstanding();
    *fence=value;
    driveSwitch(clock);
    lap(5);
    if(began_us) {
        native_adreno_submit_us[0]=native_adreno_submit_us[0]+1;
        for(unsigned i=1;i<6;++i)native_adreno_submit_us[i]=native_adreno_submit_us[i]+laps[i];
        native_adreno_submit_us[6]=native_adreno_submit_us[6]+(lap_us-began_us);
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::observeFence(uint32_t fence,const NativeAdrenoRingClock *clock,
    uint32_t timeout_us)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!fence)return kIOReturnBadArgument;
    if(hasRetiringFenceAtOrBefore(fence))return kIOReturnBusy;
    if(preemption() && fence_issued_ && (int32_t)(fence-fence_issued_)<=0 && !find(fence))return kIOReturnSuccess;
    driveSwitch(clock);
    NativeAdrenoRing *const r=ringOfFence(fence);
    if(!r)return kIOReturnBadArgument;
    const NativeAdrenoRingFence result=waitOnRing(r,false,fence,clock,timeout_us,nullptr);
    if(result==NativeAdrenoRingFencePoisoned)return poison();
    if(result==NativeAdrenoRingFenceArgument)return kIOReturnBadArgument;
    if(result==NativeAdrenoRingFenceTimeout)return kIOReturnTimeout;
    return kIOReturnSuccess;
}
/* A stage runs once per stalled fence: when the stage before it has run and the fence has been pending long enough. */
static bool stage_due(uint32_t stage,uint32_t before,uint64_t pending,uint64_t after_us)
{
    return stage==before && pending>=after_us;
}
/* The CP snapshot is taken at 50 ms and at 1 s of one stall. */
static uint32_t stall_snapshots;
static bool snapshot_due(uint32_t *taken,uint64_t pending)
{
    const uint32_t want=pending>=1000000?2:pending>=50000?1:0;
    if(want<=*taken)return false;
    *taken=want;return true;
}
void NativeAdrenoSubmit::noteStall(uint32_t observed,const NativeAdrenoRingClock *clock,uint32_t waited)
{
    const uint32_t next=observed+1;   /* the fence the CP is working on */
    const uint64_t now=clock && clock->now_us?clock->now_us(clock->cookie):0;
    /* The ring that fence's job ran on; the first ring when the fence is not one of this submit object's. */
    NativeAdrenoRing *const stalled=ringOfFence(next)?ringOfFence(next):ring(0);
    auto log=[&](uint32_t fence,uint32_t event,uint64_t pending,uint32_t before_r,uint32_t before_w) {
        const uint32_t n=native_adreno_stall_log_count;volatile uint64_t *slot=native_adreno_stall_log[n&31];
        const Job *owner=find(fence);
        slot[0]=now;slot[1]=fence;slot[2]=(uint64_t)event|(uint64_t)stall_timeouts<<8;slot[3]=pending;
        slot[4]=(uint64_t)before_r|(uint64_t)before_w<<16|(uint64_t)stalled->readPointer()<<32|(uint64_t)(stalled->writePointer()&0xffff)<<48;
        slot[5]=owner?owner->queue:0;slot[6]=owner?(owner->handles[0]&0xffffffffffffull)|(uint64_t)owner->count<<48:0;slot[7]=n;
        native_adreno_stall_log_count=n+1;
    };
    if(next!=stall_fence) {
        if(stall_timeouts && now) {
            const uint64_t ms=(stall_last_us-stall_began_us)/1000;
            uint32_t bucket=0;while(bucket<7 && ms>=(1ull<<bucket))++bucket;
            native_adreno_fence_pending[bucket]=native_adreno_fence_pending[bucket]+1;
            if(stall_last_us-stall_began_us>=1000)log(stall_fence,0,stall_last_us-stall_began_us,0,0);   /* shorter ends are ordinary jobs */
        }
        stall_began_us=now;stall_snapshots=0;
        /* The CP moved on: what the stall that just ended took to clear. [9] first-stage recoveries, [10] second, [11] third, [12] timeouts of the longest. */
        if(stall_stage && stall_timeouts) {
            native_adreno_unstick[8+stall_stage]=native_adreno_unstick[8+stall_stage]+1;
            if(stall_timeouts>native_adreno_unstick[12])native_adreno_unstick[12]=stall_timeouts;
        }
        stall_fence=next;stall_timeouts=0;stall_stage=0;
        /* Where the CP was at the fence's first timed-out wait, to tell at the first stage whether it moved since. */
        if(stalled->progressState(stall_begin_cp_))for(unsigned i=0;i<6;++i)stall_begin_cp_[i]=~0u;
        if(stalled->bvProgressState(stall_begin_bv_))for(unsigned i=0;i<5;++i)stall_begin_bv_[i]=~0u;
    }
    stall_last_us=now;
    const uint64_t pending=now-stall_began_us;
    const bool kick_due=now && stage_due(stall_stage,0,pending,50000);
    /* Before the first stage acts: where the CP is now and 500 us later. Unchanged since the first wait and over the 500 us, the CP
     * stopped; changed, it is still working through the job (a long job, not a lost write pointer). The snapshot below is taken
     * before the stage too, so its registers are the stall's and not the stage's result. */
    bool working=false;
    if(kick_due) {
        uint32_t at[6]={},later[6]={},bv[5]={},bvLater[5]={};
        if(stalled->progressState(at))for(unsigned k=0;k<6;++k)at[k]=~0u;
        if(stalled->bvProgressState(bv))for(unsigned k=0;k<5;++k)bv[k]=~0u;
        IODelay(500);
        if(stalled->progressState(later))for(unsigned k=0;k<6;++k)later[k]=~0u;
        if(stalled->bvProgressState(bvLater))for(unsigned k=0;k<5;++k)bvLater[k]=~0u;
        uint32_t moved=0;
        for(unsigned k=0;k<6;++k) {
            if(at[k]!=stall_begin_cp_[k])moved|=1;
            if(later[k]!=at[k])moved|=2;
            native_adreno_stall_kick[2+k]=stall_begin_cp_[k];native_adreno_stall_kick[8+k]=at[k];native_adreno_stall_kick[14+k]=later[k];
        }
        /* The BV thread: with concurrent binning BR stands at a wait for BV (CP_BV_BR_COUNT_OPS, a BV timestamp) while the visibility
         * pass runs, so BR's words alone would call a working GPU stopped and the stages below would act on it. */
        for(unsigned k=0;k<5;++k) {
            if(bv[k]!=stall_begin_bv_[k])moved|=4;
            if(bvLater[k]!=bv[k])moved|=8;
        }
        const Job *const owner=find(next);
        native_adreno_stall_kick[20]=moved;native_adreno_stall_kick[21]=0;
        native_adreno_stall_kick[22]=owner?(uint32_t)owner->owner:0;
        native_adreno_stall_kick[23]=owner?(uint32_t)(owner->word_count/4)|(uint32_t)owner->ring<<16|(uint32_t)uint8_t(owner->priority+1)<<24:0;
        native_adreno_stall_kick[24]=owner?owner->ib_bytes:0;
        native_adreno_stall_kick[1]=pending>UINT32_MAX?UINT32_MAX:(uint32_t)pending;
        native_adreno_stall_kick[0]=stall_fence;
        native_adreno_stall_kick[25]=native_adreno_stall_kick[25]+1;
        /* The CP moved: a long job, not a stop (every kick of four runs found it moving, tiled passes of 100 to 160 ms). Nothing is
         * done to a working GPU: the stages below count their time from this sample, so they act only after that long without
         * progress. */
        if(moved) {
            working=true;stall_began_us=now;
            for(unsigned k=0;k<6;++k)stall_begin_cp_[k]=later[k];
            for(unsigned k=0;k<5;++k)stall_begin_bv_[k]=bvLater[k];
        }
    }
    ++stall_timeouts;
    if(now && snapshot_due(&stall_snapshots,pending))snapshot(next,waited,now,pending,stalled);
    /* A fence that stops while the CP sits idle with work in the ring (int-317 hung with RBBM idle, RPTR short of WPTR, both threads at the same
     * cache clean) is nearly always a write pointer the CP never took: giving it again after a few waits ends it in a couple of milliseconds
     * (i343: 206 of 213 stalls ended at the second stage, 60 to 85 ms each, most of it the 100 waits before the write). After 10 waits now:
     * i469 stalled 143 times in about 200 s, each a visible hitch. The same value written again changes nothing when the CP is busy. */
    /* After 10 waits the translations are dropped and the write pointer is given again. i494/i495 measured what ends these: a job lasts about
     * 5 ms against 1 ms waits, so most "stalls" are ordinary jobs still running; the write pointer is never dropped (fenced writes saw no
     * drop) and invalidating at map time changed nothing. i553: the handler ran on 6712 of 6911 jobs. It now waits for 50 ms without
     * progress, measured in time (a timed-out wait is one poll, 100 us or less), and so does the snapshot below. */
    if(kick_due && !working) {
        native_adreno_unstick[0]=native_adreno_unstick[0]+1;native_adreno_unstick[1]=stall_fence;stall_stage=1;
        const uint32_t r0=stalled->readPointer(),w0=stalled->writePointer()&0xffff;
        (void)vm_->invalidateTlb();(void)stalled->kick();
        stall_kick_us=now;
        log(stall_fence,1,pending,r0&0xffff,w0);
    }
    /* Still stopped well after that: the way a6xx drains the bus before a reset, which lets a write that was never acknowledged end. */
    if(now && stage_due(stall_stage,1,pending,200000)) {
        uint32_t ack[2]={};
        native_adreno_unstick[4]=native_adreno_unstick[4]+1;native_adreno_unstick[7]=stall_fence;stall_stage=3;
        const uint32_t r0=stalled->readPointer(),w0=stalled->writePointer()&0xffff;
        (void)stalled->drainBus(ack);
        native_adreno_unstick[5]=ack[0];native_adreno_unstick[6]=ack[1];
        log(stall_fence,3,pending,r0&0xffff,w0);
    }
}
IOReturn NativeAdrenoSubmit::peekOldest(uint64_t iova,uint32_t *out,size_t count) const
{
    if(!out || !count)return kIOReturnBadArgument;
    const Job *job=nullptr;
    for(const auto &other:jobs_)if(other.active && (!job || (int32_t)(other.fence-job->fence)<0))job=&other;
    if(!job)return kIOReturnNotReady;
    if(iova)return (job->vm?job->vm:vm_)->peekWordsUncached(iova,out,count);
    for(size_t i=0;i<count;++i)
        out[i]=i==0?(uint32_t)job->owner:i==1?job->fence:i==2?(uint32_t)job->word_count:i-3<job->word_count?job->words[i-3]:0;
    return kIOReturnSuccess;
}
/* The CP snapshot of a stalled fence (native_adreno_stall, _stall_mem, _stall_ring, and a stall log entry). */
void NativeAdrenoSubmit::snapshot(uint32_t next,uint32_t waited,uint64_t now,uint64_t pending,NativeAdrenoRing *stalled)
{
    uint32_t words[NativeAdrenoRingStallWords]={},fault[4]={};
    if(native_adreno_stall_hang)return;
    /* A failed register read must not expose the previous hang's CP words. */
    native_adreno_stall[0]=next;native_adreno_stall[1]=stall_timeouts;
    for(unsigned i=0;i<NativeAdrenoRingStallWords;++i)native_adreno_stall[2+i]=0;
    const IOReturn captured=stalled->stallState(words);
    native_adreno_stall_capture_status=uint32_t(captured);
    if(captured)return;
    {
        const uint32_t n=native_adreno_stall_log_count;volatile uint64_t *slot=native_adreno_stall_log[n&31];
        const Job *owner=find(next);
        slot[0]=now;slot[1]=next;slot[2]=4u|(uint64_t)stall_timeouts<<8;slot[3]=pending;
        slot[4]=(uint64_t)(words[8]&0xffff)|(uint64_t)(words[9]&0xffff)<<16|(uint64_t)stalled->readPointer()<<32|(uint64_t)(stalled->writePointer()&0xffff)<<48;
        slot[5]=owner?owner->queue:0;slot[6]=owner?(owner->handles[0]&0xffffffffffffull)|(uint64_t)owner->count<<48:0;slot[7]=n;
        native_adreno_stall_log_count=n+1;
    }
    (void)vm_->faultState(fault);
    for(uint32_t i=0;i<4;++i)native_adreno_stall_mem[i]=fault[i];
    uint64_t ib=0,focus_ib=0;uint32_t size=0,focus_reached=0;
    /* The IBs are the stalled job's: read them through its address space (the kernel's maps none of a client's BOs). */
    const Job *job=find(next);
    const NativeAdrenoVm *space=job && job->vm?job->vm:vm_;
    if(!stalled->ibBefore(words[8],&ib,&size)) {
        focus_ib=ib;focus_reached=words[12]<=size?size-words[12]:0;
        peekIb(space,ib,size,words[12],&native_adreno_stall_mem[4]);
    } else peekFetch(space,(uint64_t)words[11]<<32|words[10],&native_adreno_stall_mem[4]);
    if(!stalled->ibBefore(words[16],&ib,&size))peekIb(space,ib,size,words[18],&native_adreno_stall_mem[4+17]);
    else peekFetch(space,(uint64_t)words[11]<<32|words[17],&native_adreno_stall_mem[4+17]);   /* BV IB1 base: the low word only */
    peekFetch(space,(uint64_t)words[21]<<32|words[20],&native_adreno_stall_mem[4+34]);
    const uint64_t scan_start_us=clock_now_?clock_now_(clock_cookie_):0;
    const uint64_t scan_deadline_us=scan_start_us?scan_start_us+kSnapshotMaxScanUs:0;
    const bool want_fault_scan=(job && job->word_count && fault[0] && !fault[2] && fault[1]);
    uint32_t scan_remaining=kSnapshotMaxScanDwords;
    if(job && job->word_count) {
        const uint32_t ib2_cap=want_fault_scan?kSnapshotIb2ShareDwords:scan_remaining;
        SnapshotScanBudget ib2_budget{ib2_cap,scan_deadline_us,clock_now_,clock_cookie_};
        findIb2(space,job->words,job->word_count,words[13],focus_ib,focus_reached,ib2_budget);
        scan_remaining-=(ib2_cap-ib2_budget.dwords_left);
    }
    for(unsigned i=0;i<32;++i)native_adreno_stall_fault[i]=0;
    if(want_fault_scan && scan_remaining) {
        SnapshotScanBudget fault_budget{scan_remaining,scan_deadline_us,clock_now_,clock_cookie_};
        findFault(space,job->words,job->word_count,fault[1],focus_ib,focus_reached,fault_budget);
    }
    {
        uint64_t brIb=(uint64_t)words[11]<<32|words[10],bvIb=(uint64_t)words[11]<<32|words[17];
        if(!stalled->ibBefore(words[8],&ib,&size))brIb=ib;
        if(!stalled->ibBefore(words[16],&ib,&size))bvIb=ib;
        native_adreno_stall_mem[55]=job?(uint32_t)job->vm_next:0;
        native_adreno_stall_mem[56]=(uint32_t)space->handleAt(brIb);
        native_adreno_stall_mem[57]=(uint32_t)space->handleAt(bvIb);
        native_adreno_stall_mem[58]=(uint32_t)space->handleAt((uint64_t)words[21]<<32|words[20]);
    }
    {
        const Job *const asked=find(waited);
        NativeAdrenoRing *const asked_ring=asked?ring(asked->ring):ringOfFence(waited);
        uint32_t done[2]={},unfinished[2]={};
        for(unsigned i=0;i<ring_count_ && i<2;++i)(void)ring(i)->fenceValue(&done[i]);
        for(const auto &other:jobs_)if(other.active && other.ring<2 && (int32_t)(other.fence-done[other.ring])>0)++unfinished[other.ring];
        native_adreno_stall_ring[1]=waited;
        native_adreno_stall_ring[2]=ring_count_>1 && asked_ring==rings_[1]?1:0;
        native_adreno_stall_ring[3]=preemption()?preempt_.loaded():0;
        native_adreno_stall_ring[4]=preemption() && preempt_.inFlight()?1:0;
        native_adreno_stall_ring[5]=unfinished[0];native_adreno_stall_ring[6]=unfinished[1];
        native_adreno_stall_ring[7]=job?1u|(uint32_t)job->ring<<8|(uint32_t)uint8_t(job->priority+1)<<16:0;
        native_adreno_stall_ring[8]=asked && asked->submit_us && now>asked->submit_us?
            (now-asked->submit_us>UINT32_MAX?UINT32_MAX:(uint32_t)(now-asked->submit_us)):0;
        native_adreno_stall_ring[9]=pending>UINT32_MAX?UINT32_MAX:(uint32_t)pending;
        native_adreno_stall_ring[0]=next;
    }
    for(uint32_t i=0;i<NativeAdrenoRingStallWords;++i)native_adreno_stall[2+i]=words[i];
    native_adreno_stall[1]=stall_timeouts;
    native_adreno_stall[0]=next;
}
/* A wait that pauses is made with the caller's lock held for all of it (a connection's teardown, a CPU table switch, the board's own
 * calls), so nothing else can look at the switch between the two rings meanwhile. It looks itself after every pause: the fence may be
 * of a ring the CP is not running, which gets the CP once the other ring goes idle or its job has aged, and a switch the CP finished
 * has to be completed for the incoming ring to get its write pointer. Without that a low-ring job behind a busy high ring sat out the
 * whole timeout, and after 2 s the hang check took it for a ring the CP cannot reach and restarted the GPU. */
NativeAdrenoRingFence NativeAdrenoSubmit::waitOnRing(NativeAdrenoRing *r,bool held,uint32_t fence,const NativeAdrenoRingClock *clock,
    uint32_t timeout_us,uint32_t *observed)
{
    if(!preemption() || !timeout_us || !clock || !clock->now_us)
        return held?r->wait(fence,clock,timeout_us,observed):r->observeFence(fence,clock,timeout_us,observed);
    const uint64_t start=clock->now_us(clock->cookie);
    for(;;) {
        const NativeAdrenoRingFence state=held?r->wait(fence,clock,0,observed):r->observeFence(fence,clock,0,observed);
        if(state!=NativeAdrenoRingFenceTimeout)return state;
        if(clock->now_us(clock->cookie)-start>=timeout_us)return NativeAdrenoRingFenceTimeout;
        if(clock->idle && clock->idle(clock->cookie))return NativeAdrenoRingFenceTimeout;
        driveSwitch(clock);
    }
}
IOReturn NativeAdrenoSubmit::wait(uint32_t fence,const NativeAdrenoRingClock *clock,
    uint32_t timeout_us)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(hasRetiringFenceAtOrBefore(fence))return kIOReturnBusy;
    Job *job=find(fence);
    if(preemption() && fence && fence_issued_ && (int32_t)(fence-fence_issued_)<=0 && !job)return kIOReturnSuccess;
    driveSwitch(clock);
    uint32_t observed=0;
    native_adreno_fence_wait[0]=native_adreno_fence_wait[0]+1;native_adreno_unstick[13]=timeout_us;
    NativeAdrenoRing *const r=job?ring(job->ring):ringOfFence(fence);
    if(!r)return kIOReturnBadArgument;
    if(!job) {
        native_adreno_fence_wait[6]=native_adreno_fence_wait[6]+1;
        const NativeAdrenoRingFence passed=waitOnRing(r,false,fence,clock,timeout_us,&observed);
        if(passed==NativeAdrenoRingFencePoisoned)return poison();
        if(passed==NativeAdrenoRingFenceArgument) {native_adreno_fence_wait[7]=fence;return kIOReturnBadArgument;}
        if(passed==NativeAdrenoRingFenceTimeout) {
            ++stats_.timeouts;
            native_adreno_fence_wait[1]=native_adreno_fence_wait[1]+1;native_adreno_fence_wait[2]=fence;native_adreno_fence_wait[3]=observed;
            native_adreno_fence_wait[4]=r->lastSubmitted();native_adreno_fence_wait[5]=r->completedFence();
            noteStall(observed,clock,fence);
            return kIOReturnTimeout;
        }
        return kIOReturnSuccess;
    }
    const NativeAdrenoRingFence result=waitOnRing(r,true,fence,clock,timeout_us,&observed);
    if(result==NativeAdrenoRingFencePoisoned)return poison();
    if(result==NativeAdrenoRingFenceArgument) {native_adreno_fence_wait[7]=fence;return kIOReturnBadArgument;}
    if(result==NativeAdrenoRingFenceTimeout) {
        ++stats_.timeouts;
        native_adreno_fence_wait[1]=native_adreno_fence_wait[1]+1;native_adreno_fence_wait[2]=fence;native_adreno_fence_wait[3]=observed;
        native_adreno_fence_wait[4]=r->lastSubmitted();native_adreno_fence_wait[5]=r->completedFence();
        noteStall(observed,clock,fence);
        return kIOReturnTimeout;
    }
    IOReturn status=release(*job);
    if(status)return status;
    ++stats_.completed;
    checkDisplayWatch(false);
    if(preemption() && preempt_.hasOob())driveSwitch(clock);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::waitAll(const NativeAdrenoRingClock *clock,uint32_t timeout_us)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    while(outstanding()) {
        Job *oldest=nullptr;
        for(auto &job:jobs_)if(job.active && (!oldest || job.fence-oldest->fence>0x80000000u))oldest=&job;
        const IOReturn status=wait(oldest->fence,clock,timeout_us);
        if(status)return status;
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::waitRange(uint64_t first,uint64_t count,const NativeAdrenoRingClock *clock,uint32_t timeout_us)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    while(rangeOutstanding(first,count)) {
        Job *oldest=nullptr;
        for(auto &job:jobs_)if(job.active && job.queue-first<count && (!oldest || job.fence-oldest->fence>0x80000000u))oldest=&job;
        const IOReturn status=wait(oldest->fence,clock,timeout_us);
        if(status)return status;
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::retireCompleted(bool skip_acquire_jobs)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    /* Batch consecutive completed fallback (full-VM) or Method 5 scoped-import jobs on the same VM into a single
     * acquire pass while keeping strict per-ring fence order and Method 19/21 manifest jobs on their per-job path. */
    Job *fallback[8];
    uint64_t fallback_vm_next[8];
    size_t fallback_count=0;
    NativeAdrenoVm *fallback_owner=nullptr;
    auto flushFallback=[&]() -> IOReturn {
        if(!fallback_count)return kIOReturnSuccess;
        for(size_t i=0;i<fallback_count;++i)fallback_vm_next[i]=fallback[i]->vm_next;
        if(fallback_owner->acquireImported(fallback_vm_next,fallback_count))return poison();
        for(size_t i=0;i<fallback_count;++i) {
            const IOReturn status=release(*fallback[i],false);
            if(status)return status;
            ++stats_.completed;
        }
        fallback_count=0;
        fallback_owner=nullptr;
        return kIOReturnSuccess;
    };
    Job *scoped_batch[8];
    size_t scoped_batch_count=0;
    NativeAdrenoVm *scoped_owner=nullptr;
    uint64_t *scoped_writes=retire_handles_;
    size_t scoped_write_count=0;
    bool scoped_overflow=false;
    auto flushScoped=[&]() -> IOReturn {
        if(!scoped_batch_count)return kIOReturnSuccess;
        const IOReturn acquired=scoped_overflow
            ?scoped_owner->acquireImported()
            :scoped_owner->acquireImportedScoped(scoped_writes,scoped_write_count);
        if(acquired)return poison();
        for(size_t i=0;i<scoped_batch_count;++i) {
            const IOReturn status=release(*scoped_batch[i],false);
            if(status)return status;
            ++stats_.completed;
        }
        scoped_batch_count=0;
        scoped_owner=nullptr;
        scoped_write_count=0;
        scoped_overflow=false;
        return kIOReturnSuccess;
    };
    /* Strict per-ring fence ordering: never retire a later job ahead of a retiring or deferred earlier job on the same ring. */
    bool ring_blocked[2]={false,false};
    for(const auto &job:jobs_)if(job.active && job.retiring)ring_blocked[job.ring<2?job.ring:0]=true;
    for(;;) {
        Job *oldest=nullptr;
        bool any_poisoned=false;
        for(auto &job:jobs_) {
            if(!job.active || job.retiring)continue;
            bool queued=false;
            for(size_t fi=0;fi<fallback_count;++fi)if(fallback[fi]==&job) {queued=true;break;}
            for(size_t si=0;!queued && si<scoped_batch_count;++si)if(scoped_batch[si]==&job) {queued=true;break;}
            if(queued)continue;
            NativeAdrenoRing *const r=ringOfFence(job.fence);
            const NativeAdrenoRingFence state=r?r->observeFence(job.fence,nullptr,0,nullptr):NativeAdrenoRingFenceArgument;
            if(state==NativeAdrenoRingFencePoisoned) {any_poisoned=true;break;}
            if(state!=NativeAdrenoRingFenceComplete)continue;
            const uint8_t rg=job.ring<2?job.ring:0;
            if(ring_blocked[rg])continue;
            if(!oldest || (int32_t)(job.fence-oldest->fence)<0)oldest=&job;
        }
        if(any_poisoned) {
            (void)flushFallback();
            (void)flushScoped();
            return poison();
        }
        if(!oldest)break;
        Job &job=*oldest;
        const uint8_t rg=job.ring<2?job.ring:0;
        NativeAdrenoVm *vm=job.vm?job.vm:vm_;
        const bool vm_live=(vm==vm_ || !vm->poisoned());
        if(skip_acquire_jobs && vm_live) {
            bool needs_acq=false;
            if(job.scoped_imports && vm->maintainScopedEnabled()) {
                uint64_t tmp_writes[SubmitMaxBuffers];
                size_t tmp_count=0;
                for(size_t i=0;i<job.count;++i)if(job.handle_write_import[i])tmp_writes[tmp_count++]=job.handles[i];
                needs_acq=vm->needsAcquireWorkScoped(tmp_writes,tmp_count);
            } else {
                needs_acq=vm->needsAcquireWork(job.manifest);
            }
            if(needs_acq) {
                ring_blocked[rg]=true;
                continue;
            }
        }
        const bool is_scoped_inline=vm_live && job.scoped_imports && vm->maintainScopedEnabled();
        const bool is_fallback=vm_live && !is_scoped_inline && (!job.manifest.complete || !vm->maintainScopedEnabled());
        if(is_fallback) {
            const IOReturn fs=flushScoped();
            if(fs)return fs;
            if(fallback_count && (vm!=fallback_owner || fallback_count==sizeof(fallback)/sizeof(fallback[0]))) {
                const IOReturn status=flushFallback();
                if(status)return status;
            }
            fallback_owner=vm;
            fallback[fallback_count++]=&job;
        } else if(is_scoped_inline) {
            const IOReturn fl=flushFallback();
            if(fl)return fl;
            if(scoped_batch_count && (vm!=scoped_owner || scoped_batch_count==sizeof(scoped_batch)/sizeof(scoped_batch[0]))) {
                const IOReturn status=flushScoped();
                if(status)return status;
            }
            scoped_owner=vm;
            if(!scoped_overflow) {
                for(size_t i=0;i<job.count;++i) {
                    if(!job.handle_write_import[i])continue;
                    bool known=false;
                    for(size_t k=0;k<scoped_write_count;++k)if(scoped_writes[k]==job.handles[i]){known=true;break;}
                    if(!known) {
                        if(scoped_write_count>=SubmitMaxBuffers){scoped_overflow=true;break;}
                        scoped_writes[scoped_write_count++]=job.handles[i];
                    }
                }
            }
            scoped_batch[scoped_batch_count++]=&job;
        } else {
            const IOReturn fl=flushFallback();
            if(fl)return fl;
            const IOReturn fs=flushScoped();
            if(fs)return fs;
            const IOReturn status=release(job,true);
            if(status)return status;
            ++stats_.completed;
        }
    }
    const IOReturn status=flushFallback();
    if(status)return status;
    const IOReturn sc_status=flushScoped();
    if(sc_status)return sc_status;
    /* A ring that went idle leaves the CP to the other ring's queued work (driveSwitch decides by priority). */
    driveSwitch(nullptr);
    checkDisplayWatch(false);
    return kIOReturnSuccess;
}
void NativeAdrenoSubmit::abortRetireBatch(RetireBatch &batch)
{
    for(size_t i=0;i<batch.acquire_count;++i) {
        const auto &it=batch.acquires[i];
        if(it.vm)it.vm->unpinAcquireItem(it.vm_handle);
    }
    for(size_t i=0;i<batch.job_count;++i)if(batch.jobs[i])batch.jobs[i]->retiring=false;
    batch.job_count=0;batch.acquire_count=0;batch.more=false;
}
IOReturn NativeAdrenoSubmit::beginRetireCompleted(RetireBatch *batch)
{
    if(!batch)return kIOReturnBadArgument;
    *batch={};
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    bool ring_blocked[2]={false,false};
    for(const auto &job:jobs_)if(job.active && job.retiring)ring_blocked[job.ring<2?job.ring:0]=true;
    bool visited_blocked=false;
    for(;;) {
        Job *oldest=nullptr;
        bool any_poisoned=false;
        for(auto &job:jobs_) {
            if(!job.active || job.retiring)continue;
            NativeAdrenoRing *const r=ringOfFence(job.fence);
            const NativeAdrenoRingFence state=r?r->observeFence(job.fence,nullptr,0,nullptr):NativeAdrenoRingFenceArgument;
            if(state==NativeAdrenoRingFencePoisoned) {any_poisoned=true;break;}
            if(state!=NativeAdrenoRingFenceComplete)continue;
            const uint8_t rg=job.ring<2?job.ring:0;
            if(ring_blocked[rg]) {visited_blocked=true;continue;}
            if(!oldest || (int32_t)(job.fence-oldest->fence)<0)oldest=&job;
        }
        if(any_poisoned) {
            abortRetireBatch(*batch);
            return poison();
        }
        if(!oldest)break;
        Job &job=*oldest;
        const uint8_t rg=job.ring<2?job.ring:0;
        NativeAdrenoVm *vm=job.vm?job.vm:vm_;
        if(vm!=vm_ && vm->poisoned()) {
            const IOReturn status=release(job,false);
            if(status) {abortRetireBatch(*batch);return status;}
            ++stats_.completed;
            ++batch->inline_retired;
            continue;
        }
        if(batch->job_count>=RetireBatchMaxJobs) {batch->more=true;break;}
        NativeAdrenoVm::AcquireCollect col=NativeAdrenoVm::AcquireCollect::Error;
        if(job.scoped_imports && vm->maintainScopedEnabled()) {
            size_t write_count=0;
            for(size_t i=0;i<job.count;++i)if(job.handle_write_import[i])retire_handles_[write_count++]=job.handles[i];
            col=vm->collectAcquireScoped(retire_handles_,write_count,batch->acquires,RetireBatchMaxAcquires,&batch->acquire_count);
        } else if(job.manifest.complete && vm->maintainScopedEnabled()) {
            col=vm->collectAcquireScoped(job.manifest,job.is_ws,batch->acquires,RetireBatchMaxAcquires,&batch->acquire_count);
        } else {
            col=vm->collectAcquireFallback(job.vm_next,batch->acquires,RetireBatchMaxAcquires,&batch->acquire_count);
        }
        if(col==NativeAdrenoVm::AcquireCollect::DoneInline) {
            const IOReturn status=release(job,false);
            if(status) {abortRetireBatch(*batch);return status;}
            ++stats_.completed;
            ++batch->inline_retired;
        } else if(col==NativeAdrenoVm::AcquireCollect::Collected) {
            job.retiring=true;
            ring_blocked[rg]=true; /* No later job on this ring may retire ahead of this retiring job */
            batch->jobs[batch->job_count++]=&job;
        } else if(col==NativeAdrenoVm::AcquireCollect::Overflow) {
            if(batch->job_count>0) {batch->more=true;break;}
            /* Single job exceeds batch acquire capacity: retire synchronously inline. */
            const IOReturn status=release(job,true);
            if(status) {abortRetireBatch(*batch);return status;}
            ++stats_.completed;
            ++batch->inline_retired;
        } else {
            abortRetireBatch(*batch);
            return poison();
        }
    }
    if(visited_blocked && batch->job_count>0)batch->more=true;
    driveSwitch(nullptr);
    checkDisplayWatch(false);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::finishRetireCompleted(const RetireBatch &batch)
{
    bool any_err=false;
    /* Always unpin every mapping first, even if an error or poison occurred while unlocked. */
    for(size_t i=0;i<batch.acquire_count;++i) {
        const auto &it=batch.acquires[i];
        if(it.vm && it.vm->finishAcquireItem(it.vm_handle,it.gpu_write_dec,it.status)!=kIOReturnSuccess)
            any_err=true;
    }
    IOReturn result=kIOReturnSuccess;
    for(size_t i=0;i<batch.job_count;++i) {
        Job *job=batch.jobs[i];
        if(!job)continue;
        job->retiring=false;
        if(!any_err && !poisoned_) {
            const IOReturn st=release(*job,false);
            if(st) {any_err=true;result=st;}
            else ++stats_.completed;
        }
    }
    if(any_err && !poisoned_)result=poison();
    else if(poisoned_ && !result)result=kIOReturnNotReady;
    if(!poisoned_) {
        driveSwitch(nullptr);
        checkDisplayWatch(false);
    }
    return result;
}
bool NativeAdrenoSubmit::madeProgress()
{
    if(progress_retries_>=3)return false;
    uint32_t state[6]={},bv[5]={};
    if(ring(0)->progressState(state) || ring(0)->bvProgressState(bv))return false;
    bool progress=false;
    for(unsigned i=0;i<6;++i)if(state[i]!=last_cp_[i])progress=true;
    for(unsigned i=0;i<5;++i)if(bv[i]!=last_bv_[i])progress=true;   /* BR may be waiting for a visibility pass BV still runs */
    for(unsigned i=0;i<6;++i)last_cp_[i]=state[i];
    for(unsigned i=0;i<5;++i)last_bv_[i]=bv[i];
    if(!progress)return false;
    ++progress_retries_;
    return true;
}
IOReturn NativeAdrenoSubmit::hangCheck(bool *hung)
{
    if(!hung)return kIOReturnBadArgument;*hung=false;
    if(!attached_)return kIOReturnNotReady;
    if(poisoned_) {
        /* The restart failed. The GPU may have finished meanwhile, or the board may be able to restart it now: recover() looks again,
         * at growing distances. */
        const uint64_t now=clock_now_?clock_now_(clock_cookie_):0;
        if(!restart_failed_ || !now || now<restart_retry_at_)return kIOReturnNotReady;
        stranded_=restart_stranded_;*hung=true;++stats_.hangs;
        return kIOReturnSuccess;
    }
    /* The newest submission of either ring: each ring's fence numbers rise, so the later of the two is the device's newest. */
    const uint32_t last0=ring(0)->lastSubmitted(),last1=preemption()?ring(1)->lastSubmitted():0;
    const uint32_t last=(int32_t)(last1-last0)>0?last1:last0;
    if(!last)return kIOReturnSuccess;
    /* A job on a ring that the CP cannot reach: switching was given up (dead), or a second-ring job has waited so long that the
     * switch is not coming. The first ring's progress hides this from the check below, so it is judged on its own. */
    if(preemption()) {
        if(preempt_.inFlight() && !preempt_dead_) {
            const uint32_t before_nudges=preempt_nudges_;
            driveSwitch(nullptr);
            if(preempt_nudges_!=before_nudges)return kIOReturnSuccess;
        }
        const uint64_t now=clock_now_?clock_now_(clock_cookie_):0;
        /* A busy high ring starves the low one by design (driveSwitch lets it through after PreemptAgingUs); only a low-ring job that waits
         * with the high ring idle and no switch in flight is a CP that cannot be reached. */
        const bool reachable=!preempt_.inFlight() && !pendingOn(0);
        /* The same holds for a first-ring job once switching is given up with the CP left on the second ring (a switch back that
         * the CP never finished): the job waits for a CP that will not come, and is not to blame for it. */
        for(auto &job:jobs_)if(job.active && !job.retiring && job.ring!=preempt_.loaded() && (job.ring==1 || preempt_dead_)) {
            const bool aged=job.ring==1 && reachable && now && job.submit_us && now-job.submit_us>PreemptStrandedUs;
            if(preempt_dead_ || aged) {
                /* Keep the stranded ring's state before recovery rewrites its pointers. */
                native_adreno_stall_hang=0;
                snapshot(job.fence,fence_issued_,now,0,ring(job.ring));
                markPreemptDead(preempt_dead_?dead_reason_:3);
                stranded_=true;*hung=true;++stats_.hangs;
                native_adreno_stall_hang=(uint32_t)stats_.hangs;
                return kIOReturnSuccess;
            }
        }
    }
    NativeAdrenoRing *const r=ringOfFence(last)?ringOfFence(last):ring(0);
    uint32_t fence=0;
    if(r->observeFence(last,nullptr,0,&fence)==NativeAdrenoRingFencePoisoned)return poison();
    if(fence!=hang_fence_) {hang_fence_=fence;progress_retries_=0;wptr_rekicks_=0;return kIOReturnSuccess;}
    if(fence>=last || madeProgress())return kIOReturnSuccess;
    /* a6xx_fenced_write repeats a write the GMU's fence dropped; the board gives up after a bounded time and leaves it to this check. */
    if((recover_mode_&NativeAdrenoRecoverIdle) && wptr_rekicks_<WptrRekickMax && r->writePointerLost()) {
        ++wptr_rekicks_;
        native_adreno_idle_recover[1]=native_adreno_idle_recover[1]+1;
        if(!r->kick())return kIOReturnSuccess;
    }
    progress_retries_=0;++stats_.hangs;*hung=true;
    /* Where the CP stopped, before the restart clears it. */
    native_adreno_stall_hang=0;
    snapshot(fence+1,last,clock_now_?clock_now_(clock_cookie_):0,0,r);
    native_adreno_stall_hang=(uint32_t)stats_.hangs;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoSubmit::recover(NativeAdrenoRestart restart,void *cookie,const NativeAdrenoRingClock *clock,
    NativeAdrenoRecovery *out,uint32_t fault_status)
{
    if(!out)return kIOReturnBadArgument;*out={};
    if(!attached_)return kIOReturnNotReady;
    if(!restart)return kIOReturnUnsupported;
    /* The newest fence of either ring and what the CP last wrote on the ring the restart left it on (the first ring). */
    const uint32_t last0=ring(0)->lastSubmitted(),last1=preemption()?ring(1)->lastSubmitted():0;
    const uint32_t last=(int32_t)(last1-last0)>0?last1:last0;
    uint32_t fence=0;
    const bool stranded=stranded_ && !fault_status;
    out->fault_status=fault_status;
    stranded_=false;last_stranded_=stranded;
    if(stranded) {
        /* No job is to blame: the second ring's work never got a CP. What each ring finished retires by that ring's own fence, and the
         * replay starts below the oldest job left, whichever ring it sat on. */
        for(auto &job:jobs_)if(job.active) {
            uint32_t done=0;
            NativeAdrenoRing *const r=ringOfFence(job.fence)?ringOfFence(job.fence):ring(0);
            if(!r->fenceValue(&done) && (int32_t)(done-job.fence)>=0) {
                IOReturn status=release(job);if(status) {native_adreno_recover_trace[0]=7;native_adreno_recover_trace[1]=uint32_t(status);return status;}
                ++stats_.completed;
            }
        }
        bool any=false;uint32_t oldest=last;
        for(auto &job:jobs_)if(job.active && (!any || (int32_t)(job.fence-oldest)<0)) {oldest=job.fence;any=true;}
        fence=any?oldest-1:last;
        ++rescues_;
        native_adreno_recover_trace[2]=fence;native_adreno_recover_trace[3]=last;
    } else if(preemption()) {
        /* Two rings: a job is done when its own ring's fence says so (ring 0's fence alone knows nothing of what ring 1 finished, and
         * would name a finished job as the hung one). The oldest job left is the one the CP was running, the others wait behind it. */
        bool any=false;uint32_t oldest=last;
        for(auto &job:jobs_)if(job.active) {
            uint32_t done=0;
            NativeAdrenoRing *const r=ringOfFence(job.fence)?ringOfFence(job.fence):ring(0);
            if(!r->fenceValue(&done) && (int32_t)(done-job.fence)>=0) {
                IOReturn status=release(job);if(status) {native_adreno_recover_trace[0]=8;native_adreno_recover_trace[1]=uint32_t(status);return status;}
                ++stats_.completed;
            } else if(!any || (int32_t)(job.fence-oldest)<0) {oldest=job.fence;any=true;}
        }
        fence=any?oldest-1:last;
        native_adreno_recover_trace[2]=fence;native_adreno_recover_trace[3]=last;
    } else {
        const IOReturn fr=ring(0)->fenceValue(&fence);
        native_adreno_recover_trace[2]=fence;native_adreno_recover_trace[3]=last;
        if(fr || fence>last) {native_adreno_recover_trace[0]=1;native_adreno_recover_trace[1]=uint32_t(fr);return poison();}
        /* What already completed retires as usual. */
        for(auto &job:jobs_)if(job.active && job.fence<=fence) {
            IOReturn status=release(job);if(status)return status;
            ++stats_.completed;
        }
    }
    const uint32_t hung=fence<last?fence+1:fence;
    Job *guilty=(!stranded && fence<last)?find(hung):nullptr;
    out->fence=hung;
    if(guilty) {
        NativeAdrenoVm *vm=guilty->vm?guilty->vm:vm_;
        if(!restart_failed_)vm->noteHang(vm!=vm_);   /* a later look at the same hang does not count it again */
        out->guilty=vm;
    }
    /* A hang inside a second-ring job is blamed on the second ring: it is given up (reason 4), the replay and everything after run on the first. */
    if(guilty && guilty->ring==1)markPreemptDead(4);
    recovery_info_[0]=guilty?uint32_t(guilty->ring):9;recovery_info_[1]=last0;recovery_info_[2]=last1;recovery_info_[3]=preemption()?preempt_.loaded():0;
    const uint32_t completed=stranded?fence:hung;
    out->completed=completed;
    /* The CP finished everything it was given and stands idle on the first ring: nothing needs a reset. Its numbering goes back to where
     * the replay starts, and the jobs that never got a CP follow on this ring. */
    const bool idle=(recover_mode_&NativeAdrenoRecoverIdle) && !fault_status && (!idle_rebased_ || idle_rebase_!=completed) && cpIdleOnFirstRing();
    IOReturn status=idle?ring(0)->rebase(completed):restart(cookie,ring(0),completed);
    out->status=status;
    if(status) {native_adreno_recover_trace[0]=2;native_adreno_recover_trace[1]=uint32_t(status);return restartFailed(stranded,clock);}
    idle_rebased_=idle;idle_rebase_=completed;wptr_rekicks_=0;
    if(idle)native_adreno_idle_recover[0]=native_adreno_idle_recover[0]+1;
    restart_failed_=false;restart_backoff_us_=0;
    __atomic_store_n(&poisoned_,false,__ATOMIC_RELEASE);hang_fence_=hung;progress_retries_=0;
    if(guilty) {status=release(*guilty);if(status) {native_adreno_recover_trace[0]=9;native_adreno_recover_trace[1]=uint32_t(status);return status;}}
    /* The GPU is idle after the restart's CP init: the CPU installs the kernel table, and each replayed job switches to its own. */
    if(table_mode_) {
        if(!write_table_) {native_adreno_recover_trace[0]=3;native_adreno_recover_trace[1]=0;return poison();}
        status=write_table_(table_cookie_,vm_->ttbr0());
        if(status) {native_adreno_recover_trace[0]=3;native_adreno_recover_trace[1]=uint32_t(status);return poison();}
        if(table_mode_==2)ring(0)->tableInstalled(vm_->ttbr0());
        table_vm_=vm_;
    }
    /* The restart's CP init ran on the first ring: it is the one the CP runs and every replayed job goes there, whatever ring it
     * came from (the words are ring-agnostic and their fence numbers are kept, so each waiter still finds its value). */
    if(preemption()) {
        preempt_.restart(0);low_service_us_=low_slice_until_=0;aging_grant_=false;preempt_nudges_=0;
        ring(0)->setCurrent(true);
        (void)ring(1)->restartSecondary(completed);
        ring(1)->setCurrent(false);
        for(unsigned i=0;i<ring_count_;++i) {
            ring(i)->tableInstalled(vm_->ttbr0());
            if(ring(i)->resetExecutedTable(vm_->ttbr0())) {native_adreno_recover_trace[0]=10;native_adreno_recover_trace[1]=i;return poison();}
        }
    }
    uint32_t nop=0;
    if(AdrenoPM4Type7(0x10,0,&nop)!=AdrenoPM4Success) {native_adreno_recover_trace[0]=4;return poison();}   /* CP_NOP */
    for(uint32_t next=completed+1;next && next<=last;++next) {
        Job *job=find(next);
        NativeAdrenoVm *vm=job && job->vm?job->vm:vm_;
        const bool run=job && !vm->unusable() && job->word_count;
        if (table_mode_ == 1 && vm != table_vm_) {
            /* All replay runs on ring 0. The job list still holds fences not yet reissued,
             * so prove the hardware ring idle before writing the client's TTBR0. */
            status = ring(0)->idle(clock, 2000000);
            if (!status) status = write_table_(table_cookie_, vm->ttbr0());
            if (!status) {
                table_vm_ = vm;
                native_adreno_table_switches[1] = native_adreno_table_switches[1] + 1;
            }
        } else {
            status = useVm(vm, clock);
        }
        if(status) {native_adreno_recover_trace[0]=5;native_adreno_recover_trace[1]=uint32_t(status);return poison();}
        ring(0)->useContext(job?job->context:0);
        uint32_t value=0;
        status=preemption()?ring(0)->submitFramed(run?job->words:&nop,run?job->word_count:1,next,&value):
            ring(0)->submitFramed(run?job->words:&nop,run?job->word_count:1,&value);
        if(status || value!=next) {native_adreno_recover_trace[0]=6;native_adreno_recover_trace[1]=status?uint32_t(status):value;return poison();}
        if(job) {
            if(job->replays<255)++job->replays;
            job->replay_us=clock && clock->now_us?clock->now_us(clock->cookie):0;
        }
        if(job && preemption()) {job->ring=0;noteFence(next,0);}
        ++out->replayed;
    }
    ++stats_.restarts;
    __atomic_fetch_add(&recovery_epoch_,1u,__ATOMIC_RELEASE);
    bumpSurfaceGenOverflow();
    checkDisplayWatch(true);
    return kIOReturnSuccess;
}

bool NativeAdrenoSubmit::cpIdleOnFirstRing()
{
    uint32_t hw_wptr=0;
    return preemption() && preempt_.loaded()==0 && ring(0) && !ring(0)->poisoned() &&
        preempt_.parked(&hw_wptr) && hw_wptr==ring(0)->writePointer();
}
/* Submissions stay refused, but the hang check looks again (hangCheck). */
IOReturn NativeAdrenoSubmit::restartFailed(bool stranded,const NativeAdrenoRingClock *clock)
{
    const uint64_t now=clock && clock->now_us?clock->now_us(clock->cookie):0;
    if((recover_mode_&NativeAdrenoRecoverAgain) && now) {
        restart_backoff_us_=restart_backoff_us_?restart_backoff_us_*2:RestartRetryFirstUs;
        if(restart_backoff_us_>RestartRetryMaxUs)restart_backoff_us_=RestartRetryMaxUs;
        restart_retry_at_=now+restart_backoff_us_;restart_failed_=true;restart_stranded_=stranded;
    }
    return poison();
}

void NativeAdrenoSubmit::markPreemptDead(uint32_t reason) {
    (void)preempt_.releaseKeepalive();
    preempt_.releaseOob();
    retry_since_us_=0;
    if(ring(0))ring(0)->dropSeed();
    if(!preempt_dead_) {preempt_dead_=true;dead_reason_=reason;__atomic_fetch_add(&recovery_epoch_,1u,__ATOMIC_RELEASE);bumpSurfaceGenOverflow();checkDisplayWatch(true);}
}

void NativeAdrenoSubmit::resetSurfaceGenTable()
{
    memset(surface_gen_,0,sizeof(surface_gen_));
    surface_gen_overflow_=1;
    surface_gen_lru_=0;
}

void NativeAdrenoSubmit::bumpSurfaceGenOverflow()
{
    if(++surface_gen_overflow_==0)surface_gen_overflow_=1;
}

void NativeAdrenoSubmit::recordSurfaceWrites(const NativeAdrenoWriteTarget *writes,uint8_t count,bool complete)
{
    if(!complete || global_imports_.hasPartialAlias()) {
        bumpSurfaceGenOverflow();
        return;
    }
    for(uint8_t i=0;i<count;++i) {
        const NativeAdrenoWriteTarget &w=writes[i];
        if(!w.first_pa && !w.mid_pa && !w.last_pa)continue;
        uint32_t free_idx=SurfaceGenSlots;
        uint32_t oldest_idx=0;
        uint32_t oldest_lru=UINT32_MAX;
        bool matched=false;
        for(uint32_t s=0;s<SurfaceGenSlots;++s) {
            SurfaceGenEntry &e=surface_gen_[s];
            if(e.gen!=0 && e.first_pa==w.first_pa && e.mid_pa==w.mid_pa && e.last_pa==w.last_pa && e.byte_len==w.byte_len) {
                if(++e.gen==0) {e.gen=1;bumpSurfaceGenOverflow();}
                e.lru=++surface_gen_lru_;
                matched=true;
                break;
            }
            if(e.gen==0) {
                if(free_idx==SurfaceGenSlots)free_idx=s;
            } else if(e.lru<oldest_lru) {
                oldest_lru=e.lru;
                oldest_idx=s;
            }
        }
        if(matched)continue;
        if(free_idx<SurfaceGenSlots) {
            surface_gen_[free_idx]={w.first_pa,w.mid_pa,w.last_pa,w.byte_len,1u,++surface_gen_lru_};
        } else {
            bumpSurfaceGenOverflow();
            surface_gen_[oldest_idx]={w.first_pa,w.mid_pa,w.last_pa,w.byte_len,1u,++surface_gen_lru_};
        }
    }
}

uint64_t NativeAdrenoSubmit::querySurfaceGen(uint64_t first_pa,uint64_t mid_pa,uint64_t last_pa,uint64_t byte_len) const
{
    if(!attached_ || poisoned_ || (!first_pa && !mid_pa && !last_pa))return 0;
    for(uint32_t s=0;s<SurfaceGenSlots;++s) {
        const SurfaceGenEntry &e=surface_gen_[s];
        if(e.gen!=0 && e.first_pa==first_pa && e.mid_pa==mid_pa && e.last_pa==last_pa && e.byte_len==byte_len)
            return ((uint64_t)surface_gen_overflow_<<32)|(uint64_t)e.gen;
    }
    return ((uint64_t)surface_gen_overflow_<<32);
}

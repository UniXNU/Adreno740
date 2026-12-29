/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoRing.h"
#include "AdrenoPM4.h"
#include "NativeAdrenoPreempt.h"
#include <IOKit/IOLib.h>

/* Values are taken from the pinned Linux source, not guessed:
 * drivers/gpu/drm/msm/registers/adreno/a6xx.xml (register offsets), and
 * registers/adreno/adreno_pm4.xml (opcode 0x46 CP_EVENT_WRITE7, event 0x31
 * CACHE_CLEAN, WRITE_SRC bits 20..22, WRITE_DST bit 24, WRITE_ENABLED bit 27,
 * IRQ bit 31). CP_RB_CNTL BUFSZ bits 0..5 and BLKSZ bits 8..13 are the same
 * fields MSM_GPU_RB_CNTL_DEFAULT programs. All are dword register indices. */
enum : uint32_t {
    RingBase = 0x0800,        /* 64-bit CP_RB_BASE */
    RingControl = 0x0802,     /* CP_RB_CNTL */
    RingRptrAddress = 0x0804, /* 64-bit CP_RB_RPTR_ADDR */
    RingRptr = 0x0806,
    RingWptr = 0x0807,
    RingScratch = 0x0885,     /* CP_SCRATCH(2) for A6XX..A7XX */
    RingFenceOpcode = 0x46,   /* CP_EVENT_WRITE7 on A7XX */
    RingFenceEvent = 0x31,    /* CACHE_CLEAN */
    RingFenceEnable = 1u << 27,
    RingFenceIrq = 1u << 31,
    RingBlockBytes = 32,
    /* A7XX framing, as a7xx_submit() in the pinned a6xx_gpu.c emits it: CP_THREAD_CONTROL (0x17; THREAD bits 0..1,
     * BR 1, BV 2, BOTH 3; SYNC_THREADS bit 31), CP_SET_MARKER (0x65; 0x101 IFPC disable, 0x100 enable), CCU_INVALIDATE_DEPTH
     * 0x18 / CCU_INVALIDATE_COLOR 0x19 and CP_WAIT_TIMESTAMP (0x14) from adreno_pm4.xml. User command streams synchronize
     * the BR and BV threads themselves (Turnip waits on BV timestamps), so the IBs must run with both threads enabled. */
    RingThreadControl = 0x17,
    RingThreadBr = 1,
    RingThreadBv = 2,
    RingThreadBoth = 3,
    RingSyncThreads = 1u << 31,
    RingSetMarker = 0x65,
    RingWaitTimestamp = 0x14,
    RingCcuInvalidateDepth = 0x18,
    RingCcuInvalidateColor = 0x19,
    /* What the SQE's CP_SMMU_TABLE_UPDATE handler does before it switches tables (a740_sqe.fw, qrisc-disasm): CACHE_FLUSH7 (0x32)
     * and CACHE_INVALIDATE7 (0x33) with a wait for idle (CP_WAIT_FOR_IDLE 0x26). Linux gets these from that packet on every context
     * switch; this ring never sends it, and event 0x31 is only CACHE_CLEAN on A7XX, so nothing else ever invalidated UCHE. */
    RingCacheFlush7 = 0x32,
    RingCacheInvalidate7 = 0x33,
    RingWaitForIdle = 0x26,
    RingPrologueWords = 13,
    /* a6xx_set_pagetable()'s A7XX context entry: CP_RESET_CONTEXT_STATE (0x1f; CLEAR_ON_CHIP_TS, CLEAR_RESOURCE_TABLE,
     * CLEAR_BV_BR_COUNTER, RESET_GLOBAL_LOCAL_TS = bits 0..3) between thread syncs, LRZ_FLUSH_INVALIDATE (0x26), the
     * RBBM_PERFCTR_SRAM_INIT_CMD (0x050e) write and CACHE_INVALIDATE (0x31), after a CP_WAIT_TIMESTAMP on the last fence, then the
     * CP_WAIT_REG_MEM (0x3c, WRITE_EQ) on RBBM_PERFCTR_SRAM_INIT_STATUS (0x050f) bit 0 that Linux always emits after the SRAM init
     * write. Without that wait the client's first IB started while the SRAM was still clearing; on sheng (int-064..067) the CP then
     * stopped on the IB's first CP_THREAD_CONTROL, while the same IB retired under the Linux driver. */
    RingResetContextState = 0x1f,
    RingResetAll = 0xf,
    RingLrzFlushInvalidate = 0x26,
    RingCacheInvalidate = 0x31,
    RingPerfctrSramInit = 0x050e,
    RingPerfctrSramInitStatus = 0x050f,
    RingWaitRegMem = 0x3c,
    RingWaitWriteEq = 3,
    RingResetWords = 26,
    /* a6xx_set_pagetable()'s table switch inside the context entry, after the SRAM init write: CP_SMMU_TABLE_UPDATE (0x53; TTBR0 low,
     * TTBR0 high with the ASID in bits 16..31, CONTEXTIDR 0, CONTEXTBANK 0: the GPU's bank is 0, as arm-smmu-qcom assigns it so the CP can
     * switch tables), then CP_THREAD_CONTROL SYNC_THREADS|BR so BV cannot run ahead while BR switches. The CACHE_INVALIDATE that follows
     * in the entry is the UCHE flush Linux sends after the switch. */
    RingSmmuTableUpdate = 0x53,
    RingTableWords = 7,
    RingMemWrite = 0x3d,
    RingTableSnapshotWords = 6,
    RingTableSnapshotOffset = 128, /* separate cache line from fence/rptr and the postamble */
    RingPostambleOffset = 64,
    RingPostambleWords = 11,
    RingSetAmble = 0x55,
    RingRegRmw = 0x21,
    RingRegToMem = 0x3e,      /* CP_REG_TO_MEM */
    RingAlwaysOnCounter = 0x0980,   /* CP_ALWAYS_ON_COUNTER, 64 bit */
    RingStampWords = 4,
    RingStampOffset = 512,    /* the timeline slots in the fence page: 64 of 16 bytes */
    RingFenceWords = 7,       /* kernel bring-up submissions: TYPE4 scratch + TYPE7 event */
    RingFramedFenceWords = 31,/* user submissions: scratch, BV timestamp, BR wait, ring timestamp */
    /* CP preemption between rings (a6xx_preempt.c, a6xx_gpu.c a6xx_emit_set_pseudo_reg): CP_SET_PSEUDO_REG (0x56) with the
     * SMMU info (written by the CPU on each switch), the non-secure save address (this ring's preemption record), the
     * non-privileged save address and the counters (both unused: 0). CP_CONTEXT_SWITCH_YIELD (0x6b, four words) ends a
     * submission by yielding the floor so the next ring can be switched in, as a6xx_flush_yield emits it; a zero address in
     * its third word skips the write the CP would make on completion. The SET_PSEUDO_REG payload and the yield's shape are
     * a6xx_gpu.c's: 12 dwords of (pseudo register, address low, address high) triples, then 4 dwords (0, 0, 1, 0). */
    RingSetPseudoReg = 0x56,
    RingPseudoSmmuInfo = 0,
    RingPseudoNonSecureSave = 1,
    RingPseudoNonPrivSave = 3,
    RingPseudoCounter = 4,
    RingPseudoWords = 17, /* pseudo registers plus the KMD postamble address */
    RingContextSwitchYield = 0x6b,
    RingYieldWords = 5,
    RingBvFenceOffset = 12    /* msm_rbmemptrs.bv_fence; +8 is bv_rptr, the BV RPTR shadow hw init programs */
};
static uint32_t ilog2(size_t value)
{
    uint32_t result=0;while(value>1) {value>>=1;++result;}return result;
}
/* The last submissions as the CP will read them: [slot] fence, start index, end index, word count, then up to 112 ring words from the start. The board log
 * prints them, so a fence the GPU never wrote can be compared with the packets that should have written it. */
extern "C" {volatile uint32_t native_adreno_ring_log[4][4+112];volatile uint32_t native_adreno_ring_log_count;}
/* GPU page table switches: [0] by the CP (CP_SMMU_TABLE_UPDATE in a framed prologue), [1] by the CPU while the GPU was idle, [2] process
 * tables made, [3] process tables freed, [4] live process tables, [5] their peak, [6] the last failure (IOReturn), [7] its step. */
extern "C" {volatile uint32_t native_adreno_table_switches[8];}
IOReturn NativeAdrenoRing::poison()
{
    poisoned_=true;return kIOReturnIOError;
}
/* WPTR as a fenced register write: the GMU drops a write to CP_RB_WPTR that arrives while the GPU domain is not ready and flags it in
 * its AHB fence status; the write is then given again, at most 200 times. i491: a fence stalled on almost every submission until the
 * stall handler wrote WPTR again (5361 of 5397). [0] writes, [1] writes that were dropped at least once, [2] repeated writes, [3] writes
 * still dropped after the last try. */
extern "C" {volatile uint32_t native_adreno_wptr_fence[4];}
IOReturn NativeAdrenoRing::writeWptr(uint32_t value)
{
    native_adreno_wptr_fence[0]=native_adreno_wptr_fence[0]+1;
    if(io_.write32(io_.cookie,RingWptr,value))return poison();
    if(!io_.fence_status)return kIOReturnSuccess;
    uint32_t status=0;
    for(unsigned tries=0;;++tries) {
        if(io_.barrier(io_.cookie) || io_.fence_status(io_.fence_cookie,0,&status))return poison();
        if(!(status&1u)) {
            if(tries)native_adreno_wptr_fence[1]=native_adreno_wptr_fence[1]+1;
            return kIOReturnSuccess;
        }
        if(tries==200) {
            native_adreno_wptr_fence[3]=native_adreno_wptr_fence[3]+1;
            (void)io_.fence_status(io_.fence_cookie,1,&status);
            return kIOReturnSuccess;   /* the stall handler gives WPTR again later */
        }
        native_adreno_wptr_fence[2]=native_adreno_wptr_fence[2]+1;
        (void)io_.fence_status(io_.fence_cookie,1,&status);
        if(io_.write32(io_.cookie,RingWptr,value))return poison();
    }
}
IOReturn NativeAdrenoRing::readRptr(uint32_t *value)
{
    uint32_t rptr=0;
    /* A secondary ring has no CP_RB_RPTR of its own: the CP keeps its read pointer in the ring's record, whose rptr shadow the CP
     * writes to msm_rbmemptrs.rptr (the fence page's first word, the address the record names) whenever it switches away. */
    if(secondary_ || preempt_) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
        rptr=fence_[0];
    } else if(io_.read32(io_.cookie,RingRptr,&rptr))return poison();
    if(rptr>=ring_bytes_/4)return poison(); /* unusable read pointer */
    *value=rptr;rptr_shadow_=rptr;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::ibBefore(uint32_t rptr,uint64_t *iova,uint32_t *dwords) const
{
    if(!ring_ || !iova || !dwords)return kIOReturnBadArgument;
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    const uint32_t header=ring_[(rptr-4)&mask];
    if((header>>28)!=7u || ((header>>16)&0x7fu)!=0x3fu || (header&0x3fffu)!=3)return kIOReturnUnsupported;
    *iova=(uint64_t)ring_[(rptr-2)&mask]<<32|ring_[(rptr-3)&mask];
    *dwords=ring_[(rptr-1)&mask]&0xfffffu;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::stallState(uint32_t *out)
{
    static const uint32_t regs[NativeAdrenoRingStallWords]={
        0x0210,0x0211,0x0212,0x0213,0x0201,0x0821,0x0825,0x0824,RingRptr,RingWptr,
        0x0928,0x0929,0x092a,0x092b,0x092c,0x092d,0x0a66,0x0a6d,0x0a70,0x0a74,0x0a71,0x0a72};
    if(!out)return kIOReturnBadArgument;
    for(uint32_t i=0;i<NativeAdrenoRingStallWords;++i)
        if(io_.read32(io_.cookie,regs[i],&out[i]))return poison();
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::kick()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    /* A ring the CP does not run (or while a switch is in flight) gets its write pointer from the switch's arrival, never from a register write here. */
    if(!current_) {restore_wptr_=true;return kIOReturnSuccess;}
    if(io_.barrier(io_.cookie))return poison();
    return writeWptr(next_);
}
IOReturn NativeAdrenoRing::drainBus(uint32_t *ack)
{
    enum : uint32_t {GbifHalt = 0x3c45, GbifHaltAck = 0x3c46, ClientHalt = 1u, ArbHalt = 2u};
    if(!attached_ || poisoned_ || !ack)return kIOReturnNotReady;
    ack[0]=ack[1]=0;
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt))return poison();
    for(unsigned i=0;i<20000 && !(ack[0]&ClientHalt);++i)if(io_.read32(io_.cookie,GbifHaltAck,&ack[0]))return poison();
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt|ArbHalt))return poison();
    for(unsigned i=0;i<20000 && !(ack[1]&ArbHalt);++i)if(io_.read32(io_.cookie,GbifHaltAck,&ack[1]))return poison();
    if(io_.write32(io_.cookie,GbifHalt,0))return poison();
    return kIOReturnSuccess;
}
/* Packs one TYPE7 packet into words; returns the next free index or 0 when the header cannot be built. */
static size_t packet(uint32_t *words,size_t at,uint32_t opcode,const uint32_t *payload,uint32_t count)
{
    if(AdrenoPM4Type7(opcode,count,&words[at])!=AdrenoPM4Success)return 0;
    for(uint32_t i=0;i<count;++i)words[at+1+i]=payload[i];
    return at+1+count;
}
/* CP_REG_TO_MEM of the always-on counter into the timeline slot of this fence (second: the end half). */
static size_t stamp(uint32_t *words,size_t at,uint64_t fence_iova,uint32_t seqno,bool end)
{
    const uint64_t to=fence_iova+RingStampOffset+(uint64_t)(seqno&63)*16+(end?8:0);
    const uint32_t payload[3]={RingAlwaysOnCounter|(2u<<18)|(1u<<30),(uint32_t)to,(uint32_t)(to>>32)};
    return packet(words,at,RingRegToMem,payload,3);
}
/* Thread selection and IFPC disable before the user buffers, as a7xx_submit() does; the first submission after
 * requestContextReset() also carries the context entry a6xx_set_pagetable() emits when a new context first submits.
 * Every prologue ends its BR-only part with the GPU cache flush and invalidate described at RingCacheFlush7. */
/* `number` is the fence this submission ends with: the start stamp goes to that fence's slot, which is not seqno_+1 once the two rings share one numbering. */
IOReturn NativeAdrenoRing::emitPrologue(uint32_t at,bool reset,bool table,uint32_t *end,uint32_t number)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingPrologueWords+RingResetWords+RingTableWords+RingTableSnapshotWords+RingStampWords+RingPseudoWords]={0};
    const uint32_t br=RingSyncThreads|RingThreadBr,syncBoth=RingSyncThreads|RingThreadBoth,both=RingThreadBoth,marker=0x101;
    if(table && !reset)return poison();
    const uint32_t count=RingPrologueWords+(reset?RingResetWords:0)+(table?RingTableWords+(preempt_?RingTableSnapshotWords:0):0)+(stamps_?RingStampWords:0)+(preempt_?RingPseudoWords:0);
    /* Disable IFPC BEFORE context reset / SMMU table switch / WFI (matching Linux a7xx_submit)
     * so GMU cannot collapse GX mid-prologue and desynchronize CP/SMMU state. */
    size_t n=packet(words,0,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&marker,1);
    if(n)n=packet(words,n,RingThreadControl,&br,1);
    if(reset) {
        const uint64_t at4=fence_iova_+4;
        const uint32_t wait[4]={0,(uint32_t)at4,(uint32_t)(at4>>32),seqno_},all=RingResetAll,lrz=RingLrzFlushInvalidate,
            invalidate=RingCacheInvalidate;
        if(n)n=packet(words,n,RingWaitTimestamp,wait,4);
        if(n)n=packet(words,n,RingThreadControl,&syncBoth,1);
        if(n)n=packet(words,n,RingResetContextState,&all,1);
        if(n)n=packet(words,n,RingThreadControl,&syncBoth,1);
        if(n)n=packet(words,n,RingFenceOpcode,&lrz,1);
        if(n)n=packet(words,n,RingThreadControl,&br,1);
        if(n && AdrenoPM4Type4(RingPerfctrSramInit,1,&words[n])==AdrenoPM4Success) {words[n+1]=1;n+=2;} else n=0;
        if(table) {
            const uint32_t update[4]={(uint32_t)table_,(uint32_t)(table_>>32),0,0};
            if(n)n=packet(words,n,RingSmmuTableUpdate,update,4);
            if(n && preempt_) {
                const uint64_t address=fence_iova_+RingTableSnapshotOffset;
                const uint32_t snapshot[5]={(uint32_t)address,(uint32_t)(address>>32),(uint32_t)table_,(uint32_t)(table_>>32),0};
                n=packet(words,n,RingMemWrite,snapshot,5);
            }
            if(n)n=packet(words,n,RingThreadControl,&br,1);
        }
        if(n)n=packet(words,n,RingFenceOpcode,&invalidate,1);
        const uint32_t sram[6]={RingWaitWriteEq,RingPerfctrSramInitStatus,0,1,1,0};
        if(n)n=packet(words,n,RingWaitRegMem,sram,6);
    }
    const uint32_t flush=RingCacheFlush7,invalidate7=RingCacheInvalidate7;
    if(n)n=packet(words,n,RingFenceOpcode,&flush,1);
    if(n)n=packet(words,n,RingFenceOpcode,&invalidate7,1);
    if(n)n=packet(words,n,RingWaitForIdle,nullptr,0);
    if(n && stamps_)n=stamp(words,n,fence_iova_,number,false);
    if(n && preempt_) {
        const uint32_t pseudo[12]={RingPseudoSmmuInfo,0,0,RingPseudoNonSecureSave,(uint32_t)record_iova_,(uint32_t)(record_iova_>>32),
            RingPseudoNonPrivSave,0,0,RingPseudoCounter,0,0};
        if(n)n=packet(words,n,RingSetPseudoReg,pseudo,12);
        const uint64_t address=fence_iova_+RingPostambleOffset;
        const uint32_t amble[3]={(uint32_t)address,(uint32_t)(address>>32),RingPostambleWords|(3u<<20)};
        if(n)n=packet(words,n,RingSetAmble,amble,3);
    }
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n!=count)return poison();
    for(uint32_t i=0;i<count;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+count)&mask;return kIOReturnSuccess;
}
/* Writes the timestamp fence that makes a submission observable. */
IOReturn NativeAdrenoRing::emitFence(uint32_t at,uint32_t seqno,uint32_t *end)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingFenceWords]={0};
    if(AdrenoPM4Type4(RingScratch,1,&words[0])!=AdrenoPM4Success ||
        AdrenoPM4Type7(RingFenceOpcode,4,&words[2])!=AdrenoPM4Success)return poison();
    words[1]=seqno;
    words[3]=RingFenceEvent|RingFenceEnable|RingFenceIrq;
    /* The timestamp goes to +4 (msm_rbmemptrs.fence), where wait() reads it; +0 is the CP's RPTR shadow. */
    const uint64_t at4=fence_iova_+4;
    words[4]=(uint32_t)at4;words[5]=(uint32_t)(at4>>32);words[6]=seqno;
    for(uint32_t i=0;i<RingFenceWords;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+RingFenceWords)&mask;return kIOReturnSuccess;
}
/* The fence of a framed submission: CP_SCRATCH(2), the BV thread's timestamp, a BR wait for it (so BR cannot report the
 * submission while BV still works on it), then the ring timestamp with an interrupt, both threads and IFPC back on. */
IOReturn NativeAdrenoRing::emitFramedFence(uint32_t at,uint32_t seqno,uint32_t *end)
{
    return emitFramedFence(at,seqno,end,preempt_);
}
IOReturn NativeAdrenoRing::emitFramedFence(uint32_t at,uint32_t seqno,uint32_t *end,bool yield)
{
    const uint32_t mask=(uint32_t)(ring_bytes_/4-1);
    uint32_t words[RingFramedFenceWords+RingStampWords+RingYieldWords]={0};
    const uint32_t total=RingFramedFenceWords+(stamps_?RingStampWords:0)+(yield?RingYieldWords:0);
    if(AdrenoPM4Type4(RingScratch,1,&words[0])!=AdrenoPM4Success)return poison();
    words[1]=seqno;
    /* The timestamp goes to +4 (msm_rbmemptrs.fence), where wait() reads it; +0 is the CP's RPTR shadow. */
    const uint64_t at4=fence_iova_+4,bv=fence_iova_+RingBvFenceOffset;
    const uint32_t br=RingThreadBr,bvThread=RingThreadBv,both=RingThreadBoth,depth=RingCcuInvalidateDepth,
        color=RingCcuInvalidateColor,marker=0x100;
    const uint32_t bvWrite[4]={RingFenceEvent|RingFenceEnable,(uint32_t)bv,(uint32_t)(bv>>32),seqno};
    const uint32_t bvWait[4]={0,(uint32_t)bv,(uint32_t)(bv>>32),seqno};
    const uint32_t fence[4]={RingFenceEvent|RingFenceEnable|RingFenceIrq,(uint32_t)at4,(uint32_t)(at4>>32),seqno};
    size_t n=packet(words,2,RingThreadControl,&br,1);
    if(n && stamps_)n=stamp(words,n,fence_iova_,seqno,true);
    if(n)n=packet(words,n,RingFenceOpcode,&depth,1);
    if(n)n=packet(words,n,RingFenceOpcode,&color,1);
    if(n)n=packet(words,n,RingThreadControl,&bvThread,1);
    if(n)n=packet(words,n,RingFenceOpcode,bvWrite,4);
    if(n)n=packet(words,n,RingThreadControl,&br,1);
    if(n)n=packet(words,n,RingWaitTimestamp,bvWait,4);
    if(n)n=packet(words,n,RingFenceOpcode,fence,4);
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&marker,1);
    if(n && yield) {
        const uint32_t floor[4]={0,0,1,0};
        if(n)n=packet(words,n,RingContextSwitchYield,floor,4);
    }
    if(n!=total)return poison();
    for(uint32_t i=0;i<total;++i)ring_[(at+i)&mask]=words[i];
    *end=(at+total)&mask;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::attach(const NativeAdrenoRingIo *io,const NativeAdrenoRingCache *cache,
    void *ring,size_t ring_bytes,uint64_t ring_iova,void *fence,size_t fence_bytes,uint64_t fence_iova)
{
    if(attached_ || poisoned_ || ring_ || fence_)return kIOReturnBusy;
    if(!io || !io->write32 || !io->read32 || !io->barrier || !cache ||
        !cache->publish || !cache->acquire || !ring || !fence ||
        ring_bytes<8192 || ring_bytes>(1u<<20) || (ring_bytes&(ring_bytes-1)) ||
        ((ring_iova|ring_bytes)&(ring_bytes-1)) || (ring_iova&4095) ||
        fence_bytes<64 || (fence_iova&7) || fence_bytes>=(1u<<24))return kIOReturnBadArgument;
    /* No register may be touched before every argument is acceptable. */
    io_=*io;cache_=*cache;ring_=static_cast<volatile uint32_t *>(ring);
    ring_bytes_=ring_bytes;ring_iova_=ring_iova;
    fence_=static_cast<volatile uint32_t *>(fence);fence_bytes_=fence_bytes;fence_iova_=fence_iova;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    control_=(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    IOReturn status=program();
    if(status)return status;
    seqno_=0;completed_=0;submissions_=0;
    attached_=true;return kIOReturnSuccess;
}
/* A second ring of the same GPU: the CP has one ring register set, so this one programs none of it. Its base, read-pointer shadow
 * and control word reach the CP through its preemption record on each switch (a6xx_preempt_trigger writes the record before the
 * control word). The read pointer is the record's to report, so the ring starts at its own index 0. */
IOReturn NativeAdrenoRing::attachSecondary(const NativeAdrenoRingIo *io,const NativeAdrenoRingCache *cache,
    void *ring,size_t ring_bytes,uint64_t ring_iova,void *fence,size_t fence_bytes,uint64_t fence_iova)
{
    if(attached_ || poisoned_ || ring_ || fence_)return kIOReturnBusy;
    if(!io || !io->write32 || !io->read32 || !io->barrier || !cache || !cache->publish || !cache->acquire || !ring || !fence || ring_bytes<8192 || ring_bytes>(1u<<20) || (ring_bytes&(ring_bytes-1)) ||
        ((ring_iova|ring_bytes)&(ring_bytes-1)) || (ring_iova&4095) ||
        fence_bytes<64 || (fence_iova&7) || fence_bytes>=(1u<<24))return kIOReturnBadArgument;
    io_=*io;cache_=*cache;ring_=static_cast<volatile uint32_t *>(ring);
    ring_bytes_=ring_bytes;ring_iova_=ring_iova;
    fence_=static_cast<volatile uint32_t *>(fence);fence_bytes_=fence_bytes;fence_iova_=fence_iova;
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    control_=(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    next_=0;rptr_shadow_=0;seqno_=0;completed_=0;submissions_=0;
    secondary_=true;current_=false;attached_=true;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::setPreempt(uint64_t record,uint64_t smmu_info,uint64_t bv_rptr_addr)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!record || !smmu_info || fence_bytes_<RingTableSnapshotOffset+12)return kIOReturnBadArgument;
    record_iova_=record;smmu_iova_=smmu_info;bv_rptr_iova_=bv_rptr_addr;
    preempt_=true;
    initPreemptPage();
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_))return poison();
    return kIOReturnSuccess;
}
/* The KMD postamble initializes performance-counter SRAM after saving a context.
 * Hardware packet fields: adreno_pm4.xml CP_REG_RMW, CP_WAIT_REG_MEM and CP_SET_AMBLE. */
void NativeAdrenoRing::initPreemptPage()
{
    uint32_t words[RingPostambleWords]={};
    const uint32_t init[3]={RingPerfctrSramInit,0,1};
    const uint32_t wait[6]={RingWaitWriteEq,RingPerfctrSramInitStatus,0,1,1,0};
    size_t n=packet(words,0,RingRegRmw,init,3);
    n=packet(words,n,RingWaitRegMem,wait,6);
    for(size_t i=0;i<n;++i)fence_[RingPostambleOffset/4+i]=words[i];
}
IOReturn NativeAdrenoRing::resetExecutedTable(uint64_t ttbr0)
{
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    if(!ttbr0)return kIOReturnBadArgument;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
    fence_[RingTableSnapshotOffset/4]=(uint32_t)ttbr0;
    fence_[RingTableSnapshotOffset/4+1]=(uint32_t)(ttbr0>>32);
    fence_[RingTableSnapshotOffset/4+2]=0;
    return cache_.publish(cache_.cookie,fence_,fence_bytes_)?poison():kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::executedTable(uint64_t *ttbr0)
{
    if(!ttbr0)return kIOReturnBadArgument;
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return poison();
    *ttbr0=(uint64_t)fence_[RingTableSnapshotOffset/4]|(uint64_t)fence_[RingTableSnapshotOffset/4+1]<<32;
    return *ttbr0?kIOReturnSuccess:kIOReturnNotReady;
}
IOReturn NativeAdrenoRing::writePreemptRecord(uint8_t *record) const
{
    if(!record)return kIOReturnBadArgument;
    if(!NativeAdrenoPreempt::writeRecord(record,ring_iova_,fence_iova_,bv_rptr_iova_,control_,next_))return kIOReturnBadArgument;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::writePreemptWptr(uint8_t *record) const
{
    if(!record)return kIOReturnBadArgument;
    return NativeAdrenoPreempt::setRecordWptr(record,next_)?kIOReturnSuccess:kIOReturnBadArgument;
}
IOReturn NativeAdrenoRing::restoreWptr()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!restore_wptr_)return kIOReturnSuccess;
    if(writeWptr(next_))return kIOReturnIOError;
    restore_wptr_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::nudgePreemptYield(uint32_t hw_wptr)
{
    if(!attached_ || poisoned_ || !preempt_)return kIOReturnNotReady;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    if(hw_wptr>=size_words)return kIOReturnBadArgument;
    if(next_!=hw_wptr) {
        if(io_.barrier(io_.cookie))return poison();
        if(writeWptr(next_))return kIOReturnIOError;
        restore_wptr_=false;
        return kIOReturnSuccess;
    }
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    const uint32_t used=(next_-rptr)&mask;
    /* A bare CP_CONTEXT_SWITCH_YIELD after an idle ring already passed RM6_IB1LIST_END (0x100) is consumed
     * without clearing STOP=1 on A740 SQE. Re-bracket with PSEUDO_REG + POSTAMBLE + THREAD_CONTROL(BOTH)
     * + MARKER(DIRECT_RENDER, 0x101, 0x100) + YIELD (32 words), matching upstream Linux a6xx_gpu.c:630-635
     * (CP_SET_MARKER(0x100) strictly BEFORE CP_CONTEXT_SWITCH_YIELD; GMU_OOB_GPU_SET keeps GX awake). */
    constexpr uint32_t RingNudgeWords=2u+13u+4u+2u+2u+2u+2u+5u;
    if(RingNudgeWords+8>size_words-used)return kIOReturnNoResources;
    uint32_t words[RingNudgeWords]={0};
    const uint32_t br=RingSyncThreads|RingThreadBr,both=RingThreadBoth,mDirect=1u,mStart=0x101,mEnd=0x100;
    const uint32_t pseudo[12]={RingPseudoSmmuInfo,0,0,RingPseudoNonSecureSave,(uint32_t)record_iova_,(uint32_t)(record_iova_>>32),
        RingPseudoNonPrivSave,0,0,RingPseudoCounter,0,0};
    const uint64_t ambleAddr=fence_iova_+RingPostambleOffset;
    const uint32_t amble[3]={(uint32_t)ambleAddr,(uint32_t)(ambleAddr>>32),RingPostambleWords|(3u<<20)};
    const uint32_t floor[4]={0,0,1,0};
    size_t n=packet(words,0,RingThreadControl,&br,1);
    if(n)n=packet(words,n,RingSetPseudoReg,pseudo,12);
    if(n)n=packet(words,n,RingSetAmble,amble,3);
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&mDirect,1);
    if(n)n=packet(words,n,RingSetMarker,&mStart,1);
    if(n)n=packet(words,n,RingSetMarker,&mEnd,1);
    if(n)n=packet(words,n,RingContextSwitchYield,floor,4);
    if(n!=RingNudgeWords)return poison();
    for(uint32_t i=0;i<RingNudgeWords;++i)ring_[(next_+i)&mask]=words[i];
    const uint32_t end=(next_+RingNudgeWords)&mask;
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_) || io_.barrier(io_.cookie))return poison();
    if(writeWptr(end))return kIOReturnIOError;
    next_=end;
    restore_wptr_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::restorePreemptState(uint64_t (*now_us)(void *),void *clock_cookie,uint32_t timeout_us)
{
    if(!attached_ || poisoned_ || !preempt_ || !current_)return kIOReturnNotReady;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    const uint64_t start=now_us?now_us(clock_cookie):0;
    /* The words of the last call, still the ring's newest: the write pointer again, then the same wait. */
    if(seed_pending_ && next_==seed_end_) {
        if(io_.barrier(io_.cookie))return poison();
        if(writeWptr(next_))return kIOReturnIOError;
        return awaitSeed(now_us,clock_cookie,start,timeout_us);
    }
    const uint32_t used=(next_-rptr)&mask;
    /* 32 dwords (128 bytes = 4 * RingBlockBytes so the CP RPTR shadow advances cleanly to end):
     * THREAD_CONTROL(BOTH) + SET_MARKER(0x101) + THREAD_CONTROL(SYNC|BR) + SET_PSEUDO_REG + SET_AMBLE +
     * THREAD_CONTROL(BOTH) + SET_MARKER(0x100) + CP_CONTEXT_SWITCH_YIELD (upstream Linux a6xx_gpu.c order). */
    constexpr uint32_t RingRestorePreemptWords=2u+2u+2u+13u+4u+2u+2u+5u;
    if(RingRestorePreemptWords+8>size_words-used)return kIOReturnNoResources;
    uint32_t words[RingRestorePreemptWords]={0};
    const uint32_t br=RingSyncThreads|RingThreadBr,both=RingThreadBoth,mStart=0x101,mEnd=0x100;
    const uint32_t pseudo[12]={RingPseudoSmmuInfo,0,0,RingPseudoNonSecureSave,(uint32_t)record_iova_,(uint32_t)(record_iova_>>32),
        RingPseudoNonPrivSave,0,0,RingPseudoCounter,0,0};
    const uint64_t ambleAddr=fence_iova_+RingPostambleOffset;
    const uint32_t amble[3]={(uint32_t)ambleAddr,(uint32_t)(ambleAddr>>32),RingPostambleWords|(3u<<20)};
    const uint32_t floor[4]={0,0,1,0};
    size_t n=packet(words,0,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&mStart,1);
    if(n)n=packet(words,n,RingThreadControl,&br,1);
    if(n)n=packet(words,n,RingSetPseudoReg,pseudo,12);
    if(n)n=packet(words,n,RingSetAmble,amble,3);
    if(n)n=packet(words,n,RingThreadControl,&both,1);
    if(n)n=packet(words,n,RingSetMarker,&mEnd,1);
    if(n)n=packet(words,n,RingContextSwitchYield,floor,4);
    if(n!=RingRestorePreemptWords)return poison();
    for(uint32_t i=0;i<RingRestorePreemptWords;++i)ring_[(next_+i)&mask]=words[i];
    const uint32_t end=(next_+RingRestorePreemptWords)&mask;
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_) || io_.barrier(io_.cookie))return poison();
    if(writeWptr(end))return kIOReturnIOError;
    next_=end;
    restore_wptr_=false;
    seed_pending_=true;seed_end_=end;
    return awaitSeed(now_us,clock_cookie,start,timeout_us);
}
IOReturn NativeAdrenoRing::awaitSeed(uint64_t (*now_us)(void *),void *clock_cookie,uint64_t start,uint32_t timeout_us)
{
    for(uint32_t polls=0;;++polls) {
        uint32_t rptr=0;const IOReturn status=readRptr(&rptr);
        if(status)return status;
        if(rptr==seed_end_) {seed_pending_=false;return kIOReturnSuccess;}
        if(!secondary_ && io_.read32) {
            /* A read the board refuses while GX comes up is no answer yet. */
            uint32_t hw_rptr=0;
            if(!io_.read32(io_.cookie,RingRptr,&hw_rptr) && hw_rptr==seed_end_) {
                rptr_shadow_=seed_end_;seed_pending_=false;return kIOReturnSuccess;
            }
        }
        if((now_us && now_us(clock_cookie)-start>=timeout_us) || polls>=timeout_us)return kIOReturnTimeout;
        IODelay(1);
    }
}
/* CP_RB_BASE, CP_RB_CNTL, CP_RB_RPTR_ADDR, WPTR 0 and CP_SCRATCH(2), then the read pointer the CP reports. */
IOReturn NativeAdrenoRing::program()
{
    const uint32_t control=control_?control_:(uint32_t)(ilog2(ring_bytes_/8)&0x3f)|(ilog2(RingBlockBytes/8)<<8);
    const uint32_t base_lo=(uint32_t)ring_iova_,base_hi=(uint32_t)(ring_iova_>>32);
    const uint32_t rptr_lo=(uint32_t)fence_iova_,rptr_hi=(uint32_t)(fence_iova_>>32);
    const uint32_t writes[]={RingBase,base_lo,RingBase+1,base_hi,RingControl,control,
        RingRptrAddress,rptr_lo,RingRptrAddress+1,rptr_hi,RingWptr,0,RingScratch,0};
    for(size_t i=0;i<sizeof(writes)/sizeof(writes[0]);i+=2)
        if(io_.write32(io_.cookie,writes[i],writes[i+1]))return poison();
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    next_=rptr;return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::restart(uint32_t completed)
{
    if(!attached_)return kIOReturnNotReady;
    /* Not checked against this ring's own last number: the two rings share one number space, so the hung or completed fence the caller
     * restarts at may be one the other ring issued (untagged-cbea3217c: the hung job 71 sat on ring 1, ring 0 had issued only 70). */
    poisoned_=false;
    /* msm_rbmemptrs: +0 rptr, +4 fence, +8 bv_rptr, +12 bv_fence. */
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    fence_[1]=completed;fence_[RingBvFenceOffset/4]=completed;
    if(preempt_)initPreemptPage();
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_) || cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    IOReturn status=program();
    if(status)return status;
    seqno_=completed;completed_=completed;seed_pending_=false;
    context_=0;reset_pending_=true;table_=0;table_pending_=false;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::rebase(uint32_t completed)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    fence_[1]=completed;fence_[RingBvFenceOffset/4]=completed;
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_))return poison();
    seqno_=completed;completed_=completed;seed_pending_=false;
    context_=0;reset_pending_=true;table_=0;table_pending_=false;
    return kIOReturnSuccess;
}
bool NativeAdrenoRing::writePointerLost()
{
    uint32_t hw=0;
    if(!attached_ || poisoned_ || !current_ || io_.read32(io_.cookie,RingWptr,&hw))return false;
    return (hw&(uint32_t)(ring_bytes_/4-1))!=next_;
}
IOReturn NativeAdrenoRing::restartSecondary(uint32_t completed)
{
    if(!attached_ || !secondary_)return kIOReturnNotReady;
    poisoned_=false;
    for(size_t i=0;i<fence_bytes_/4;++i)fence_[i]=0;
    fence_[1]=completed;fence_[RingBvFenceOffset/4]=completed;
    if(preempt_)initPreemptPage();
    for(size_t i=0;i<ring_bytes_/4;++i)ring_[i]=0;
    if(cache_.publish(cache_.cookie,fence_,fence_bytes_) || cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    next_=0;rptr_shadow_=0;seqno_=completed;completed_=completed;
    restore_wptr_=false;reset_pending_=true;table_pending_=false;
    return kIOReturnSuccess;
}
uint32_t NativeAdrenoRing::timeline(uint32_t fence,uint64_t *start,uint64_t *end)
{
    /* status bits: 1 attached, 2 stamps on, 4 page big enough, 8 page acquired, 16 slot read */
    if(!start || !end)return 0;
    *start=*end=0;
    uint32_t status=(attached_?1u:0u)|(stamps_?2u:0u)|(fence_bytes_>=RingStampOffset+64*16?4u:0u);
    if(status!=7)return status;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return status;
    status|=8;
    const volatile uint32_t *slot=fence_+(RingStampOffset+(fence&63)*16)/4;
    *start=(uint64_t)slot[1]<<32|slot[0];*end=(uint64_t)slot[3]<<32|slot[2];
    return status|16;   /* the raw words: the caller judges them */
}
IOReturn NativeAdrenoRing::fenceValue(uint32_t *value)
{
    if(!value)return kIOReturnBadArgument;*value=0;
    if(!attached_)return kIOReturnNotReady;
    if(cache_.acquire(cache_.cookie,fence_,fence_bytes_))return kIOReturnIOError;
    *value=fence_[1];
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::submitUnfenced(const uint32_t *words,size_t word_count)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!words || !word_count)return kIOReturnBadArgument;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    if(word_count>size_words-8)return kIOReturnNoResources;
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    if(word_count+8>size_words-((next_-rptr)&mask))return kIOReturnNoResources;
    for(size_t i=0;i<word_count;++i)ring_[(next_+i)&mask]=words[i];
    const uint32_t end=(next_+(uint32_t)word_count)&mask;
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_) || io_.barrier(io_.cookie))return poison();
    if(writeWptr(end))return kIOReturnIOError;
    next_=end;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::idle(const NativeAdrenoRingClock *clock,uint32_t timeout_us)
{
    enum : uint32_t {RbbmStatus=0x0210,GpuBusyIgnAhb=1u<<23};
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!clock || !clock->now_us)return kIOReturnBadArgument;
    const uint64_t start=clock->now_us(clock->cookie);
    for(;;) {
        uint32_t rptr=0,status=0;
        IOReturn read=readRptr(&rptr);
        if(read)return read;
        if(rptr==next_) {
            if(io_.read32(io_.cookie,RbbmStatus,&status))return poison();
            if(!(status&GpuBusyIgnAhb))return kIOReturnSuccess;
        }
        if(clock->now_us(clock->cookie)-start>=timeout_us)return kIOReturnTimeout;
        IODelay(10);
    }
}
IOReturn NativeAdrenoRing::progressState(uint32_t out[6])
{
    enum : uint32_t {Ib1Base=0x0928,Ib1Rem=0x092a,Ib2Base=0x092b,Ib2Rem=0x092d,RoqAvailIb1=0x0949,RoqAvailIb2=0x094a};
    if(!out)return kIOReturnBadArgument;
    if(!attached_)return kIOReturnNotReady;
    uint32_t roq1=0,roq2=0;
    if(io_.read32(io_.cookie,Ib1Base,&out[0]) || io_.read32(io_.cookie,Ib1Base+1,&out[1]) ||
        io_.read32(io_.cookie,Ib2Base,&out[2]) || io_.read32(io_.cookie,Ib2Base+1,&out[3]) ||
        io_.read32(io_.cookie,Ib1Rem,&out[4]) || io_.read32(io_.cookie,Ib2Rem,&out[5]) ||
        io_.read32(io_.cookie,RoqAvailIb1,&roq1) || io_.read32(io_.cookie,RoqAvailIb2,&roq2))return kIOReturnIOError;
    out[4]+=roq1>>16;out[5]+=roq2>>16;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::bvProgressState(uint32_t out[5])
{
    /* a6xx.xml (A7XX): CP_BV_RB_RPTR 0x0a66, CP_BV_IB1_BASE 0x0a6d, CP_BV_IB1_REM_SIZE 0x0a70, CP_BV_IB2_BASE 0x0a71,
     * CP_BV_IB2_REM_SIZE 0x0a74, CP_BV_ROQ_AVAIL_IB1 0x0a90, CP_BV_ROQ_AVAIL_IB2 0x0a91. */
    enum : uint32_t {BvRptr=0x0a66,BvIb1Base=0x0a6d,BvIb1Rem=0x0a70,BvIb2Base=0x0a71,BvIb2Rem=0x0a74,BvRoqAvailIb1=0x0a90,BvRoqAvailIb2=0x0a91};
    if(!out)return kIOReturnBadArgument;
    if(!attached_)return kIOReturnNotReady;
    uint32_t roq1=0,roq2=0;
    if(io_.read32(io_.cookie,BvRptr,&out[0]) || io_.read32(io_.cookie,BvIb1Base,&out[1]) || io_.read32(io_.cookie,BvIb2Base,&out[2]) ||
        io_.read32(io_.cookie,BvIb1Rem,&out[3]) || io_.read32(io_.cookie,BvIb2Rem,&out[4]) ||
        io_.read32(io_.cookie,BvRoqAvailIb1,&roq1) || io_.read32(io_.cookie,BvRoqAvailIb2,&roq2))return kIOReturnIOError;
    out[3]+=roq1>>16;out[4]+=roq2>>16;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::busHalt(bool gx_off,unsigned spins)
{
    enum : uint32_t {RbbmGbifHalt=0x0016,RbbmGbifHaltAck=0x0017,GbifHalt=0x3c45,GbifHaltAck=0x3c46,ClientHalt=1u,ArbHalt=2u};
    if(!attached_)return kIOReturnNotReady;
    uint32_t ack=0;unsigned i=0;
    if(gx_off) {
        if(io_.write32(io_.cookie,RbbmGbifHalt,1))return kIOReturnIOError;
        for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,RbbmGbifHaltAck,&ack))return kIOReturnIOError;if(ack&1)break;}
        if(i==spins)return kIOReturnTimeout;
    }
    if(io_.write32(io_.cookie,GbifHalt,ClientHalt))return kIOReturnIOError;
    for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,GbifHaltAck,&ack))return kIOReturnIOError;if((ack&ClientHalt)==ClientHalt)break;}
    if(i==spins)return kIOReturnTimeout;
    if(io_.write32(io_.cookie,GbifHalt,ArbHalt))return kIOReturnIOError;
    for(i=0;i<spins;++i) {if(io_.read32(io_.cookie,GbifHaltAck,&ack))return kIOReturnIOError;if((ack&ArbHalt)==ArbHalt)break;}
    if(i==spins)return kIOReturnTimeout;
    return io_.write32(io_.cookie,GbifHalt,0)?kIOReturnIOError:kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::detach()
{
    if(poisoned_)return kIOReturnBusy;
    if(!attached_)return kIOReturnNotReady;
    if(outstanding())return kIOReturnBusy;
    attached_=false;ring_=nullptr;fence_=nullptr;ring_bytes_=fence_bytes_=0;
    ring_iova_=fence_iova_=0;next_=rptr_shadow_=seqno_=completed_=submissions_=0;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoRing::submit(const uint32_t *words,size_t word_count,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;
    return submitWords(words,word_count,seqno_+1,false,true,fence);
}
IOReturn NativeAdrenoRing::submitFramed(const uint32_t *words,size_t word_count,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;
    return submitWords(words,word_count,seqno_+1,true,current_,fence);
}
IOReturn NativeAdrenoRing::submitFramed(const uint32_t *words,size_t word_count,uint32_t number,uint32_t *issued)
{
    if(!issued)return kIOReturnBadArgument;*issued=0;
    if(!number || (int32_t)(number-seqno_)<=0)return kIOReturnBadArgument;
    return submitWords(words,word_count,number,true,current_,issued);
}
IOReturn NativeAdrenoRing::submitWords(const uint32_t *words,size_t word_count,uint32_t number,bool framed,bool give_wptr,uint32_t *fence)
{
    if(!fence)return kIOReturnBadArgument;*fence=0;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!words || !word_count || word_count>SIZE_MAX/sizeof(uint32_t))return kIOReturnBadArgument;
    const uint32_t size_words=(uint32_t)(ring_bytes_/4),mask=size_words-1;
    const bool reset=framed && reset_pending_,table=reset && table_pending_;
    /* A plain (kernel) submission cannot carry the switch: a pending table waits for the next framed one. */
    const uint32_t extra=framed?RingPrologueWords+(reset?RingResetWords:0)+(table?RingTableWords+(preempt_?RingTableSnapshotWords:0):0)+RingFramedFenceWords+
        (stamps_?2*RingStampWords:0)+(preempt_?RingPseudoWords+RingYieldWords:0):RingFenceWords;
    if(word_count>size_words-extra-8)return kIOReturnNoResources;
    uint32_t rptr=0;IOReturn status=readRptr(&rptr);
    if(status)return status;
    const uint32_t used=(next_-rptr)&mask;
    if(word_count+extra+8>size_words-used)return kIOReturnNoResources;
    uint32_t at=next_;
    if(framed) {
        status=emitPrologue(at,reset,table,&at,number);
        if(status)return status;
    }
    for(size_t i=0;i<word_count;++i)ring_[(at+i)&mask]=words[i];
    at=(at+(uint32_t)word_count)&mask;
    uint32_t end=0;
    /* Every framed submission of a ring with a preemption record ends with the yield: the second ring's too, or the CP never
     * leaves it (the switch back stays pending with STOP set). */
    status=framed?emitFramedFence(at,number,&end,preempt_):emitFence(at,number,&end);
    if(status)return status;
    /* Whole-ring publication is deliberate: a submission may wrap, and one
     * clean of the owned pool is cheaper than a split range proof. */
    {
        const uint32_t slot=native_adreno_ring_log_count&3;
        const uint32_t total=(end-next_)&mask;
        volatile uint32_t *record=native_adreno_ring_log[slot];
        record[0]=seqno_+1;record[1]=next_;record[2]=end;record[3]=total;
        for(uint32_t i=0;i<112;++i)record[4+i]=i<total?ring_[(next_+i)&mask]:0;
        native_adreno_ring_log_count=native_adreno_ring_log_count+1;
    }
    if(cache_.publish(cache_.cookie,ring_,ring_bytes_))return poison();
    if(io_.barrier(io_.cookie))return poison();
    /* A secondary ring appends its words but leaves CP_RB_WPTR alone: the CP reads them only after it is switched in, and the
     * switch's completion gives the pointer (restoreWptr), as msm's ring->restore_wptr does for a ring that is not current. */
    if(give_wptr) {if(writeWptr(end))return kIOReturnIOError;}
    else restore_wptr_=true;
    next_=end;seqno_=number;*fence=number;++submissions_;
    if(reset)reset_pending_=false;
    if(table) {table_pending_=false;native_adreno_table_switches[0]=native_adreno_table_switches[0]+1;}
    return kIOReturnSuccess;
}
NativeAdrenoRingFence NativeAdrenoRing::observeFence(uint32_t fence,
    const NativeAdrenoRingClock *clock,uint32_t timeout_us,uint32_t *observed)
{
    if(observed)*observed=0;
    if(!attached_ || poisoned_)return NativeAdrenoRingFencePoisoned;
    if(!fence || fence>seqno_)return NativeAdrenoRingFenceArgument;
    uint64_t start=clock && clock->now_us?clock->now_us(clock->cookie):0;
    for(;;) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_)) {poison();return NativeAdrenoRingFencePoisoned;}
        const uint32_t value=fence_[1];
        if(observed)*observed=value;
        if(value>seqno_) {poison();return NativeAdrenoRingFencePoisoned;}
        if(value>=fence)return NativeAdrenoRingFenceComplete;
        if(!clock || !clock->now_us)return NativeAdrenoRingFenceTimeout;
        if(clock->now_us(clock->cookie)-start>=timeout_us)return NativeAdrenoRingFenceTimeout;
        if(clock->idle && clock->idle(clock->cookie))return NativeAdrenoRingFenceTimeout;
    }
}
NativeAdrenoRingFence NativeAdrenoRing::wait(uint32_t fence,const NativeAdrenoRingClock *clock,
    uint32_t timeout_us,uint32_t *observed)
{
    if(observed)*observed=0;
    if(!attached_ || poisoned_)return NativeAdrenoRingFencePoisoned;
    if(!fence || fence>seqno_)return NativeAdrenoRingFenceArgument;
    uint64_t start=clock && clock->now_us?clock->now_us(clock->cookie):0;
    for(;;) {
        if(cache_.acquire(cache_.cookie,fence_,fence_bytes_)) {poison();return NativeAdrenoRingFencePoisoned;}
        const uint32_t value=fence_[1];
        if(observed)*observed=value;
        if(value>=fence) {if(value>seqno_) {poison();return NativeAdrenoRingFencePoisoned;}completed_=value;
            return NativeAdrenoRingFenceComplete;}
        if(!clock || !clock->now_us)return NativeAdrenoRingFenceTimeout;
        if(clock->now_us(clock->cookie)-start>=timeout_us)return NativeAdrenoRingFenceTimeout;
        if(clock->idle && clock->idle(clock->cookie))return NativeAdrenoRingFenceTimeout;
    }
}

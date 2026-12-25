/* SPDX-License-Identifier: MIT */
/* The GPU context's kernel buffers over a software SMMU register peer: the bring-up declares them synchronized, a process address
 * space maps and unmaps all of them without CPU cache maintenance, and the one store the driver makes through its own mapping
 * (the table-switch probe) is cleaned where it is made. gpu-maint-all=1 gives the maintenance at every map and unmap back. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoGpuContext.h"
#include <cstdio>
#include <cstring>
#include <vector>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *state)
{CHECK(state);*state={};return kIOReturnSuccess;}
/* Maintenance through a kernel mapping: every call, with its operation and size. */
struct Call {void *mapping;size_t bytes;unsigned op;};
static std::vector<Call> calls;
IOReturn NativeAdrenoMaintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation op)
{CHECK(mapping && bytes && op<=NativeAdrenoInvalidate);calls.push_back({mapping,bytes,(unsigned)op});return kIOReturnSuccess;}
#define SMMU_BYTES 0x40000
alignas(8) static uint32_t mmio[SMMU_BYTES/4];
struct SmmuOobSpy {
    int depth=0;
    unsigned acquires=0,releases=0,cb0_accesses=0;
    bool enforce=false,fail_acquire=false;
};
static SmmuOobSpy oob_spy;
static bool smmuOobAcquire(void *ck)
{
    auto &s=*static_cast<SmmuOobSpy *>(ck);
    if(s.fail_acquire)return false;
    ++s.depth;++s.acquires;return true;
}
static void smmuOobRelease(void *ck)
{
    auto &s=*static_cast<SmmuOobSpy *>(ck);
    CHECK(s.depth>0);
    --s.depth;++s.releases;
}
static void reset()
{
    std::memset(mmio,0,sizeof(mmio));
    mmio[0]=0x002f0406;mmio[0x20/4]=0x4c017e18;mmio[0x24/4]=0x40000016;mmio[0x28/4]=0x1433;
    for(unsigned i=0;i<24;++i)mmio[(0xc00+4*i)/4]=0x20000;   /* every S2CR FAULT, every SMR invalid */
}
static int read32(void *,size_t at,uint32_t *v){CHECK(at%4==0 && at<=SMMU_BYTES-4);if(oob_spy.enforce){CHECK(oob_spy.depth>0);++oob_spy.cb0_accesses;}*v=mmio[at/4];return 0;}
static int read64(void *,size_t at,uint64_t *v){CHECK(at%8==0 && at<=SMMU_BYTES-8);if(oob_spy.enforce){CHECK(oob_spy.depth>0);++oob_spy.cb0_accesses;}std::memcpy(v,mmio+at/4,8);return 0;}
static int write32(void *,size_t at,uint32_t v)
{
    CHECK(at%4==0 && at<=SMMU_BYTES-4);
    if(oob_spy.enforce){CHECK(oob_spy.depth>0);++oob_spy.cb0_accesses;}
    if((at&0xfff)==0x58 && at>=0x20000) {mmio[at/4]&=~v;return 0;}   /* context FSR is write-one-to-clear */
    mmio[at/4]=v;return 0;
}
static int write64(void *,size_t at,uint64_t v){CHECK(at%8==0 && at<=SMMU_BYTES-8);if(oob_spy.enforce){CHECK(oob_spy.depth>0);++oob_spy.cb0_accesses;}std::memcpy(mmio+at/4,&v,8);return 0;}
static int barrier(void *){return 0;}
/* How many of the calls from `first` on were made on one of the context's buffers, and with which operation. */
static unsigned onBuffers(const NativeAdrenoGpuContext &context,size_t first,unsigned op)
{
    unsigned found=0;
    for(size_t c=first;c<calls.size();++c)for(unsigned i=0;i<GpuBufferCount;++i)
        if(calls[c].mapping==context.buffer(i).mapping() && calls[c].op==op)++found;
    return found;
}
int main()
{
    const ArmSmmu4KIo io{mmio,SMMU_BYTES,read32,read64,write32,write64,barrier};
    const unsigned slots[2]={0,1};const uint16_t sids[2]={0,1};
    native_adreno_maint_all=0;
    reset();
    static NativeAdrenoGpuContext context;
    NativeAdrenoGmuContextReport report;
    CHECK(context.bringUp(&io,0,2,slots,sids,nullptr,&report)==kIOReturnSuccess && context.ready());
    size_t kib=0;
    for(unsigned i=0;i<GpuBufferCount;++i) {CHECK(context.buffer(i).synchronized());kib+=context.buffer(i).bytes()>>10;}
    CHECK(kib==8548);   /* what every submission used to clean and invalidate in each process table */
    CHECK(context.zeroPage().synchronized() && context.zeroPage().bytes()==GpuZeroPageBytes);
    /* Each buffer + 64 KiB RO zero page: the zero fill cleaned, then cleaned and dropped as it is declared; the map into the kernel table adds nothing. */
    CHECK(onBuffers(context,0,NativeAdrenoClean)==GpuBufferCount && onBuffers(context,0,NativeAdrenoCleanInvalidate)==GpuBufferCount &&
        onBuffers(context,0,NativeAdrenoInvalidate)==0);
    CHECK(native_adreno_sync_skips[0]==GpuBufferCount+1);
    CHECK(context.enableSwitching()==kIOReturnSuccess);
    /* A process address space maps every buffer plus the 64 KiB RO zero page at its fixed address and no CPU cache line is touched. */
    NativeAdrenoProcessVm *space=nullptr;
    size_t mark=calls.size();
    CHECK(context.createVm(&space)==kIOReturnSuccess && space && space->vm() && space->vm()->objectCount()==GpuBufferCount+1);
    for(unsigned op=NativeAdrenoClean;op<=NativeAdrenoInvalidate;++op)CHECK(onBuffers(context,mark,op)==0);
    CHECK(native_adreno_sync_skips[0]==2*(GpuBufferCount+1));
    /* A submission's pass over that table: nothing to visit, twelve mappings left alone. */
    const uint64_t left=native_adreno_maint_kind[NativeAdrenoKindDriver][2],visited=native_adreno_maint_walk[1];
    mark=calls.size();
    CHECK(space->vm()->publishMapped()==kIOReturnSuccess && calls.size()==mark);
    CHECK(native_adreno_maint_kind[NativeAdrenoKindDriver][2]==left+GpuBufferCount+1 && native_adreno_maint_walk[1]==visited);
    /* The probe's store goes through the kernel's mapping of the scratch page: that page is cleaned there. */
    uint64_t handle=0,iova=0;size_t bytes=0;
    mark=calls.size();
    CHECK(context.probeBuffer(space,&handle,&iova,&bytes)==kIOReturnSuccess && handle && iova==GpuScratchIova+0xF00 && bytes==4);
    CHECK(calls.size()==mark+1 && calls[mark].mapping==context.buffer(4).mapping() && calls[mark].bytes==GpuPageBytes &&
        calls[mark].op==NativeAdrenoClean);
    CHECK(static_cast<const uint32_t *>(context.buffer(4).mapping())[0xF00/4]!=0);
    /* Its teardown unmaps them without invalidating: ten are writable, the SQE is not. */
    mark=calls.size();
    CHECK(context.destroyVm(space)==kIOReturnSuccess && onBuffers(context,mark,NativeAdrenoInvalidate)==0);
    CHECK(native_adreno_sync_skips[1]==GpuBufferCount-1 && context.liveVms()==0);
    /* The comparison: every map cleans and invalidates what the GPU may write (and cleans the read-only SQE), every unmap
     * invalidates the writable ones. */
    native_adreno_maint_all=1;
    mark=calls.size();
    CHECK(context.createVm(&space)==kIOReturnSuccess);
    CHECK(onBuffers(context,mark,NativeAdrenoCleanInvalidate)==GpuBufferCount-1 && onBuffers(context,mark,NativeAdrenoClean)==1);
    mark=calls.size();
    CHECK(space->vm()->publishMapped()==kIOReturnSuccess && onBuffers(context,mark,NativeAdrenoCleanInvalidate)==GpuBufferCount);
    mark=calls.size();
    CHECK(context.destroyVm(space)==kIOReturnSuccess && onBuffers(context,mark,NativeAdrenoInvalidate)==GpuBufferCount-1);
    native_adreno_maint_all=0;
    /* Optional OOB hooks guard CB0 TTBR0, TLBSYNC, fault registers, createVm, destroyVm, and VM unmap/invalidateTlb. */
    {
        oob_spy=SmmuOobSpy{};
        oob_spy.enforce=true;
        context.setOobHooks(smmuOobAcquire,smmuOobRelease,&oob_spy);

        NativeAdrenoProcessVm *pvm=nullptr;
        CHECK(context.createVm(&pvm)==kIOReturnSuccess && pvm && pvm->vm());
        CHECK(oob_spy.depth==0 && oob_spy.acquires==oob_spy.releases && oob_spy.acquires>0 && oob_spy.cb0_accesses>0);

        const uint64_t want_ttbr0=pvm->vm()->ttbr0();
        uint64_t read_ttbr0=0;
        const unsigned acq0=oob_spy.acquires;
        CHECK(context.writeTtbr0(want_ttbr0)==kIOReturnSuccess);
        CHECK(context.readTtbr0(&read_ttbr0)==kIOReturnSuccess && read_ttbr0==want_ttbr0);
        CHECK(oob_spy.depth==0 && oob_spy.acquires==oob_spy.releases && oob_spy.acquires==acq0+2);

        /* VM map/unmap/invalidateTlb/invalidateAsid/faultState on both kernel VM and process VM run under OOB. */
        NativeAdrenoMemory extra;
        CHECK(extra.allocate(4096,40,true,4096)==kIOReturnSuccess);
        uint64_t h=0;
        CHECK(pvm->vm()->map(&extra,0,GpuClientVaStart,3u,0,2,&h)==kIOReturnSuccess);
        CHECK(pvm->vm()->unmap(h)==kIOReturnSuccess);
        CHECK(pvm->vm()->invalidateAsid()==kIOReturnSuccess);
        CHECK(context.vm()->invalidateTlb()==kIOReturnSuccess);
        uint32_t obs[8]{},kit_st=0,flt[4]{};
        CHECK(context.observeContext(&kit_st,obs)==kIOReturnSuccess);
        CHECK(context.endFault(flt)==kIOReturnSuccess);
        CHECK(pvm->vm()->faultState(flt)==kIOReturnSuccess);
        CHECK(oob_spy.depth==0 && oob_spy.acquires==oob_spy.releases);

        /* Fail-closed: when oobAcquire returns false, ZERO CB0 MMIO accesses occur and kIOReturnIOError is returned! */
        oob_spy.fail_acquire=true;
        const unsigned acc_before=oob_spy.cb0_accesses;
        CHECK(context.writeTtbr0(context.vm()->ttbr0())==kIOReturnIOError);
        CHECK(context.readTtbr0(&read_ttbr0)==kIOReturnIOError);
        CHECK(context.observeContext(&kit_st,obs)==kIOReturnIOError);
        CHECK(context.endFault(flt)==kIOReturnIOError);
        CHECK(context.vm()->invalidateTlb()==kIOReturnIOError);
        CHECK(pvm->vm()->invalidateAsid()==kIOReturnIOError);
        CHECK(pvm->vm()->faultState(flt)==kIOReturnIOError);
        CHECK(context.destroyVm(pvm)==kIOReturnIOError);
        NativeAdrenoProcessVm *pvm2=nullptr;
        CHECK(context.createVm(&pvm2)==kIOReturnIOError && !pvm2);
        CHECK(oob_spy.cb0_accesses==acc_before && oob_spy.depth==0 && oob_spy.acquires==oob_spy.releases);
        oob_spy.fail_acquire=false;

        /* Switch TTBR0 back and destroyVm cleanly under OOB. */
        CHECK(context.writeTtbr0(context.vm()->ttbr0())==kIOReturnSuccess);
        CHECK(context.destroyVm(pvm)==kIOReturnSuccess && context.liveVms()==0);
        CHECK(extra.release()==kIOReturnSuccess);
        CHECK(oob_spy.depth==0 && oob_spy.acquires==oob_spy.releases);

        /* Board C export setter compiles and handles null/non-null cleanly. */
        NativeAdrenoGpuContextSetOobHooks(smmuOobAcquire,smmuOobRelease,&oob_spy);
        NativeAdrenoGpuContextSetOobHooks(nullptr,nullptr,nullptr);
        oob_spy.enforce=false;
        context.setOobHooks(nullptr,nullptr,nullptr);
    }
    std::printf("PASS: GPU context bring-up declares its 11 buffers (8548 KiB) synchronized; a process address space maps, submits over "
        "and unmaps them with no CPU cache maintenance; the probe cleans the page it stored into; gpu-maint-all restores the passes; "
        "optional OOB hooks guard all SMMU CB0 TTBR0/TLBSYNC/fault accesses and fail closed\n");
}
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans,size_t count,bool){return spans && count?kIOReturnSuccess:kIOReturnBadArgument;}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *spans,size_t count,uint32_t *reset)
{return spans && count && reset?kIOReturnSuccess:kIOReturnBadArgument;}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)
{
    if(!physical || !bytes || ((physical|bytes)&4095) || op>NativeAdrenoInvalidate)std::abort();
    ++fixture.physical_calls;fixture.physical_bytes+=bytes;return kIOReturnSuccess;
}

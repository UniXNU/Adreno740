/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoVm.h"
#include "NativeAdrenoVmAlias.h"
extern "C" volatile uint32_t native_adreno_trace_stage;
extern "C" {int (*native_adreno_dram_read32)(uint64_t,uint32_t *);int (*native_adreno_cached_read32)(uint64_t,uint32_t *);
    int (*native_adreno_line_audit)(uint64_t,size_t,uint32_t *,uint32_t *);}
#include <string.h>
#include <IOKit/IOLib.h>
/* 1 once the board proved the GPU's cacheable inner-shareable accesses coherent with the CPU's caches in both directions (the A740's
 * ADRENO_QUIRK_HAS_CACHED_COHERENT behind the dma-coherent GPU SMMU, which Linux maps with IOMMU_CACHE): a mapping with write-back
 * attributes then needs no CPU cache maintenance. 0 keeps every mapping maintained as before. Counters: maintenance passes skipped for
 * coherent mappings at map, unmap, submission and completion. */
extern "C" {volatile uint32_t native_adreno_io_coherent;volatile uint32_t native_adreno_coherent_skips[4];}
static bool coherentMapping(unsigned writeback) {return writeback && native_adreno_io_coherent;}
extern "C" {volatile uint64_t native_adreno_maint_kind[8][3];volatile uint64_t native_adreno_maint_walk[8];
    volatile uint32_t native_adreno_sync_skips[2];volatile uint32_t native_adreno_sync_audit[6];volatile uint32_t native_adreno_maint_all=~0u;volatile uint32_t native_adreno_maint_scoped=~0u;volatile uint32_t native_adreno_impw_seed_skip=~0u;volatile uint64_t native_adreno_obs3_stats[2][26]{};}
extern "C" boolean_t PE_parse_boot_argn(const char *,void *,int);
/* Whether the kernel's cacheable physical aperture covers a page. It does not for memory outside the kernel's DRAM (pool BOs, the
 * firmware framebuffer): no CPU cache line of such a page is the kernel's to compare or maintain, and only the board's uncached
 * reader may read it. */
extern "C" boolean_t pmap_valid_address(uint64_t physical);
/* Memory the kernel manages: its own range and DRAM it adopted outside it. */
static bool kernelDram(uint64_t physical) {return pmap_valid_address(physical)!=0;}
static bool maintainAll()
{
    if(native_adreno_maint_all==~0u) {
        uint32_t all=0;PE_parse_boot_argn("gpu-maint-all",&all,sizeof all);
        native_adreno_maint_all=all?1:0;
    }
    return native_adreno_maint_all!=0;
}
static bool maintainScoped()
{
    if(native_adreno_maint_scoped==~0u) {
        static const char kArg[] __attribute__((section("__DATA_CONST,__const")))="gpu-maint-scoped";
        uint32_t scoped=1;PE_parse_boot_argn(kArg,&scoped,sizeof scoped);
        native_adreno_maint_scoped=scoped?1:0;
    }
    return native_adreno_maint_scoped!=0 && !maintainAll();
}
static uint32_t impwSeedSkipMode()
{
    if(native_adreno_impw_seed_skip==~0u) {
        static const char kArg[] __attribute__((section("__DATA_CONST,__const")))="gpu-impw-seed-skip";
        uint32_t mode=2;PE_parse_boot_argn(kArg,&mode,sizeof mode);
        native_adreno_impw_seed_skip=mode<=2?mode:2;
    }
    return maintainAll()?0u:native_adreno_impw_seed_skip;
}
/* A synchronized driver buffer is left out of the passes while nothing says otherwise: its writers cleaned what they stored
 * (NativeAdrenoMemory::declareSynchronized), so no CPU cache holds a line the GPU has not seen. The audit of the first submissions
 * checks that on the machine and ends the trust for good on a dirty line. */
static bool synchronizedTrusted() {return !maintainAll() && !native_adreno_sync_audit[4];}
static void noteKind(unsigned kind,size_t bytes)
{
    native_adreno_maint_kind[kind][0]=native_adreno_maint_kind[kind][0]+1;
    native_adreno_maint_kind[kind][1]=native_adreno_maint_kind[kind][1]+((bytes+1023)>>10);
}
static unsigned kindOf(const NativeAdrenoMemory *memory,unsigned permissions)
{
    if(memory->imported())
        return memory->ownerUncached()?NativeAdrenoKindImportUncached:
            (permissions&ArmSmmu4KWrite)?NativeAdrenoKindImportWritten:NativeAdrenoKindImportRead;
    if(memory->synchronized())return NativeAdrenoKindDriver;
    if(memory->system())return memory->writeCombined()?NativeAdrenoKindSystemWc:NativeAdrenoKindSystemCached;
    return NativeAdrenoKindKernel;
}
/* Mappings of one cache/shareability/privilege class may share pages; only pages shared across classes refuse. */
static unsigned aliasClass(unsigned permissions,unsigned writeback,unsigned shareability)
{return writeback|(shareability<<1)|((permissions&ArmSmmu4KPrivileged)?8u:0u);}
static bool validBinding(const NativeAdrenoVmRegion &r,unsigned upper)
{
    return r.tables && r.arena && r.state && !r.tables->quarantined() && r.tables->provider() &&
        r.arena->pages==r.tables->provider() && r.arena->upper_region==upper &&
        r.tables->provider()->find(r.tables->provider()->cookie,r.arena->config.table_physical) &&
        r.state->prepared && !r.state->poisoned && !r.state->tables.leaf_pages;
}
ArmSmmu4KLiveRegion NativeAdrenoVm::region(unsigned upper,const ArmSmmu4KRange *ranges,size_t count) const
{
    return {regions_[upper].arena,regions_[upper].state,ranges,count};
}
/* Board hook and per-phase time of the two table transactions, for the log: [0] map, [1] unmap; each row is count, the phases in order, the slowest call
 * and the bytes mapped (int-134: BoMap averaged 135 ms and the desktop crawled). */
extern "C" {uint64_t (*native_adreno_vm_now_us)(void)=nullptr;volatile uint64_t native_adreno_vm_phase_us[2][8];}
/* {count, us, spans} per kind: 0 map of driver memory, 1 import map without the alias pass, 2 import map with it, 3 unmap dropping its
 * pages from the TLB one by one, 4 unmap invalidating the ASID. */
extern "C" {volatile uint64_t native_adreno_vm_kind_us[5][3];}
namespace {
struct PhaseClock {
    uint64_t last=native_adreno_vm_now_us?native_adreno_vm_now_us():0,began=last;
    void lap(unsigned row,unsigned slot) {
        if(!native_adreno_vm_now_us)return;
        const uint64_t now=native_adreno_vm_now_us();native_adreno_vm_phase_us[row][slot]+=now-last;last=now;
    }
    uint64_t elapsed() const {return native_adreno_vm_now_us?native_adreno_vm_now_us()-began:0;}
    void done(unsigned row,uint64_t bytes) {
        if(!native_adreno_vm_now_us)return;
        const uint64_t total=native_adreno_vm_now_us()-began;
        native_adreno_vm_phase_us[row][0]+=1;native_adreno_vm_phase_us[row][7]+=bytes;
        if(total>native_adreno_vm_phase_us[row][6])native_adreno_vm_phase_us[row][6]=total;
    }
};
struct VmOobScope {
    void (*release)(void *)=nullptr;
    void *cookie=nullptr;
    bool ok=true;
    VmOobScope(bool (*acq)(void *),void (*rel)(void *),void *ck,bool active=true)
    {
        if(active && acq && rel) {
            if(acq(ck)) {release=rel;cookie=ck;}
            else ok=false;
        }
    }
    ~VmOobScope() {if(release)release(cookie);}
    VmOobScope(const VmOobScope &)=delete;
    VmOobScope &operator=(const VmOobScope &)=delete;
};
}
/* The SMMU's global fault status set while the routes and the global configuration read as they should: the GPU's own access
 * faulted (a job's bad address), which the hang check ends and clears (NativeAdrenoGpuContext::endFault). It says nothing about
 * this address space's tables, so the operation goes on; taking the address space out of use here failed whichever process
 * mapped or attached next (seven of them in one run, the render server among them). Counted with the status word. */
extern "C" {volatile uint32_t native_adreno_global_fault[4];}
ArmSmmu4KStatus NativeAdrenoVm::notOurFault(ArmSmmu4KStatus status,uint32_t word)
{
    if(status!=ArmSmmu4KFault)return status;
    native_adreno_global_fault[0]=native_adreno_global_fault[0]+1;native_adreno_global_fault[1]=word;
    return ArmSmmu4KSuccess;
}
/* Transient SMMU observe diagnostics for concurrent CP_SMMU_TABLE_UPDATE read races:
 * [0]=recoveries [1]=total_attempts [2]=max_attempts [3]=last_scr0 [4]=last_tcr
 * [5]=last_tcr2 [6]=last_sctlr [7]=last_cbar [8]=last_cba2r [9]=last_mair0
 * [10]=last_streams_verified [11]=last_phase_flags */
extern "C" {volatile uint32_t native_adreno_smmu_observe_diag[12];}
static ArmSmmu4KStatus observeStreamsChecked(const ArmSmmu4KIo *io,const ArmSmmu4KStreamState *s,
    const ArmSmmu4KContextConfig *c,ArmSmmu4KStreamResult *routes,bool all_streams)
{
    auto run=[&]() -> ArmSmmu4KStatus {
        return all_streams?ArmSmmu4KObserveStreams(io,s,c,routes):ArmSmmu4KObserveOwnedStreams(io,s,c,routes);
    };
    ArmSmmu4KStatus status=run();
    if(status!=ArmSmmu4KStateMismatch || !c || !c->ttbr0_switched)return status;
    /* With in-ring per-process TTBR0 switching (CP_SMMU_TABLE_UPDATE), the GPU CP can briefly
     * update CB0 TCR/SCTLR while another CPU thread runs observe*(). Re-observe across a bounded
     * ~200 us window before concluding SMMU state is genuinely corrupted and poisoning the VM. */
    const ArmSmmu4KStreamResult first=*routes;
    unsigned attempts=0;
    for(attempts=1;attempts<=64;++attempts) {
        IODelay(3);
        status=run();
        if(status!=ArmSmmu4KStateMismatch)break;
    }
    native_adreno_smmu_observe_diag[3]=first.scr0;
    native_adreno_smmu_observe_diag[4]=first.context.readback.tcr;
    native_adreno_smmu_observe_diag[5]=first.context.readback.tcr2;
    native_adreno_smmu_observe_diag[6]=first.context.readback.sctlr;
    native_adreno_smmu_observe_diag[7]=first.context.readback.cbar;
    native_adreno_smmu_observe_diag[8]=first.context.readback.cba2r;
    native_adreno_smmu_observe_diag[9]=first.context.readback.mair0;
    native_adreno_smmu_observe_diag[10]=first.streams_verified;
    native_adreno_smmu_observe_diag[11]=(first.context.phase&0xffu)|(all_streams?0x100u:0u)|
        (status==ArmSmmu4KSuccess?0x1000u:0u);
    if(status==ArmSmmu4KSuccess) {
        __atomic_add_fetch(&native_adreno_smmu_observe_diag[0],1u,__ATOMIC_RELAXED);
        __atomic_add_fetch(&native_adreno_smmu_observe_diag[1],attempts,__ATOMIC_RELAXED);
        uint32_t prev_max=__atomic_load_n(&native_adreno_smmu_observe_diag[2],__ATOMIC_RELAXED);
        while(attempts>prev_max && !__atomic_compare_exchange_n(&native_adreno_smmu_observe_diag[2],
            &prev_max,attempts,false,__ATOMIC_RELAXED,__ATOMIC_RELAXED)) {}
    }
    return status;
}
ArmSmmu4KStatus NativeAdrenoVm::observe() const
{
    ArmSmmu4KStreamResult routes;
    ArmSmmu4KStatus status=notOurFault(observeStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);if(status)return status;
    ArmSmmu4KLiveRegion lower=region(0),upper=region(1);ArmSmmu4KLiveResult audit;
    status=ArmSmmu4KLiveAuditContext(context_,lower.arena?&lower:nullptr,upper.arena?&upper:nullptr,&audit);
    if(status)return status;
    return notOurFault(observeStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);
}
/* Global policy, the context image and the owned routes only. The scan of every other slot for a conflicting route read each
 * SMR/S2CR of the SMMU twice per map and unmap (int-152: 0.75 ms a pass, 1.3 s of the 3.2 s of 807 maps); observe(), which
 * observeCheap runs every 64 operations, keeps that scan. */
ArmSmmu4KStatus NativeAdrenoVm::observeStreamsOnly() const
{
    ArmSmmu4KStreamResult routes;
    return observeStreamsChecked(&io_,streams_,context_,&routes,false);
}
/* Every 64th table operation scans the SMMU's routes for a conflict with the owned ones; the ones between read no SMMU register
 * before the table transaction (int-159: a map read the owned routes before and after its transaction, 0.4 ms of its 1.7 ms). The
 * tables are not walked here: attach proved them whole and each transaction proves what it changes (i557u: a whole walk of both
 * regions every 64th operation stalled a map 37 ms). */
ArmSmmu4KStatus NativeAdrenoVm::observeCheap()
{
    if(++since_audit_>=64) {
        since_audit_=0;
        ArmSmmu4KStreamResult routes;
        return notOurFault(observeStreamsChecked(&io_,streams_,context_,&routes,true),routes.global_fault);
    }
    return ArmSmmu4KSuccess;
}
/* Address spaces taken out of use (failAt): how many, then the last one's status, source line and whether it was a process's. */
extern "C" {volatile uint32_t native_adreno_vm_fail[4];}
IOReturn NativeAdrenoVm::failAt(ArmSmmu4KStatus status,unsigned line)
{
    native_adreno_vm_fail[0]=native_adreno_vm_fail[0]+1;native_adreno_vm_fail[1]=uint32_t(status);native_adreno_vm_fail[2]=line;
    native_adreno_vm_fail[3]=regions_[0].state && regions_[0].state->detached?1u:0u;
    poisoned_=true;result_.operation=status;result_.complete=false;
    for(size_t i=0;mappings_ && i<high_;++i)if(mappings_[i].memory)mappings_[i].memory->quarantine();
    for(auto &r:regions_)if(r.arena) {r.tables->quarantine();r.state->poisoned=1;}
    if(fault_streams_) {
        VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
        if(oob.ok) {
            ArmSmmu4KStreamResult routes;
            result_.quarantine=ArmSmmu4KFaultStreams(&io_,streams_,&routes);
        } else {
            result_.quarantine=ArmSmmu4KIoError;
        }
    }
    return kIOReturnIOError;
}
#define fail(status) failAt((status),__LINE__)
IOReturn NativeAdrenoVm::attach(const ArmSmmu4KIo *io,ArmSmmu4KContextConfig *context,
    ArmSmmu4KStreamState *streams,const NativeAdrenoVmRegion *lower,const NativeAdrenoVmRegion *upper,
    size_t capacity,unsigned budget)
{
    if(attached_ || changes_ || poisoned_)return kIOReturnBusy;
    if(!io || !context || !streams || (!lower && !upper) || !capacity ||
        !budget || budget>1048576 || (lower && !validBinding(*lower,0)) || (upper && !validBinding(*upper,1)))
        return kIOReturnBadArgument;
    const size_t first=capacity<1024?capacity:1024;
    changes_=IONewData(ArmSmmu4KRange,first);alias_scratch_=IONewData(uint32_t,first);mappings_=IONewData(Mapping,64);
    order_=IONewData(uint32_t,64);care_=IONewData(uint32_t,64);
    capacity_=first;mapping_capacity_=64;
    if(!changes_ || !alias_scratch_ || !mappings_ || !order_ || !care_ || !index_.allocate()) {freeTables();return kIOReturnNoMemory;}
    for(size_t i=0;i<64;++i)mappings_[i]=Mapping{};
    free_hint_=0;high_=0;memset(class_spans_,0,sizeof(class_spans_));order_count_[0]=order_count_[1]=0;
    care_count_=0;reassert_count_=0;memset(kind_count_,0,sizeof(kind_count_));memset(kind_work_,0,sizeof(kind_work_));
    submit_skips_=complete_skips_=0;mode_=mode();
    io_=*io;context_=context;streams_=streams;budget_=budget;
    if(lower)regions_[0]=*lower;if(upper)regions_[1]=*upper;
    for(unsigned i=0;i<2;++i)if(regions_[i].arena) {
        if(NativeAdrenoBindSmmuVisibility(regions_[i].tables,&visibility_[i])!=kIOReturnSuccess) {
            freeTables();regions_[0]={};regions_[1]={};return kIOReturnBadArgument;
        }
        regions_[i].arena->alias_scratch=alias_scratch_;regions_[i].arena->alias_scratch_entries=capacity_;
    }
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
    if(!oob.ok) {
        for(auto &r:regions_)if(r.arena) {r.arena->alias_scratch=nullptr;r.arena->alias_scratch_entries=0;}
        freeTables();regions_[0]={};regions_[1]={};context_=nullptr;streams_=nullptr;
        return kIOReturnIOError;
    }
    attached_=true;
    ArmSmmu4KStatus status=observe();if(status)return fail(status);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::detach()
{
    if(poisoned_ || objects_ || spanCount())return kIOReturnBusy;
    if(!attached_)return kIOReturnNotReady;
    for(auto &r:regions_)if(r.arena) {r.arena->alias_scratch=nullptr;r.arena->alias_scratch_entries=0;}
    freeTables();
    attached_=false;regions_[0]={};regions_[1]={};context_=nullptr;streams_=nullptr;capacity_=mapping_capacity_=0;
    return kIOReturnSuccess;
}
void NativeAdrenoVm::freeTables()
{
    if(changes_)IODeleteData(changes_,ArmSmmu4KRange,capacity_);
    if(alias_scratch_)IODeleteData(alias_scratch_,uint32_t,capacity_);
    if(mappings_)IODeleteData(mappings_,Mapping,mapping_capacity_);
    if(order_)IODeleteData(order_,uint32_t,mapping_capacity_);
    if(care_)IODeleteData(care_,uint32_t,mapping_capacity_);
    index_.release();
    phys_index_.release();
    if(alias_edges_)IODeleteData(alias_edges_,AliasEdge,alias_edges_capacity_);
    alias_edges_=nullptr;alias_edges_count_=0;alias_edges_capacity_=0;
    imported_count_=0;imported_aliases_owned_=0;alias_degraded_=false;
    changes_=nullptr;alias_scratch_=nullptr;mappings_=nullptr;order_=nullptr;care_=nullptr;capacity_=mapping_capacity_=0;care_count_=0;reassert_count_=0;
}
bool NativeAdrenoVm::growScratch(size_t needed)
{
    if(needed<=capacity_)return true;
    if(needed>UINT32_MAX || needed>SIZE_MAX/2/sizeof(ArmSmmu4KRange))return false;
    size_t size=capacity_*2;if(size<needed)size=needed;
    ArmSmmu4KRange *made=IONewData(ArmSmmu4KRange,size);
    if(!made)return false;
    uint32_t *scratch=IONewData(uint32_t,size);
    if(!scratch) {IODeleteData(made,ArmSmmu4KRange,size);return false;}
    IODeleteData(changes_,ArmSmmu4KRange,capacity_);IODeleteData(alias_scratch_,uint32_t,capacity_);
    changes_=made;alias_scratch_=scratch;capacity_=size;
    for(auto &r:regions_)if(r.arena) {r.arena->alias_scratch=alias_scratch_;r.arena->alias_scratch_entries=capacity_;}
    return true;
}
bool NativeAdrenoVm::growMappings()
{
    if(mapping_capacity_>SIZE_MAX/2/sizeof(Mapping))return false;
    const size_t size=mapping_capacity_*2;
    Mapping *made=IONewData(Mapping,size);
    if(!made)return false;
    uint32_t *order=IONewData(uint32_t,size);
    if(!order) {IODeleteData(made,Mapping,size);return false;}
    uint32_t *care=IONewData(uint32_t,size);
    if(!care) {IODeleteData(made,Mapping,size);IODeleteData(order,uint32_t,size);return false;}
    for(size_t i=0;i<size;++i)made[i]=i<mapping_capacity_?mappings_[i]:Mapping{};
    memcpy(order,order_,sizeof(uint32_t)*(order_count_[0]+order_count_[1]));
    memcpy(care,care_,sizeof(uint32_t)*care_count_);
    IODeleteData(mappings_,Mapping,mapping_capacity_);IODeleteData(order_,uint32_t,mapping_capacity_);
    IODeleteData(care_,uint32_t,mapping_capacity_);
    mappings_=made;order_=order;care_=care;mapping_capacity_=size;
    return true;
}
IOReturn NativeAdrenoVm::invalidateAsid()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    uint64_t offset=0;
    for(const auto &region:regions_)if(region.state && region.state->context_offset)offset=region.state->context_offset;
    if(!offset)return kIOReturnNotReady;
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
    if(!oob.ok)return kIOReturnIOError;
    ArmSmmu4KProgramResult r;
    const ArmSmmu4KStatus status=ArmSmmu4KSyncContextTlb(&io_,offset,context_->asid,0,budget_,&r);
    return status?fail(status):kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::findAddress(unsigned upper,size_t bytes,uint64_t alignment,uint64_t *out) const
{
    if(!out)return kIOReturnBadArgument;*out=0;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(upper>1 || !regions_[upper].arena || !bytes || (bytes&4095) || alignment<4096 ||
        (alignment&(alignment-1)))return kIOReturnBadArgument;
    const ArmSmmu4KLiveArena *a=regions_[upper].arena;
    uint64_t offset=0;
    for(size_t i=orderBegin(upper);;++i) {
        uint64_t rem=(a->iova+offset)&(alignment-1),padding=rem?alignment-rem:0;
        if(padding>a->bytes-offset)return kIOReturnNoResources;offset+=padding;
        if(bytes>a->bytes-offset)return kIOReturnNoResources;
        const Mapping *m=i<orderEnd(upper)?&mappings_[order_[i]]:nullptr;
        if(!m || (m->iova-a->iova>=offset && bytes<=m->iova-a->iova-offset))
            {*out=a->iova+offset;return kIOReturnSuccess;}
        uint64_t end=m->iova-a->iova+m->memory->bytes();
        if(end>offset)offset=end;
    }
}
bool NativeAdrenoVm::occupant(uint64_t iova,uint64_t out[5]) const
{
    for(unsigned upper=0;upper<2;++upper) {
        const ArmSmmu4KLiveArena *a=regions_[upper].arena;
        if(!a || iova<a->iova || iova-a->iova>=a->bytes)continue;
        const size_t i=orderAt(upper,iova);
        if(i>=orderEnd(upper))return false;
        const Mapping &m=mappings_[order_[i]];
        out[0]=m.iova;out[1]=m.memory?m.memory->bytes():0;out[2]=m.handle;out[3]=m.jobs;
        out[4]=(uint64_t)m.kind|(m.memory && m.memory->imported()?0x100u:0u)|(uint64_t)upper<<12;
        return true;
    }
    return false;
}
IOReturn NativeAdrenoVm::preflight(const NativeAdrenoMemory *memory,unsigned upper,uint64_t iova,
    unsigned permissions,unsigned writeback,unsigned shareability,bool exclusive,bool owns_any) const
{
    if(!memory || upper>1 || !regions_[upper].arena || !memory->backed() || memory->quarantined() ||
        !memory->bytes() || !memory->spanCount() || !(permissions&ArmSmmu4KRead) || (permissions&~15u) ||
        writeback>1 || (shareability!=2 && shareability!=3))return kIOReturnBadArgument;
    const ArmSmmu4KLiveArena *a=regions_[upper].arena;
    if((iova&4095) || iova<a->iova || iova-a->iova>=a->bytes || memory->bytes()>a->bytes-(iova-a->iova))
        return kIOReturnBadArgument;
    {
        /* Mappings are sorted by address and disjoint: only the first one not wholly below iova can overlap (native addresses may end at
         * 2^64, so ends are compared as last bytes). */
        const size_t i=orderAt(upper,iova);
        if(i<orderEnd(upper) && mappings_[order_[i]].iova<=iova+(memory->bytes()-1))return kIOReturnBusy;
    }
    if(a->config.output_bits<32 || a->config.output_bits>48)return kIOReturnBadArgument;
    uint64_t offset=0,limit=UINT64_C(1)<<a->config.output_bits;
    uint64_t mem_phys_min=UINT64_MAX,mem_phys_max=0;
    for(size_t j=0;j<memory->spanCount();++j) {
        const auto &span=memory->spans()[j];
        if(span.offset!=offset || !span.physical || !span.bytes || ((span.physical|span.bytes)&4095) ||
            span.bytes>memory->bytes()-offset || span.physical>=limit || span.bytes>limit-span.physical)
            return kIOReturnBadArgument;
        for(const auto &r:regions_)if(r.arena && r.tables->overlaps(span.physical,span.bytes))return kIOReturnBadArgument;
        if(span.physical<mem_phys_min)mem_phys_min=span.physical;
        const uint64_t span_end=span.physical+span.bytes;
        if(span_end>mem_phys_max)mem_phys_max=span_end;
        offset+=span.bytes;
    }
    if(offset!=memory->bytes())return kIOReturnBadArgument;
    /* exclusive (exclusivePages): no mapped range can alias these pages in conflict, so the pass over every other class's ranges is
     * not needed. i568: this pass and the table transaction's walked every one of about 50000 ranges on each map, 0.6 ms of its 0.66. */
    if(exclusive)return kIOReturnSuccess;
    /* Only another cache/shareability/privilege class can conflict. Pages of this driver's own buffers are all in its ownership map:
     * an import none of whose pages is there can only alias another import, which phys_index_ tracks per 4 KiB PFN in O(1). */
    const unsigned mine=aliasClass(permissions,writeback,shareability);
    if(spanCount()==class_spans_[mine&15])return kIOReturnSuccess;
    const bool importsOnly=memory->imported() && !owns_any;
    if(importsOnly && !alias_degraded_) {
        if(!phys_index_.count())return kIOReturnSuccess;
        bool need_fallback=false;
        for(size_t i=0;i<memory->spanCount() && !need_fallback;++i) {
            const auto &span=memory->spans()[i];
            const uint64_t end=span.physical+span.bytes;
            for(uint64_t pa=span.physical;pa<end;pa+=4096) {
                uint32_t owner=NativeAdrenoPhysPageIndex::kSlotUnknown,cnt=0;
                if(!phys_index_.findPage(pa>>12,&owner,&cnt))continue;
                if(cnt==1u && owner!=NativeAdrenoPhysPageIndex::kSlotUnknown && owner<high_) {
                    const Mapping &m=mappings_[owner];
                    if(m.memory && m.mapped_spans) {
                        if(aliasClass(m.permissions,m.writeback,m.shareability)!=mine)return kIOReturnBadArgument;
                        continue;
                    }
                }
                need_fallback=true;
                break;
            }
        }
        if(!need_fallback)return kIOReturnSuccess;
    }
    /* Bounding-box pre-check: skip allocating/sorting the physical index if no other-class candidate overlaps [mem_phys_min, mem_phys_max). */
    bool any_candidate=false;
    for(size_t k=0;k<high_;++k) {
        const Mapping &m=mappings_[k];
        if(!m.memory || !m.mapped_spans || aliasClass(m.permissions,m.writeback,m.shareability)==mine)continue;
        if(importsOnly && !m.memory->imported())continue;
        if(m.phys_min<m.phys_max && (m.phys_max<=mem_phys_min || mem_phys_max<=m.phys_min))continue;
        any_candidate=true;
        break;
    }
    if(!any_candidate)return kIOReturnSuccess;
    if(!alias_scratch_ || memory->spanCount()>capacity_)return kIOReturnNoResources;
    for(size_t i=0;i<memory->spanCount();++i)alias_scratch_[i]=(uint32_t)i;
    NativeAdrenoPhysicalIndex<NativeAdrenoPhysicalSpan> index(memory->spans(),alias_scratch_,memory->spanCount());
    for(size_t k=0;k<high_;++k) {
        const Mapping &m=mappings_[k];
        if(!m.memory || !m.mapped_spans || aliasClass(m.permissions,m.writeback,m.shareability)==mine)continue;
        if(importsOnly && !m.memory->imported())continue;
        if(m.phys_min<m.phys_max && (m.phys_max<=mem_phys_min || mem_phys_max<=m.phys_min))continue;
        for(size_t j=0;j<m.memory->spanCount();++j)
            if(index.overlaps(m.memory->spans()[j].physical,m.memory->spans()[j].bytes))return kIOReturnBadArgument;
    }
    return kIOReturnSuccess;
}
/* Whether no mapped range can alias memory's pages with another cache/shareability/privilege class. A buffer this driver allocated
 * owns its pages until its unmap has completed (the free waits for it). An import (a user range, usually an IOSurface, which any
 * process may import again) can alias only another import or a range of driver memory it covers: it is exclusive when every mapped
 * import has its class and none of its pages lies in a buffer of this driver (owns_any computed once by map()). */
bool NativeAdrenoVm::exclusivePages(const NativeAdrenoMemory *memory,unsigned cls,bool owns_any) const
{
    if(!memory || !memory->imported())return true;   /* preflight refuses a null one */
    size_t imports=0;for(size_t k=0;k<16;++k)imports+=import_spans_[k];
    if(imports!=import_spans_[cls&15])return false;
    return !owns_any;
}
NativeAdrenoVm::Mapping *NativeAdrenoVm::find(uint64_t handle)
{return const_cast<Mapping *>(static_cast<const NativeAdrenoVm *>(this)->find(handle));}
const NativeAdrenoVm::Mapping *NativeAdrenoVm::find(uint64_t handle) const
{
    const uint32_t slot=mappings_?index_.find(handle):UINT32_MAX;
    if(slot>=mapping_capacity_)return nullptr;
    const Mapping *m=&mappings_[slot];
    return m->handle==handle && m->memory?m:nullptr;
}
size_t NativeAdrenoVm::orderAt(unsigned upper,uint64_t iova) const
{
    size_t low=orderBegin(upper),high=orderEnd(upper);
    while(low<high) {
        const size_t mid=low+(high-low)/2;
        const Mapping &m=mappings_[order_[mid]];
        if(m.iova+(m.memory->bytes()-1)<iova)low=mid+1;else high=mid;
    }
    return low;
}
/* A mapping whose spans the table now holds takes its place in its region's order; its spans count for their region and class. */
void NativeAdrenoVm::insert(Mapping *record)
{
    const size_t at=orderAt(record->upper,record->iova),total=order_count_[0]+order_count_[1];
    memmove(order_+at+1,order_+at,(total-at)*sizeof(*order_));
    order_[at]=(uint32_t)(record-mappings_);++order_count_[record->upper];
    class_spans_[aliasClass(record->permissions,record->writeback,record->shareability)&15]+=record->spans;
    if(record->upper)upper_count_+=record->spans;else lower_count_+=record->spans;
}
bool NativeAdrenoVm::erase(Mapping *record)
{
    const size_t at=orderAt(record->upper,record->iova),total=order_count_[0]+order_count_[1];
    if(at>=orderEnd(record->upper) || order_[at]!=(uint32_t)(record-mappings_))return false;
    memmove(order_+at,order_+at+1,(total-at-1)*sizeof(*order_));
    --order_count_[record->upper];
    class_spans_[aliasClass(record->permissions,record->writeback,record->shareability)&15]-=record->spans;
    if(record->upper)upper_count_-=record->spans;else lower_count_-=record->spans;
    return true;
}
IOReturn NativeAdrenoVm::map(NativeAdrenoMemory *memory,unsigned upper,uint64_t iova,
    unsigned permissions,unsigned writeback,unsigned shareability,uint64_t *handle)
{
    if(!handle)return kIOReturnBadArgument;*handle=0;result_={};
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    PhaseClock clock;
    sync();   /* the new mapping is classified in the mode the others are in */
    const unsigned cls=aliasClass(permissions,writeback,shareability)&15;
    /* Room for the new spans' table transaction and their alias index. */
    if(memory && memory->spanCount() && !growScratch(memory->spanCount()))return kIOReturnNoResources;
    const bool owns_any=memory && memory->imported() && memory->backed() && memory->spanCount() &&
        NativeAdrenoMemory::ownsAnyPage(memory->spans(),memory->spanCount());
    const bool exclusive=exclusivePages(memory,cls,owns_any);
    IOReturn checked=preflight(memory,upper,iova,permissions,writeback,shareability,exclusive,owns_any);if(checked)return checked;
    if(next_handle_==UINT64_MAX)return kIOReturnNoResources;
    clock.lap(0,5); /* Previously omitted preflight; map slot 5 was unused. */
    const bool map_touches_smmu=(since_audit_+1u>=64u) ||
        (!regions_[upper].state->detached &&
         (regions_[upper].state->generation==0u || !regions_[upper].state->context_offset));
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_,map_touches_smmu);
    if(!oob.ok)return kIOReturnIOError;
    ArmSmmu4KStatus status=observeCheap();if(status)return fail(status);
    clock.lap(0,1);
    if(!index_.reserve(objects_+1))return kIOReturnNoMemory;   /* the handle's index cell is had before anything changes */
    checked=memory->holdForDevice();if(checked)return checked;
    Mapping *record=nullptr;
    for(;;) {
        for(size_t i=free_hint_;i<mapping_capacity_;++i)if(!mappings_[i].memory) {
            record=&mappings_[i];free_hint_=i+1;if(high_<i+1)high_=i+1;break;
        }
        if(record || !growMappings())break;
    }
    if(!record) {memory->quarantine();return fail(ArmSmmu4KStateMismatch);}
    *record={memory,0,iova,memory->spanCount(),0,permissions,writeback,shareability,0,upper};++objects_;
    if(coherentMapping(writeback))native_adreno_coherent_skips[0]=native_adreno_coherent_skips[0]+1;
    /* A synchronized buffer was cleaned by whoever stored into it: one more table that maps it finds no line to write back. */
    else if(memory->synchronized() && synchronizedTrusted())native_adreno_sync_skips[0]=native_adreno_sync_skips[0]+1;
    else {
        checked=memory->publishForDevice(0,memory->bytes(),permissions&ArmSmmu4KWrite,distrust_write_combined_);
        if(checked)return fail(ArmSmmu4KIoError);
    }
    clock.lap(0,2);
    /* Every span in one table transaction (the scratch was grown to them). */
    const size_t spans=record->spans;
    ArmSmmu4KRange *changes=changes_;
    uint64_t phys_min=UINT64_MAX,phys_max=0;
    for(size_t i=0;i<spans;++i) {
        const auto &span=memory->spans()[i];
        changes[i]={iova+span.offset,span.physical,span.bytes,permissions,writeback,shareability};
        if(span.physical<phys_min)phys_min=span.physical;
        const uint64_t end=span.physical+span.bytes;
        if(end>phys_max)phys_max=end;
    }
    record->phys_min=spans?phys_min:0;
    record->phys_max=phys_max;
    /* preflight cleared the pages of conflicting aliases with every range of both regions (exclusive, or checked against the other
     * classes' ranges there), so the table transaction does not check them against the existing ranges a second time: that pass
     * sorted every other-class range on each import map (i35abaf83: imports not exclusive 1679 maps, 3.56 ms each, 79% of all map
     * time). */
    ArmSmmu4KLiveRegion lower=region(0),high=region(1);ArmSmmu4KLiveResult update;
    status=ArmSmmu4KLiveMapContextBatchExclusive(&io_,streams_->bank,context_,lower.arena?&lower:nullptr,
        high.arena?&high:nullptr,upper,&visibility_[upper],changes,spans,budget_,&update);
    if(status==ArmSmmu4KCapacity) {
        /* No table page could be had: the kit linked only empty tables and wrote no leaf, so the map is undone and the VM stays usable,
         * as a failed io-pgtable map returns -ENOMEM. */
        const size_t slot=size_t(record-mappings_);*record={};--objects_;if(slot<free_hint_)free_hint_=slot;
        if(memory->retireAfterQuiescence()!=kIOReturnSuccess)return fail(ArmSmmu4KStateMismatch);
        result_.operation=status;
        return kIOReturnNoMemory;
    }
    if(status)return fail(status);
    clock.lap(0,3);
    insert(record);record->mapped_spans=spans;result_.completed_spans=spans;
    enlist(record);
    if(memory->imported()) {
        import_spans_[cls]+=spans;
        trackImportedMap(record,(uint32_t)(record-mappings_),owns_any);
    }
    clock.lap(0,4);clock.done(0,memory->bytes());
    {
        const unsigned kind=!memory->imported()?0:exclusive?1:2;
        native_adreno_vm_kind_us[kind][0]=native_adreno_vm_kind_us[kind][0]+1;
        native_adreno_vm_kind_us[kind][1]=native_adreno_vm_kind_us[kind][1]+clock.elapsed();
        native_adreno_vm_kind_us[kind][2]=native_adreno_vm_kind_us[kind][2]+spans;
    }
    record->handle=next_handle_++;*handle=record->handle;index_.insert(record->handle,(uint32_t)(record-mappings_));
    result_.complete=true;return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::unmap(uint64_t handle)
{
    native_adreno_trace_stage=10;
    result_={};if(!attached_ || poisoned_)return kIOReturnNotReady;
    Mapping *record=find(handle);if(!record)return kIOReturnBadArgument;
    if(record->jobs || record->maint_pins)return kIOReturnBusy;
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
    if(!oob.ok)return kIOReturnIOError;
    PhaseClock clock;
    ArmSmmu4KStatus status=observeCheap();
    native_adreno_trace_stage=11;
    if(status)return fail(status);
    clock.lap(1,1);
    const unsigned upper=record->upper;
    if(coherentMapping(record->writeback))native_adreno_coherent_skips[1]=native_adreno_coherent_skips[1]+1;
    /* Whoever reads what the GPU wrote into a synchronized buffer invalidates first, or reads through a non-cacheable view. */
    else if(record->memory->synchronized() && synchronizedTrusted()) {
        if(record->permissions&ArmSmmu4KWrite)native_adreno_sync_skips[1]=native_adreno_sync_skips[1]+1;
    }
    else if(record->permissions&ArmSmmu4KWrite) {
        /* M4.8 R1-2: Non-coherent imported writable mappings (impw) only need unmap-time acquireDeviceWrites
         * when a GPU write is still unacquired (gpu_write_jobs > 0) or under gpu-maint-all=1. Read-only-in-practice
         * impw BOs (98.5% of WS) and BOs whose GPU writes already retired via acquireImported* skip redundant dc civac. */
        const bool skip_unmap_acquire=record->memory->imported() && record->gpu_write_jobs==0 && !maintainAll();
        if(!skip_unmap_acquire && record->memory->acquireDeviceWrites(0,record->memory->bytes())!=kIOReturnSuccess)
            return fail(ArmSmmu4KIoError);
    }
    clock.lap(1,2);
    /* The mapping's spans, as it mapped them, in one transaction; they are also the existing ranges the kit checks each leaf against
     * (the descriptor it must hold before it is cleared, which the kit then reads from the table). */
    const size_t spans=record->spans;
    if(spans!=record->mapped_spans || spans>capacity_ || record->memory->spanCount()!=spans)return fail(ArmSmmu4KStateMismatch);
    for(size_t i=0;i<spans;++i) {
        const auto &span=record->memory->spans()[i];
        changes_[i]={record->iova+span.offset,span.physical,span.bytes,record->permissions,record->writeback,record->shareability};
    }
    ArmSmmu4KLiveRegion lower=upper?region(0):region(0,changes_,spans),high=upper?region(1,changes_,spans):region(1);
    ArmSmmu4KLiveResult update;
    native_adreno_trace_stage=12;
    status=ArmSmmu4KLiveUpdateContextBatch(&io_,streams_->bank,context_,lower.arena?&lower:nullptr,
        high.arena?&high:nullptr,upper,&visibility_[upper],changes_,spans,0,budget_,&update);
    native_adreno_trace_stage=13;
    if(status)return fail(status);
    clock.lap(1,3);
    if(!erase(record))return fail(ArmSmmu4KStateMismatch);
    delist(record);
    record->mapped_spans=0;result_.completed_spans=spans;
    native_adreno_trace_stage=14;
    clock.lap(1,4);
    if(record->memory->retireAfterQuiescence()!=kIOReturnSuccess)return fail(ArmSmmu4KStateMismatch);
    clock.lap(1,5);clock.done(1,record->memory->bytes());
    if(record->memory->imported()) {
        import_spans_[aliasClass(record->permissions,record->writeback,record->shareability)&15]-=spans;
        trackImportedUnmap(record,(uint32_t)(record-mappings_));
    }
    {
        const unsigned kind=record->memory->bytes()<=(size_t)ArmSmmu4KTlbPageLimit*4096?3:4;   /* page TLBIs, else the ASID */
        native_adreno_vm_kind_us[kind][0]=native_adreno_vm_kind_us[kind][0]+1;
        native_adreno_vm_kind_us[kind][1]=native_adreno_vm_kind_us[kind][1]+clock.elapsed();
        native_adreno_vm_kind_us[kind][2]=native_adreno_vm_kind_us[kind][2]+spans;
    }
    index_.erase(record->handle);
    const size_t slot=(size_t)(record-mappings_);if(slot<free_hint_)free_hint_=slot;
    *record={};--objects_;
    while(high_ && !mappings_[high_-1].memory)--high_;result_.complete=true;return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::describe(uint64_t handle,uint64_t *iova,size_t *bytes,
    unsigned *permissions) const
{
    if(!iova || !bytes || !permissions)return kIOReturnBadArgument;
    *iova=0;*bytes=0;*permissions=0;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    const Mapping *mapping=find(handle);if(!mapping)return kIOReturnBadArgument;
    *iova=mapping->iova;*bytes=mapping->memory->bytes();*permissions=mapping->permissions;
    return mapping->mapped_spans==mapping->spans?kIOReturnSuccess:kIOReturnNotReady;
}
/* TLBIALL of the bank before a submission. Where a table update has observed the bank's image (each region's whole-verification
 * update remembers its register offset), the invalidation alone: the image and faults were observed there and every 64th table
 * operation since (int-159: a submission spent 1.3 ms in the kernel, most of it reading SMMU registers). */
IOReturn NativeAdrenoVm::invalidateTlb()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
    if(!oob.ok)return kIOReturnIOError;
    ArmSmmu4KProgramResult r;
    uint64_t offset=0;
    for(const auto &region:regions_)if(region.state && region.state->context_offset)offset=region.state->context_offset;
    const ArmSmmu4KStatus status=offset?ArmSmmu4KSyncContextTlb(&io_,offset,context_->asid,1,budget_,&r):
        ArmSmmu4KInvalidateAllOwnedContext(&io_,streams_->bank,context_,budget_,&r);
    return status?fail(status):kIOReturnSuccess;
}
/* The mode the mappings were classified in: IO coherence, the two trusts and gpu-maint-all decide which mappings a pass has work for. */
uint32_t NativeAdrenoVm::mode() const
{
    return (native_adreno_io_coherent?1u:0u)|(distrust_write_combined_?2u:0u)|(native_adreno_sync_audit[4]?4u:0u)|(maintainAll()?8u:0u);
}
void NativeAdrenoVm::enlist(Mapping *m)
{
    const NativeAdrenoMemory *memory=m->memory;
    const bool coherent=coherentMapping(m->writeback);
    const bool written=memory->imported() && (m->permissions&ArmSmmu4KWrite);
    unsigned work=0;
    /* As publishMapped, acquireImported and reassertWriteCombined decide for one mapping. */
    if(!coherent && memory->holdsCpuLines(distrust_write_combined_) && !(memory->synchronized() && synchronizedTrusted()))work|=WorkSubmit;
    if(written && !coherent && memory->holdsCpuLines(false))work|=WorkComplete;
    if(memory->reassertable())work|=WorkReassert;
    m->kind=(uint8_t)kindOf(memory,m->permissions);
    ++kind_count_[m->kind];
    if(work&WorkSubmit)++kind_work_[m->kind];
    if(work&WorkReassert)++reassert_count_;
    if(coherent) {++submit_skips_;work|=CountedCoherent;}
    if(coherent && written) {++complete_skips_;work|=CountedCoherentWrite;}
    m->work=(uint8_t)work;m->care=UINT32_MAX;
    if(work&WorkAny) {m->care=(uint32_t)care_count_;care_[care_count_++]=(uint32_t)(m-mappings_);}
}
void NativeAdrenoVm::delist(Mapping *m)
{
    --kind_count_[m->kind];
    if(m->work&WorkSubmit)--kind_work_[m->kind];
    if(m->work&WorkReassert)--reassert_count_;
    if(m->work&CountedCoherent)--submit_skips_;
    if(m->work&CountedCoherentWrite)--complete_skips_;
    if(m->care!=UINT32_MAX) {
        /* The last entry takes its place. */
        const uint32_t moved=care_[--care_count_];
        care_[m->care]=moved;mappings_[moved].care=m->care;
    }
    m->care=UINT32_MAX;m->work=0;
}
void NativeAdrenoVm::sync()
{
    const uint32_t now=mode();
    if(now==mode_)return;
    mode_=now;
    care_count_=0;reassert_count_=0;memset(kind_count_,0,sizeof(kind_count_));memset(kind_work_,0,sizeof(kind_work_));
    submit_skips_=complete_skips_=0;
    for(size_t i=0;mappings_ && i<high_;++i)if(mappings_[i].memory && mappings_[i].mapped_spans)enlist(&mappings_[i]);
    native_adreno_maint_walk[5]=native_adreno_maint_walk[5]+1;
}
IOReturn NativeAdrenoVm::publishMapped()
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    sync();
    native_adreno_maint_walk[0]=native_adreno_maint_walk[0]+1;
    native_adreno_maint_walk[2]=native_adreno_maint_walk[2]+objects_;
    if(maintainAll()) {
        /* gpu-maint-all: every mapping is visited. */
        native_adreno_maint_walk[1]=native_adreno_maint_walk[1]+high_;
        for(size_t i=0;i<high_;++i) {
            Mapping &m=mappings_[i];
            if(!m.memory)continue;
            m.last_cleaned_cpu_tag=0;m.cleaned_lo_page=0;m.cleaned_hi_page=0;
            if(coherentMapping(m.writeback)) {
                native_adreno_coherent_skips[2]=native_adreno_coherent_skips[2]+1;
                native_adreno_maint_kind[m.kind][2]=native_adreno_maint_kind[m.kind][2]+1;continue;
            }
            if(!m.memory->holdsCpuLines(distrust_write_combined_)) {native_adreno_maint_kind[m.kind][2]=native_adreno_maint_kind[m.kind][2]+1;continue;}
            if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))return fail(ArmSmmu4KIoError);
            if(m.memory->imported() && (m.permissions&ArmSmmu4KWrite))++m.gpu_write_jobs;
            noteKind(m.kind,m.memory->bytes());
        }
        return kIOReturnSuccess;
    }
    native_adreno_maint_walk[1]=native_adreno_maint_walk[1]+care_count_;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkSubmit))continue;
        m.last_cleaned_cpu_tag=0;m.cleaned_lo_page=0;m.cleaned_hi_page=0;
        if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))return fail(ArmSmmu4KIoError);
        if(m.work&WorkComplete)++m.gpu_write_jobs;
        noteKind(m.kind,m.memory->bytes());
    }
    /* What the pass left alone, counted without a visit. */
    native_adreno_coherent_skips[2]=native_adreno_coherent_skips[2]+(uint32_t)submit_skips_;
    for(unsigned k=0;k<NativeAdrenoKindCount;++k)
        native_adreno_maint_kind[k][2]=native_adreno_maint_kind[k][2]+(kind_count_[k]-kind_work_[k]);
    return kIOReturnSuccess;
}
bool NativeAdrenoVm::maintainScopedEnabled() const
{
    return maintainScoped();
}
static bool containsHandle(uint64_t handle,const uint64_t *handles,size_t count)
{
    for(size_t i=0;i<count;++i)if(handles[i]==handle)return true;
    return false;
}
IOReturn NativeAdrenoVm::publishMappedScoped(const uint64_t *import_handles,size_t import_count,
    const uint64_t *gpu_write_handles,size_t gpu_write_count)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if((import_count && !import_handles) || (gpu_write_count && !gpu_write_handles))return kIOReturnBadArgument;
    if(maintainAll() || !maintainScoped())return publishMapped();
    sync();
    native_adreno_maint_walk[0]=native_adreno_maint_walk[0]+1;
    native_adreno_maint_walk[2]=native_adreno_maint_walk[2]+objects_;
    size_t visited=0;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(m.memory && m.memory->imported() && (m.work&WorkComplete) &&
           containsHandle(m.handle,gpu_write_handles,gpu_write_count)) {
            ++m.gpu_write_jobs;
        }
        if(!(m.work&WorkSubmit)) {++visited;continue;}
        if(m.memory->imported() && !containsHandle(m.handle,import_handles,import_count)) {
            native_adreno_maint_kind[m.kind][2]=native_adreno_maint_kind[m.kind][2]+1;
            continue;
        }
        ++visited;
        m.last_cleaned_cpu_tag=0;m.cleaned_lo_page=0;m.cleaned_hi_page=0;
        const bool gpu_writes=!m.memory->imported() || containsHandle(m.handle,gpu_write_handles,gpu_write_count);
        if(m.memory->publishForDevice(0,m.memory->bytes(),gpu_writes,distrust_write_combined_,NativeAdrenoPhaseSubmit))
            return fail(ArmSmmu4KIoError);
        noteKind(m.kind,m.memory->bytes());
    }
    native_adreno_maint_walk[1]=native_adreno_maint_walk[1]+visited;
    native_adreno_coherent_skips[2]=native_adreno_coherent_skips[2]+(uint32_t)submit_skips_;
    for(unsigned k=0;k<NativeAdrenoKindCount;++k)
        native_adreno_maint_kind[k][2]=native_adreno_maint_kind[k][2]+(kind_count_[k]-kind_work_[k]);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::acquireImported(const uint64_t *retiring_vm_next,size_t retiring_count)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    auto decFor=[&](const Mapping &m) -> uint32_t {
        if(!retiring_vm_next || !retiring_count)return 1u;
        uint32_t n=0;
        for(size_t k=0;k<retiring_count;++k) {
            if(m.handle<retiring_vm_next[k])++n;
        }
        return n;
    };
    sync();
    native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
    if(maintainAll()) {
        native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+high_;
        for(size_t i=0;i<high_;++i) {
            Mapping &m=mappings_[i];
            if(!m.memory || !m.memory->imported() || !(m.permissions&ArmSmmu4KWrite))continue;
            if(coherentMapping(m.writeback)) {native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+1;continue;}
            if(m.memory->acquireDeviceWrites(0,m.memory->bytes(),NativeAdrenoPhaseComplete))return fail(ArmSmmu4KIoError);
            const uint32_t dec=decFor(m);
            m.gpu_write_jobs=m.gpu_write_jobs>dec?m.gpu_write_jobs-dec:0;
        }
        return kIOReturnSuccess;
    }
    native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+care_count_;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete))continue;
        if(m.memory->acquireDeviceWrites(0,m.memory->bytes(),NativeAdrenoPhaseComplete))return fail(ArmSmmu4KIoError);
        const uint32_t dec=decFor(m);
        m.gpu_write_jobs=m.gpu_write_jobs>dec?m.gpu_write_jobs-dec:0;
    }
    native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::acquireImportedScoped(const uint64_t *write_handles,size_t write_count)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(write_count && !write_handles)return kIOReturnBadArgument;
    if(maintainAll() || !maintainScoped())return acquireImported();
    sync();
    native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
    size_t visited=0;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete)) {++visited;continue;}
        if(!containsHandle(m.handle,write_handles,write_count))continue;
        ++visited;
        if(m.memory->acquireDeviceWrites(0,m.memory->bytes(),NativeAdrenoPhaseComplete))return fail(ArmSmmu4KIoError);
        if(m.gpu_write_jobs)--m.gpu_write_jobs;
    }
    native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+visited;
    native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::publishMappedScoped(const NativeAdrenoSubmitManifest *resolved,bool is_ws)
{
    if(!resolved || !resolved->complete || !maintainScoped())return publishMapped();
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    sync();
    native_adreno_maint_walk[0]=native_adreno_maint_walk[0]+1;
    native_adreno_maint_walk[2]=native_adreno_maint_walk[2]+objects_;
    native_adreno_maint_walk[1]=native_adreno_maint_walk[1]+care_count_;
    const uint32_t seed_mode=impwSeedSkipMode();
    uint64_t skipped=0,seed_skip_calls=0,seed_skip_bytes=0;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkSubmit) || !m.memory)continue;
        if(!m.memory->imported()) {
            /* Owned non-coherent BOs are never in m2v imported-BO manifests: always maintain whole BO. */
            if(m.memory->publishForDevice(0,m.memory->bytes(),true,distrust_write_combined_,NativeAdrenoPhaseSubmit))
                return fail(ArmSmmu4KIoError);
            noteKind(m.kind,m.memory->bytes());
            continue;
        }
        const uint64_t bo_bytes=m.memory->bytes();
        bool matched=false;
        uint64_t min_lo=bo_bytes,max_hi=0;
        uint8_t acc=0;
        uint64_t cpu_tag=0;
        for(uint32_t ei=0;ei<resolved->count;++ei) {
            if(resolved->entries[ei].vm_handle!=m.handle)continue;
            const uint8_t eacc=resolved->entries[ei].access&3u;
            if(!eacc)continue;
            const uint64_t lo=(uint64_t)resolved->entries[ei].offset_pages<<12;
            uint64_t hi=((uint64_t)resolved->entries[ei].offset_pages+(uint64_t)resolved->entries[ei].page_count)<<12;
            if(hi>bo_bytes)hi=bo_bytes;
            if(lo<hi) {
                const uint64_t etag=resolved->has_cpu_tags?resolved->entries[ei].cpu_tag:0;
                if(!matched) {
                    min_lo=lo;max_hi=hi;cpu_tag=etag;
                } else {
                    if(lo<min_lo)min_lo=lo;
                    if(hi>max_hi)max_hi=hi;
                    if(cpu_tag!=etag)cpu_tag=0;
                }
                acc|=eacc;
                matched=true;
            }
        }
        if(!matched || max_hi<=min_lo) {
            ++skipped;
            native_adreno_maint_kind[m.kind][2]=native_adreno_maint_kind[m.kind][2]+1;
            continue;
        }
        const bool gpu_writes=(acc&2u)!=0;
        const size_t sub_bytes=(size_t)(max_hi-min_lo);
        const uint32_t lo_p=(uint32_t)(min_lo>>12);
        const uint32_t hi_p=(uint32_t)((max_hi+4095)>>12);
        const bool seed_eligible=(seed_mode>=2u) || (seed_mode==1u && !gpu_writes);
        const bool range_covered=(cpu_tag!=0 && cpu_tag==m.last_cleaned_cpu_tag &&
                                  lo_p>=m.cleaned_lo_page && hi_p<=m.cleaned_hi_page);
        if(gpu_writes && (m.work&WorkComplete))++m.gpu_write_jobs;
        if(seed_eligible && range_covered) {
            ++seed_skip_calls;
            seed_skip_bytes+=sub_bytes;
            native_adreno_maint_kind[m.kind][2]=native_adreno_maint_kind[m.kind][2]+1;
            continue;
        }
        if(m.memory->publishForDevice((size_t)min_lo,sub_bytes,gpu_writes,distrust_write_combined_,NativeAdrenoPhaseSubmit))
            return fail(ArmSmmu4KIoError);
        noteKind(m.kind,sub_bytes);
        if(cpu_tag==0) {
            m.last_cleaned_cpu_tag=0;m.cleaned_lo_page=0;m.cleaned_hi_page=0;
        } else if(cpu_tag!=m.last_cleaned_cpu_tag) {
            m.last_cleaned_cpu_tag=cpu_tag;m.cleaned_lo_page=lo_p;m.cleaned_hi_page=hi_p;
        } else if(lo_p<=m.cleaned_hi_page && hi_p>=m.cleaned_lo_page) {
            if(lo_p<m.cleaned_lo_page)m.cleaned_lo_page=lo_p;
            if(hi_p>m.cleaned_hi_page)m.cleaned_hi_page=hi_p;
        } else {
            /* Disjoint sub-range: replace instead of over-claiming an uncleaned gap. */
            m.cleaned_lo_page=lo_p;m.cleaned_hi_page=hi_p;
        }
    }
    native_adreno_coherent_skips[2]=native_adreno_coherent_skips[2]+(uint32_t)submit_skips_;
    for(unsigned k=0;k<NativeAdrenoKindCount;++k)
        native_adreno_maint_kind[k][2]=native_adreno_maint_kind[k][2]+(kind_count_[k]-kind_work_[k]);
    if(skipped) {
        native_adreno_obs3_stats[0][22]=native_adreno_obs3_stats[0][22]+skipped;
        if(is_ws)native_adreno_obs3_stats[1][22]=native_adreno_obs3_stats[1][22]+skipped;
    }
    if(seed_skip_calls) {
        native_adreno_obs3_stats[0][24]=native_adreno_obs3_stats[0][24]+seed_skip_calls;
        native_adreno_obs3_stats[0][25]=native_adreno_obs3_stats[0][25]+(seed_skip_bytes>>10);
        if(is_ws) {
            native_adreno_obs3_stats[1][24]=native_adreno_obs3_stats[1][24]+seed_skip_calls;
            native_adreno_obs3_stats[1][25]=native_adreno_obs3_stats[1][25]+(seed_skip_bytes>>10);
        }
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::acquireImportedScoped(const NativeAdrenoSubmitManifest &manifest,bool is_ws)
{
    if(!manifest.complete || !maintainScoped())return acquireImported();
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    sync();
    native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
    native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+care_count_;
    uint64_t skipped=0;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory)continue;
        const uint64_t bo_bytes=m.memory->bytes();
        bool matched=false;
        uint64_t min_lo=bo_bytes,max_hi=0;
        for(uint32_t ei=0;ei<manifest.count;++ei) {
            if(manifest.entries[ei].vm_handle!=m.handle)continue;
            if(!(manifest.entries[ei].access&2u))continue; /* GPU WRITE only */
            const uint64_t lo=(uint64_t)manifest.entries[ei].offset_pages<<12;
            uint64_t hi=((uint64_t)manifest.entries[ei].offset_pages+(uint64_t)manifest.entries[ei].page_count)<<12;
            if(hi>bo_bytes)hi=bo_bytes;
            if(lo<hi) {
                if(!matched || lo<min_lo)min_lo=lo;
                if(!matched || hi>max_hi)max_hi=hi;
                matched=true;
            }
        }
        if(!matched || max_hi<=min_lo) {
            ++skipped;
            continue;
        }
        if(m.memory->acquireDeviceWrites((size_t)min_lo,(size_t)(max_hi-min_lo),NativeAdrenoPhaseComplete))
            return fail(ArmSmmu4KIoError);
        if(m.gpu_write_jobs)--m.gpu_write_jobs;
    }
    native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
    if(skipped) {
        native_adreno_obs3_stats[0][23]=native_adreno_obs3_stats[0][23]+skipped;
        if(is_ws)native_adreno_obs3_stats[1][23]=native_adreno_obs3_stats[1][23]+skipped;
    }
    return kIOReturnSuccess;
}
bool NativeAdrenoVm::needsAcquireWork(const NativeAdrenoSubmitManifest &manifest)
{
    if(!attached_ || poisoned_)return false;
    sync();
    if(maintainAll()) {
        for(size_t i=0;i<high_;++i) {
            const Mapping &m=mappings_[i];
            if(!m.memory || !m.memory->imported() || !(m.permissions&ArmSmmu4KWrite))continue;
            if(coherentMapping(m.writeback))continue;
            if(m.memory->needsAcquireDeviceWrites())return true;
        }
        return false;
    }
    if(!care_count_)return false;
    if(!manifest.complete || !maintainScoped()) {
        for(size_t i=0;i<care_count_;++i) {
            const Mapping &m=mappings_[care_[i]];
            if((m.work&WorkComplete) && m.memory && m.memory->needsAcquireDeviceWrites())return true;
        }
        return false;
    }
    for(size_t i=0;i<care_count_;++i) {
        const Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory || !m.memory->needsAcquireDeviceWrites())continue;
        const uint64_t bo_bytes=m.memory->bytes();
        for(uint32_t ei=0;ei<manifest.count;++ei) {
            if(manifest.entries[ei].vm_handle!=m.handle || !(manifest.entries[ei].access&2u))continue;
            const uint64_t lo=(uint64_t)manifest.entries[ei].offset_pages<<12;
            uint64_t hi=((uint64_t)manifest.entries[ei].offset_pages+(uint64_t)manifest.entries[ei].page_count)<<12;
            if(hi>bo_bytes)hi=bo_bytes;
            if(lo<hi)return true;
        }
    }
    return false;
}
bool NativeAdrenoVm::needsAcquireWorkScoped(const uint64_t *write_handles,size_t write_count)
{
    if(!attached_ || poisoned_)return false;
    sync();
    if(maintainAll() || !maintainScoped()) {
        NativeAdrenoSubmitManifest empty{};
        return needsAcquireWork(empty);
    }
    if(!care_count_ || !write_count || !write_handles)return false;
    for(size_t i=0;i<care_count_;++i) {
        const Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory || !m.memory->needsAcquireDeviceWrites())continue;
        if(containsHandle(m.handle,write_handles,write_count))return true;
    }
    return false;
}
NativeAdrenoVm::AcquireCollect NativeAdrenoVm::collectAcquireScoped(const uint64_t *write_handles,size_t write_count,
    AcquireItem *out,size_t capacity,size_t *count)
{
    if(!out || !count || *count>capacity)return AcquireCollect::Error;
    if(!attached_ || poisoned_)return AcquireCollect::Error;
    if((write_count && !write_handles) || !maintainScoped())return AcquireCollect::Error;
    sync();
    const size_t start=*count;
    size_t local=0,visited=0;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory) {++visited;continue;}
        if(!containsHandle(m.handle,write_handles,write_count))continue;
        ++visited;
        if(!m.memory->needsAcquireDeviceWrites())continue;
        if(start+local>=capacity)return AcquireCollect::Overflow;
        out[start+local++]={this,m.handle,m.memory,0,m.memory->bytes(),1u,kIOReturnSuccess};
    }
    native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
    native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+visited;
    native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory || m.memory->needsAcquireDeviceWrites())continue;
        if(containsHandle(m.handle,write_handles,write_count) && m.gpu_write_jobs)--m.gpu_write_jobs;
    }
    for(size_t i=0;i<local;++i) {
        Mapping *m=find(out[start+i].vm_handle);
        if(m) {++m->maint_pins;++vm_maint_pins_;}
    }
    *count=start+local;
    return local?AcquireCollect::Collected:AcquireCollect::DoneInline;
}
NativeAdrenoVm::AcquireCollect NativeAdrenoVm::collectAcquireScoped(const NativeAdrenoSubmitManifest &manifest,bool is_ws,
    AcquireItem *out,size_t capacity,size_t *count)
{
    if(!out || !count || *count>capacity)return AcquireCollect::Error;
    if(!attached_ || poisoned_)return AcquireCollect::Error;
    if(!manifest.complete || !maintainScoped())return AcquireCollect::Error;
    sync();
    const size_t start=*count;
    size_t local=0;
    uint64_t skipped=0;
    /* Stage all items first; commit maint_pins and stats only if the whole job fits in capacity. */
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory)continue;
        const uint64_t bo_bytes=m.memory->bytes();
        bool matched=false;
        uint64_t min_lo=bo_bytes,max_hi=0;
        for(uint32_t ei=0;ei<manifest.count;++ei) {
            if(manifest.entries[ei].vm_handle!=m.handle)continue;
            if(!(manifest.entries[ei].access&2u))continue;
            const uint64_t lo=(uint64_t)manifest.entries[ei].offset_pages<<12;
            uint64_t hi=((uint64_t)manifest.entries[ei].offset_pages+(uint64_t)manifest.entries[ei].page_count)<<12;
            if(hi>bo_bytes)hi=bo_bytes;
            if(lo<hi) {
                if(!matched || lo<min_lo)min_lo=lo;
                if(!matched || hi>max_hi)max_hi=hi;
                matched=true;
            }
        }
        if(!matched || max_hi<=min_lo) {++skipped;continue;}
        if(!m.memory->needsAcquireDeviceWrites())continue;
        if(start+local>=capacity)return AcquireCollect::Overflow;
        out[start+local++]={this,m.handle,m.memory,(size_t)min_lo,(size_t)(max_hi-min_lo),1u,kIOReturnSuccess};
    }
    /* Job fits cleanly: commit walk/skip counters, inline no-op gpu_write_jobs decrements, and maint_pins. */
    native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
    native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+care_count_;
    native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
    if(skipped) {
        native_adreno_obs3_stats[0][23]=native_adreno_obs3_stats[0][23]+skipped;
        if(is_ws)native_adreno_obs3_stats[1][23]=native_adreno_obs3_stats[1][23]+skipped;
    }
    for(size_t i=0;i<care_count_;++i) {
        Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory || m.memory->needsAcquireDeviceWrites())continue;
        const uint64_t bo_bytes=m.memory->bytes();
        for(uint32_t ei=0;ei<manifest.count;++ei) {
            if(manifest.entries[ei].vm_handle!=m.handle || !(manifest.entries[ei].access&2u))continue;
            const uint64_t lo=(uint64_t)manifest.entries[ei].offset_pages<<12;
            uint64_t hi=((uint64_t)manifest.entries[ei].offset_pages+(uint64_t)manifest.entries[ei].page_count)<<12;
            if(hi>bo_bytes)hi=bo_bytes;
            if(lo<hi) {if(m.gpu_write_jobs)--m.gpu_write_jobs;break;}
        }
    }
    for(size_t i=0;i<local;++i) {
        Mapping *m=find(out[start+i].vm_handle);
        if(m) {++m->maint_pins;++vm_maint_pins_;}
    }
    *count=start+local;
    return local?AcquireCollect::Collected:AcquireCollect::DoneInline;
}
NativeAdrenoVm::AcquireCollect NativeAdrenoVm::collectAcquireFallback(uint64_t vm_next,AcquireItem *out,size_t capacity,size_t *count)
{
    if(!out || !count || *count>capacity)return AcquireCollect::Error;
    if(!attached_ || poisoned_)return AcquireCollect::Error;
    sync();
    const size_t start=*count;
    size_t local=0;
    if(maintainAll()) {
        uint32_t coh=0;
        for(size_t i=0;i<high_;++i) {
            Mapping &m=mappings_[i];
            if(!m.memory || !m.memory->imported() || !(m.permissions&ArmSmmu4KWrite))continue;
            if(coherentMapping(m.writeback)) {++coh;continue;}
            if(!m.memory->needsAcquireDeviceWrites())continue;
            if(start+local>=capacity)return AcquireCollect::Overflow;
            const uint32_t dec=(!vm_next || m.handle<vm_next)?1u:0u;
            out[start+local++]={this,m.handle,m.memory,0,m.memory->bytes(),dec,kIOReturnSuccess};
        }
        native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
        native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+high_;
        native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+coh;
        for(size_t i=0;i<high_;++i) {
            Mapping &m=mappings_[i];
            if(!m.memory || !m.memory->imported() || !(m.permissions&ArmSmmu4KWrite) || coherentMapping(m.writeback))continue;
            if(!m.memory->needsAcquireDeviceWrites() && (!vm_next || m.handle<vm_next) && m.gpu_write_jobs)--m.gpu_write_jobs;
        }
    } else {
        for(size_t i=0;i<care_count_;++i) {
            Mapping &m=mappings_[care_[i]];
            if(!(m.work&WorkComplete) || !m.memory)continue;
            if(!m.memory->needsAcquireDeviceWrites())continue;
            if(start+local>=capacity)return AcquireCollect::Overflow;
            const uint32_t dec=(!vm_next || m.handle<vm_next)?1u:0u;
            out[start+local++]={this,m.handle,m.memory,0,m.memory->bytes(),dec,kIOReturnSuccess};
        }
        native_adreno_maint_walk[3]=native_adreno_maint_walk[3]+1;
        native_adreno_maint_walk[4]=native_adreno_maint_walk[4]+care_count_;
        native_adreno_coherent_skips[3]=native_adreno_coherent_skips[3]+(uint32_t)complete_skips_;
        for(size_t i=0;i<care_count_;++i) {
            Mapping &m=mappings_[care_[i]];
            if(!(m.work&WorkComplete) || !m.memory || m.memory->needsAcquireDeviceWrites())continue;
            if((!vm_next || m.handle<vm_next) && m.gpu_write_jobs)--m.gpu_write_jobs;
        }
    }
    for(size_t i=0;i<local;++i) {
        Mapping *m=find(out[start+i].vm_handle);
        if(m) {++m->maint_pins;++vm_maint_pins_;}
    }
    *count=start+local;
    return local?AcquireCollect::Collected:AcquireCollect::DoneInline;
}
IOReturn NativeAdrenoVm::finishAcquireItem(uint64_t vm_handle,uint32_t gpu_write_dec,IOReturn item_status)
{
    Mapping *m=find(vm_handle);
    if(m) {
        if(m->maint_pins) {--m->maint_pins;if(vm_maint_pins_)--vm_maint_pins_;}
        if(item_status==kIOReturnSuccess && gpu_write_dec)
            m->gpu_write_jobs=m->gpu_write_jobs>gpu_write_dec?m->gpu_write_jobs-gpu_write_dec:0;
    }
    if(item_status!=kIOReturnSuccess)return fail(ArmSmmu4KIoError);
    return kIOReturnSuccess;
}
void NativeAdrenoVm::unpinAcquireItem(uint64_t vm_handle)
{
    Mapping *m=find(vm_handle);
    if(m && m->maint_pins) {--m->maint_pins;if(vm_maint_pins_)--vm_maint_pins_;}
}
bool NativeAdrenoVm::hasPinnedConflict(const NativeAdrenoSubmitManifest *manifest,const uint64_t *ib_handles,size_t ib_count,bool cross_vm_retiring) const
{
    if(!vm_maint_pins_ && !cross_vm_retiring)return false;
    for(size_t i=0;i<ib_count;++i) {
        const Mapping *m=find(ib_handles[i]);
        if(!m || m->maint_pins || m->alias_peers || m->alias_flags ||
           (cross_vm_retiring && m->memory && m->memory->imported()))return true;
    }
    if(!manifest || !manifest->complete || alias_degraded_ || imported_aliases_owned_>0 ||
       !maintainScoped() || maintainAll())return true;
    for(uint32_t ei=0;ei<manifest->count;++ei) {
        const Mapping *m=find(manifest->entries[ei].vm_handle);
        if(!m || m->maint_pins || m->alias_peers || m->alias_flags ||
           (cross_vm_retiring && m->memory && m->memory->imported()))return true;
    }
    return false;
}

/* In-place heapsort of span indices into caller-owned scratch by (physical, bytes).
 * Returns true if any two spans overlap physically (self-alias). */
static bool sortSpansByPhysical(const NativeAdrenoPhysicalSpan *spans,uint32_t *order,size_t count)
{
    for(size_t i=0;i<count;++i)order[i]=(uint32_t)i;
    auto less=[&](uint32_t a,uint32_t b) {
        return spans[a].physical<spans[b].physical ||
            (spans[a].physical==spans[b].physical && spans[a].bytes<spans[b].bytes);
    };
    auto sift=[&](size_t root,size_t n) {
        while(root<n/2) {
            size_t child=root*2+1;
            if(child+1<n && less(order[child],order[child+1]))++child;
            if(!less(order[root],order[child]))break;
            uint32_t t=order[root];order[root]=order[child];order[child]=t;root=child;
        }
    };
    for(size_t i=count/2;i-->0;)sift(i,count);
    for(size_t n=count;n>1;) {
        --n;
        uint32_t t=order[0];order[0]=order[n];order[n]=t;
        sift(0,n);
    }
    bool self_overlap=false;
    for(size_t i=1;i<count;++i) {
        const auto &prev=spans[order[i-1]];
        const auto &curr=spans[order[i]];
        if(prev.physical+prev.bytes>curr.physical) {self_overlap=true;break;}
    }
    return self_overlap;
}
bool NativeAdrenoVm::addAliasEdge(uint32_t s1,uint32_t s2)
{
    if(s1==s2) {
        if(s1<mapping_capacity_)mappings_[s1].alias_flags|=AliasSelf;
        return true;
    }
    const uint32_t a=s1<s2?s1:s2;
    const uint32_t b=s1<s2?s2:s1;
    for(size_t i=0;i<alias_edges_count_;++i) {
        if(alias_edges_[i].a==a && alias_edges_[i].b==b)return true;
    }
    if(alias_edges_count_==alias_edges_capacity_) {
        const size_t nextCap=alias_edges_capacity_?alias_edges_capacity_*2:16;
        if(nextCap>SIZE_MAX/sizeof(AliasEdge)) {alias_degraded_=true;return false;}
        AliasEdge *made=IONewData(AliasEdge,nextCap);
        if(!made) {alias_degraded_=true;return false;}
        if(alias_edges_count_)memcpy(made,alias_edges_,sizeof(AliasEdge)*alias_edges_count_);
        if(alias_edges_)IODeleteData(alias_edges_,AliasEdge,alias_edges_capacity_);
        alias_edges_=made;
        alias_edges_capacity_=nextCap;
    }
    alias_edges_[alias_edges_count_++]={a,b};
    ++mappings_[a].alias_peers;
    ++mappings_[b].alias_peers;
    return true;
}
void NativeAdrenoVm::removeAliasEdgesFor(uint32_t slot)
{
    size_t i=0;
    while(i<alias_edges_count_) {
        const AliasEdge e=alias_edges_[i];
        if(e.a==slot || e.b==slot) {
            if(e.a<mapping_capacity_ && mappings_[e.a].alias_peers)--mappings_[e.a].alias_peers;
            if(e.b<mapping_capacity_ && mappings_[e.b].alias_peers)--mappings_[e.b].alias_peers;
            alias_edges_[i]=alias_edges_[--alias_edges_count_];
        } else {
            ++i;
        }
    }
}
void NativeAdrenoVm::trackImportedMap(Mapping *record,uint32_t my_slot,bool owns_any)
{
    ++imported_count_;
    const NativeAdrenoMemory *memory=record->memory;
    const NativeAdrenoPhysicalSpan *spans=memory->spans();
    const size_t sc=memory->spanCount();
    if(owns_any) {
        record->alias_flags|=AliasOwned;
        ++imported_aliases_owned_;
    }
    if(alias_degraded_)return;
    if(my_slot>=NativeAdrenoPhysPageIndex::kSlotUnknown) {
        alias_degraded_=true;
        return;
    }
    const size_t bo_4k_pages=memory->bytes()>>12;
    if(bo_4k_pages>SIZE_MAX-phys_index_.count() || !phys_index_.reserve(phys_index_.count()+bo_4k_pages)) {
        alias_degraded_=true;
        return;
    }
    bool need_exact_scan=false;
    for(size_t si=0;si<sc && !alias_degraded_;++si) {
        const uint64_t base=spans[si].physical;
        const uint64_t end=base+spans[si].bytes;
        for(uint64_t pa=base;pa<end;pa+=4096) {
            uint32_t owner=NativeAdrenoPhysPageIndex::kSlotUnknown;
            const auto res=phys_index_.addPage(pa>>12,my_slot,&owner);
            switch(res) {
            case NativeAdrenoPhysPageIndex::InsertedUnique:
                break;
            case NativeAdrenoPhysPageIndex::DuplicateSameSlot:
                record->alias_flags|=AliasSelf;
                break;
            case NativeAdrenoPhysPageIndex::CollidedWithOwner:
                if(!addAliasEdge(my_slot,owner)) {alias_degraded_=true;}
                break;
            case NativeAdrenoPhysPageIndex::CollidedMultiOrUnknown:
                need_exact_scan=true;
                break;
            case NativeAdrenoPhysPageIndex::Saturated:
            case NativeAdrenoPhysPageIndex::Full:
                alias_degraded_=true;
                break;
            }
            if(alias_degraded_)break;
        }
    }
    if(!alias_degraded_ && need_exact_scan) {
        if(!alias_scratch_ || sc>capacity_) {
            alias_degraded_=true;
            return;
        }
        /* Check self-overlap first, then construct O(log n) interval index over record's spans. */
        if(sortSpansByPhysical(spans,alias_scratch_,sc))record->alias_flags|=AliasSelf;
        for(size_t i=0;i<sc;++i)alias_scratch_[i]=(uint32_t)i;
        NativeAdrenoPhysicalIndex<NativeAdrenoPhysicalSpan> idx(spans,alias_scratch_,sc);
        for(size_t k=0;k<high_ && !alias_degraded_;++k) {
            if(k==my_slot)continue;
            const Mapping &other=mappings_[k];
            if(!other.memory || !other.mapped_spans || !other.memory->imported())continue;
            if(other.phys_max<=record->phys_min || record->phys_max<=other.phys_min)continue;
            const NativeAdrenoPhysicalSpan *osp=other.memory->spans();
            const size_t osc=other.memory->spanCount();
            for(size_t j=0;j<osc;++j) {
                if(idx.overlaps(osp[j].physical,osp[j].bytes)) {
                    if(!addAliasEdge(my_slot,(uint32_t)k))alias_degraded_=true;
                    break;
                }
            }
        }
    }
}
void NativeAdrenoVm::trackImportedUnmap(Mapping *record,uint32_t my_slot)
{
    if(record->alias_flags&AliasOwned) {
        if(imported_aliases_owned_)--imported_aliases_owned_;
    }
    if(record->alias_peers>0)removeAliasEdgesFor(my_slot);
    if(!alias_degraded_) {
        const NativeAdrenoPhysicalSpan *spans=record->memory->spans();
        const size_t sc=record->memory->spanCount();
        for(size_t si=0;si<sc;++si) {
            const uint64_t base=spans[si].physical;
            const uint64_t end=base+spans[si].bytes;
            for(uint64_t pa=base;pa<end;pa+=4096)phys_index_.removePage(pa>>12,my_slot);
        }
    }
    if(imported_count_)--imported_count_;
    if(!imported_count_) {
        phys_index_.release();
        alias_edges_count_=0;
        imported_aliases_owned_=0;
        alias_degraded_=false;
    }
}
static bool obs3MergeEntry(NativeAdrenoSubmitManifest *m,uint64_t vm_handle,uint32_t off_p,uint32_t cnt_p,uint8_t access,uint64_t cpu_tag=0)
{
    if(!cnt_p || !access)return true;
    const uint64_t end_p=(uint64_t)off_p+(uint64_t)cnt_p;
    for(uint32_t i=0;i<m->count;++i) {
        if(m->entries[i].vm_handle!=vm_handle)continue;
        const uint64_t cur_off=m->entries[i].offset_pages;
        const uint64_t cur_end=cur_off+m->entries[i].page_count;
        const uint64_t new_off=cur_off<off_p?cur_off:off_p;
        const uint64_t new_end=cur_end>end_p?cur_end:end_p;
        m->entries[i].offset_pages=(uint32_t)new_off;
        m->entries[i].page_count=(uint32_t)(new_end-new_off);
        m->entries[i].access|=(uint8_t)(access&3u);
        if(m->entries[i].cpu_tag!=cpu_tag)m->entries[i].cpu_tag=0;
        return true;
    }
    if(m->count>=NativeAdrenoAbiMaxManifestFlexAccesses)return false;
    m->entries[m->count++]={vm_handle,off_p,cnt_p,(uint8_t)(access&3u),cpu_tag};
    return true;
}
void NativeAdrenoVm::obs3AuditSubmit(const NativeAdrenoSubmitManifest *in,NativeAdrenoSubmitManifest *resolved,
    int32_t owner_pid,bool is_ws)
{
    if(!resolved)return;
    memset(resolved,0,sizeof(*resolved));
    if(in) {
        memcpy(resolved,in,sizeof(*resolved));
        if(resolved->count>NativeAdrenoAbiMaxManifestFlexAccesses) {
            resolved->count=NativeAdrenoAbiMaxManifestFlexAccesses;
            resolved->complete=false;
            resolved->reasons|=(1u<<4);
        }
    } else {
        resolved->has_manifest=false;
        resolved->complete=false;
        resolved->reasons=(1u<<6); /* MANIFEST_REASON_NO_MANIFEST */
    }
    if(!attached_ || poisoned_)return;
    sync();

    /* Walk care_[] once for baseline byte & import-written counts (zero cap, zero alloc). */
    uint32_t care_impw=0;
    uint64_t actual_submit_bytes=0;
    for(size_t i=0;i<care_count_;++i) {
        const Mapping &m=mappings_[care_[i]];
        if(!m.memory)continue;
        if(m.work&WorkSubmit) {
            actual_submit_bytes+=m.memory->bytes();
            if(m.kind==NativeAdrenoKindImportWritten)++care_impw;
        }
    }
    if(alias_degraded_ || imported_aliases_owned_>0) {
        resolved->complete=false;
        resolved->reasons|=(1u<<5); /* MANIFEST_REASON_ALIAS_UNCERTAIN */
    }

    /* Exact same-VM physical-page alias closure via live AliasEdge graph (O(1) when alias_peers==0). */
    uint64_t alias_merged=0;
    if(resolved->complete && resolved->count>0) {
        const uint32_t orig_count=resolved->count;
        /* Self-aliased source BOs widen safely to whole-BO before peer propagation. */
        for(uint32_t ei=0;ei<orig_count;++ei) {
            NativeAdrenoManifestEntry &entry=resolved->entries[ei];
            if(!resolved->has_cpu_tags)entry.cpu_tag=0;
            const Mapping *src=find(entry.vm_handle);
            if(!src || !src->memory)continue;
            if(src->alias_flags&AliasSelf) {
                entry.offset_pages=0;
                entry.page_count=(uint32_t)((src->memory->bytes()+4095)>>12);
                entry.cpu_tag=0; /* AliasSelf: conservative no-skip */
            }
        }
        for(uint32_t ei=0;ei<orig_count && resolved->complete;++ei) {
            const NativeAdrenoManifestEntry e=resolved->entries[ei];
            const Mapping *src=find(e.vm_handle);
            if(!src || !src->memory)continue;
            /* Fast path (99.9%+): BO shares zero physical pages with any other live imported BO. */
            if(!src->alias_peers)continue;
            const uint32_t src_slot=(uint32_t)(src-mappings_);
            const uint64_t decl_lo=(uint64_t)e.offset_pages<<12;
            const uint64_t decl_hi_raw=((uint64_t)e.offset_pages+(uint64_t)e.page_count)<<12;
            const uint64_t decl_hi=decl_hi_raw>src->memory->bytes()?src->memory->bytes():decl_hi_raw;
            if(decl_lo>=decl_hi)continue;
            const NativeAdrenoPhysicalSpan *ssp=src->memory->spans();
            const size_t ssc=src->memory->spanCount();
            for(size_t ai=0;ai<alias_edges_count_ && resolved->complete;++ai) {
                const AliasEdge edge=alias_edges_[ai];
                const uint32_t peer_slot=edge.a==src_slot?edge.b:(edge.b==src_slot?edge.a:UINT32_MAX);
                if(peer_slot==UINT32_MAX)continue;
                const Mapping &dst=mappings_[peer_slot];
                if(!dst.memory || !(dst.work&(WorkSubmit|WorkComplete)))continue;
                if(dst.phys_max<=src->phys_min || src->phys_max<=dst.phys_min)continue;
                const NativeAdrenoPhysicalSpan *dsp=dst.memory->spans();
                const size_t dsc=dst.memory->spanCount();
                if(dst.alias_flags&AliasSelf) {
                    const uint32_t whole_pages=(uint32_t)((dst.memory->bytes()+4095)>>12);
                    if(!obs3MergeEntry(resolved,dst.handle,0,whole_pages,e.access)) {
                        resolved->complete=false;
                        resolved->reasons|=(1u<<4);
                        break;
                    }
                    ++alias_merged;
                    continue;
                }
                if(ssc<=4096 && dsc<=4096 && ssc*dsc<=4096) {
                    uint64_t s_cur=0;
                    for(size_t si=0;si<ssc && resolved->complete;++si) {
                        const uint64_t s_next=s_cur+ssp[si].bytes;
                        const uint64_t lo=s_cur>decl_lo?s_cur:decl_lo;
                        const uint64_t hi=s_next<decl_hi?s_next:decl_hi;
                        if(lo<hi) {
                            const uint64_t p_lo=ssp[si].physical+(lo-s_cur);
                            const uint64_t p_hi=ssp[si].physical+(hi-s_cur);
                            for(size_t di=0;di<dsc;++di) {
                                const uint64_t dp_lo=dsp[di].physical;
                                const uint64_t dp_hi=dp_lo+dsp[di].bytes;
                                const uint64_t ov_lo=p_lo>dp_lo?p_lo:dp_lo;
                                const uint64_t ov_hi=p_hi<dp_hi?p_hi:dp_hi;
                                if(ov_lo<ov_hi) {
                                    const uint64_t dst_off=dsp[di].offset+(ov_lo-dp_lo);
                                    const uint64_t dst_end=dsp[di].offset+(ov_hi-dp_lo);
                                    const uint32_t off_p=(uint32_t)(dst_off>>12);
                                    const uint32_t end_p=(uint32_t)((dst_end+4095)>>12);
                                    if(end_p>off_p) {
                                        if(!obs3MergeEntry(resolved,dst.handle,off_p,end_p-off_p,e.access)) {
                                            resolved->complete=false;
                                            resolved->reasons|=(1u<<4);
                                            break;
                                        }
                                        ++alias_merged;
                                    }
                                }
                            }
                        }
                        s_cur=s_next;
                    }
                } else if(alias_scratch_ && dsc<=capacity_) {
                    /* dst has !(dst.alias_flags & AliasSelf), so its spans are pairwise disjoint in PA;
                     * sort once into alias_scratch_ and binary-search each declared src span in O(S_src log S_dst). */
                    sortSpansByPhysical(dsp,alias_scratch_,dsc);
                    uint64_t s_cur=0;
                    for(size_t si=0;si<ssc && resolved->complete;++si) {
                        const uint64_t s_next=s_cur+ssp[si].bytes;
                        const uint64_t lo=s_cur>decl_lo?s_cur:decl_lo;
                        const uint64_t hi=s_next<decl_hi?s_next:decl_hi;
                        if(lo<hi) {
                            const uint64_t p_lo=ssp[si].physical+(lo-s_cur);
                            const uint64_t p_hi=ssp[si].physical+(hi-s_cur);
                            size_t b_lo=0,b_hi=dsc;
                            while(b_lo<b_hi) {
                                const size_t mid=b_lo+(b_hi-b_lo)/2;
                                const auto &sp=dsp[alias_scratch_[mid]];
                                if(sp.physical+sp.bytes<=p_lo)b_lo=mid+1;else b_hi=mid;
                            }
                            for(size_t k=b_lo;k<dsc && resolved->complete;++k) {
                                const auto &sp=dsp[alias_scratch_[k]];
                                if(sp.physical>=p_hi)break;
                                const uint64_t dp_lo=sp.physical;
                                const uint64_t dp_hi=dp_lo+sp.bytes;
                                const uint64_t ov_lo=p_lo>dp_lo?p_lo:dp_lo;
                                const uint64_t ov_hi=p_hi<dp_hi?p_hi:dp_hi;
                                if(ov_lo<ov_hi) {
                                    const uint64_t dst_off=sp.offset+(ov_lo-dp_lo);
                                    const uint64_t dst_end=sp.offset+(ov_hi-dp_lo);
                                    const uint32_t off_p=(uint32_t)(dst_off>>12);
                                    const uint32_t end_p=(uint32_t)((dst_end+4095)>>12);
                                    if(end_p>off_p) {
                                        if(!obs3MergeEntry(resolved,dst.handle,off_p,end_p-off_p,e.access)) {
                                            resolved->complete=false;
                                            resolved->reasons|=(1u<<4);
                                            break;
                                        }
                                        ++alias_merged;
                                    }
                                }
                            }
                        }
                        s_cur=s_next;
                    }
                } else {
                    const uint32_t whole_pages=(uint32_t)((dst.memory->bytes()+4095)>>12);
                    if(!obs3MergeEntry(resolved,dst.handle,0,whole_pages,e.access)) {
                        resolved->complete=false;
                        resolved->reasons|=(1u<<4);
                        break;
                    }
                    ++alias_merged;
                }
            }
        }
    }

    uint64_t scoped_submit_bytes=0,scoped_wholebo_bytes=0,scoped_ro_clean_bytes=0;
    if(!resolved->complete) {
        scoped_submit_bytes=actual_submit_bytes;
        scoped_wholebo_bytes=actual_submit_bytes;
        scoped_ro_clean_bytes=0;
    } else {
        for(size_t i=0;i<care_count_;++i) {
            const Mapping &m=mappings_[care_[i]];
            if(!(m.work&WorkSubmit) || !m.memory)continue;
            const uint64_t bo_bytes=m.memory->bytes();
            if(!m.memory->imported()) {
                scoped_submit_bytes+=bo_bytes;
                scoped_wholebo_bytes+=bo_bytes;
                continue;
            }
            bool matched=false;
            uint64_t min_lo=bo_bytes,max_hi=0;
            uint8_t acc=0;
            for(uint32_t ei=0;ei<resolved->count;++ei) {
                if(resolved->entries[ei].vm_handle!=m.handle)continue;
                uint64_t lo=(uint64_t)resolved->entries[ei].offset_pages<<12;
                uint64_t hi=((uint64_t)resolved->entries[ei].offset_pages+(uint64_t)resolved->entries[ei].page_count)<<12;
                if(hi>bo_bytes)hi=bo_bytes;
                if(lo<hi) {
                    if(!matched || lo<min_lo)min_lo=lo;
                    if(!matched || hi>max_hi)max_hi=hi;
                    acc|=resolved->entries[ei].access;
                    matched=true;
                }
            }
            if(matched && max_hi>min_lo) {
                const uint64_t sub=max_hi-min_lo;
                scoped_submit_bytes+=sub;
                scoped_wholebo_bytes+=bo_bytes;
                if((acc&3u)==1u)scoped_ro_clean_bytes+=sub;
            }
        }
    }

    auto bump=[&](unsigned slot) {
        volatile uint64_t *s=native_adreno_obs3_stats[slot];
        s[0]=s[0]+1;
        if(resolved->has_manifest)s[1]=s[1]+1;
        if(resolved->complete)s[2]=s[2]+1;
        else {
            const uint32_t r=resolved->reasons;
            if(r&(1u<<6))s[3]=s[3]+1;
            if(r&(1u<<0))s[4]=s[4]+1;
            if(r&(1u<<1))s[5]=s[5]+1;
            if(r&(1u<<2))s[6]=s[6]+1;
            if(r&(1u<<3))s[7]=s[7]+1;
            if(r&(1u<<4))s[8]=s[8]+1;
            if(r&(1u<<5))s[9]=s[9]+1;
            if(r&(1u<<7))s[10]=s[10]+1;
            if(r&(1u<<8))s[11]=s[11]+1;
        }
        s[12]=s[12]+(actual_submit_bytes>>10);
        s[13]=s[13]+(scoped_submit_bytes>>10);
        s[14]=s[14]+(scoped_wholebo_bytes>>10);
        s[15]=s[15]+(scoped_ro_clean_bytes>>10);
        s[18]=s[18]+alias_merged;
        if(resolved->count>s[19])s[19]=resolved->count;
        if(care_impw>s[20])s[20]=care_impw;
        if(slot==1 && owner_pid>0)s[21]=(uint64_t)(uint32_t)owner_pid;
    };
    bump(0);
    if(is_ws)bump(1);
}
void NativeAdrenoVm::obs3AuditComplete(const NativeAdrenoSubmitManifest &manifest,bool is_ws)
{
    if(!attached_ || poisoned_)return;
    sync();
    uint64_t actual_complete_bytes=0,scoped_complete_bytes=0;
    for(size_t i=0;i<care_count_;++i) {
        const Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkComplete) || !m.memory)continue;
        const uint64_t bo_bytes=m.memory->bytes();
        actual_complete_bytes+=bo_bytes;
        if(!manifest.complete) {
            scoped_complete_bytes+=bo_bytes;
        } else {
            bool matched=false;
            uint64_t min_lo=bo_bytes,max_hi=0;
            for(uint32_t ei=0;ei<manifest.count;++ei) {
                if(manifest.entries[ei].vm_handle!=m.handle)continue;
                if(!(manifest.entries[ei].access&2u))continue; /* WRITE only for completion acquire */
                uint64_t lo=(uint64_t)manifest.entries[ei].offset_pages<<12;
                uint64_t hi=((uint64_t)manifest.entries[ei].offset_pages+(uint64_t)manifest.entries[ei].page_count)<<12;
                if(hi>bo_bytes)hi=bo_bytes;
                if(lo<hi) {
                    if(!matched || lo<min_lo)min_lo=lo;
                    if(!matched || hi>max_hi)max_hi=hi;
                    matched=true;
                }
            }
            if(matched && max_hi>min_lo)scoped_complete_bytes+=(max_hi-min_lo);
        }
    }
    native_adreno_obs3_stats[0][16]=native_adreno_obs3_stats[0][16]+(actual_complete_bytes>>10);
    native_adreno_obs3_stats[0][17]=native_adreno_obs3_stats[0][17]+(scoped_complete_bytes>>10);
    if(is_ws) {
        native_adreno_obs3_stats[1][16]=native_adreno_obs3_stats[1][16]+(actual_complete_bytes>>10);
        native_adreno_obs3_stats[1][17]=native_adreno_obs3_stats[1][17]+(scoped_complete_bytes>>10);
    }
}
static bool extractWriteTarget(const NativeAdrenoMemory *memory,NativeAdrenoWriteTarget *out)
{
    if(!memory || !out)return false;
    const size_t sc=memory->spanCount();
    const NativeAdrenoPhysicalSpan *spans=memory->spans();
    if(!sc || !spans)return false;
    const uint64_t byte_len=memory->bytes();
    const uint64_t first_pa=spans[0].physical;
    const NativeAdrenoPhysicalSpan &last_span=spans[sc-1];
    const uint64_t last_pa=last_span.bytes>=4096?last_span.physical+last_span.bytes-4096:last_span.physical;
    uint64_t mid_pa=first_pa;
    const uint64_t mid_off=(byte_len/2)&~4095ull;
    uint64_t acc=0;
    for(size_t si=0;si<sc;++si) {
        if(mid_off>=acc && mid_off<acc+spans[si].bytes) {
            mid_pa=spans[si].physical+(mid_off-acc);
            break;
        }
        acc+=spans[si].bytes;
    }
    *out={first_pa,mid_pa,last_pa,byte_len};
    return true;
}
bool NativeAdrenoVm::extractSurfaceTarget(const NativeAdrenoMemory *memory,NativeAdrenoWriteTarget *out)
{
    return extractWriteTarget(memory,out);
}
bool NativeAdrenoVm::describeSurfaceTarget(uint64_t handle,NativeAdrenoWriteTarget *out) const
{
    if(!attached_ || poisoned_ || !out)return false;
    const Mapping *m=find(handle);
    if(!m || !m->memory || !m->memory->imported() || m->mapped_spans!=m->spans)return false;
    return extractWriteTarget(m->memory,out);
}
bool NativeAdrenoVm::collectWriteTargets(const NativeAdrenoSubmitManifest &resolved,
    NativeAdrenoWriteTarget *out,uint8_t max_out,uint8_t *out_count) const
{
    if(out_count)*out_count=0;
    if(!resolved.complete || !attached_ || poisoned_ || !out || !out_count)return false;
    uint8_t count=0;
    for(uint32_t ei=0;ei<resolved.count;++ei) {
        const NativeAdrenoManifestEntry &entry=resolved.entries[ei];
        if(!(entry.access&2u))continue; /* GPU WRITE only */
        const Mapping *m=find(entry.vm_handle);
        if(!m || !m->memory)return false;
        NativeAdrenoWriteTarget target{};
        if(!extractWriteTarget(m->memory,&target))return false;
        const uint64_t first_pa=target.first_pa,mid_pa=target.mid_pa,last_pa=target.last_pa,byte_len=target.byte_len;
        bool dup=false;
        for(uint8_t k=0;k<count;++k) {
            if(out[k].first_pa==first_pa && out[k].mid_pa==mid_pa && out[k].last_pa==last_pa && out[k].byte_len==byte_len) {dup=true;break;}
        }
        if(dup)continue;
        if(count>=max_out)return false;
        out[count++]={first_pa,mid_pa,last_pa,byte_len};
    }
    *out_count=count;
    return true;
}
IOReturn NativeAdrenoVm::sampleWord(uint64_t iova,uint32_t *cached,uint32_t *dram) const
{
    if(!cached || !dram)return kIOReturnBadArgument;
    *cached=*dram=~0u;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(iova&3)return kIOReturnBadArgument;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(!m.memory || iova<m.iova || iova-m.iova>=m.memory->bytes())continue;
        const size_t offset=(size_t)(iova-m.iova);
        if(m.memory->mapping())*cached=static_cast<const volatile uint32_t *>(m.memory->mapping())[offset/4];
        for(size_t j=0;j<m.memory->spanCount();++j) {
            const auto &span=m.memory->spans()[j];
            if(offset<span.offset || offset-span.offset>=span.bytes)continue;
            uint32_t value=0;
            /* DRAM first: the cached reader writes its line back, so read after it DRAM would always agree (int-099). */
            if(native_adreno_dram_read32 && !native_adreno_dram_read32(span.physical+(offset-span.offset),&value))*dram=value;
            /* A page with no cacheable alias has no cached copy that could differ: both words are what DRAM holds. */
            if(!kernelDram(span.physical+(offset-span.offset))) {*cached=*dram;break;}
            /* A write-combined BO's own mapping is non-cacheable: read the cacheable alias instead, so a dirty line is still seen. */
            if(native_adreno_cached_read32 && !native_adreno_cached_read32(span.physical+(offset-span.offset),&value))*cached=value;
            break;
        }
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}
IOReturn NativeAdrenoVm::reassertWriteCombined(uint32_t *reset) const
{
    if(!reset)return kIOReturnBadArgument;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(maintainAll()) {
        native_adreno_maint_walk[6]=native_adreno_maint_walk[6]+high_;
        for(size_t i=0;i<high_;++i) {
            const Mapping &m=mappings_[i];
            if(!m.memory)continue;
            const IOReturn status=m.memory->reassertWriteCombined(reset);
            if(status)return status;
        }
        return kIOReturnSuccess;
    }
    /* Whether a mapping's pages can lose the attribute does not depend on the mode: every such mapping is in the list.
     * M4.8 R1-3: O(1) early-return when zero live mappings have WorkReassert (avoids 282k dead walks). */
    if(!reassert_count_)return kIOReturnSuccess;
    native_adreno_maint_walk[6]=native_adreno_maint_walk[6]+care_count_;
    for(size_t i=0;i<care_count_;++i) {
        const Mapping &m=mappings_[care_[i]];
        if(!(m.work&WorkReassert))continue;
        const IOReturn status=m.memory->reassertWriteCombined(reset);
        if(status)return status;
    }
    return kIOReturnSuccess;
}
/* The page of memory that holds offset: its physical address and how many bytes of the span follow it. */
static bool physicalAt(const NativeAdrenoMemory &memory,size_t offset,uint64_t *physical,size_t *run)
{
    for(size_t j=0;j<memory.spanCount();++j) {
        const auto &span=memory.spans()[j];
        if(offset<span.offset || offset-span.offset>=span.bytes)continue;
        *physical=span.physical+(offset-span.offset);*run=(size_t)(span.bytes-(offset-span.offset));
        return true;
    }
    return false;
}
IOReturn NativeAdrenoVm::auditSynchronized(uint32_t *lines,uint32_t *dirty,uint32_t *stale) const
{
    if(!lines || !dirty || !stale)return kIOReturnBadArgument;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!native_adreno_line_audit)return kIOReturnUnsupported;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(!m.memory || !m.mapped_spans || !m.memory->synchronized())continue;
        const size_t end=m.memory->bytes()<32768?m.memory->bytes():32768;
        for(size_t at=0;at<end;at+=4096) {
            uint64_t physical=0;size_t run=0;
            if(!physicalAt(*m.memory,at,&physical,&run))return kIOReturnBadArgument;
            if(native_adreno_line_audit(physical,4096,dirty,stale))return kIOReturnIOError;
            *lines+=64;
            /* The comparison loaded the page's lines through the cacheable aperture: none stays, so a later reader of that aperture
             * does not take a copy from now for what DRAM holds then. */
            const IOReturn dropped=NativeAdrenoMaintainPhysicalPages(physical,4096,NativeAdrenoCleanInvalidate);
            NativeAdrenoNotePhase(NativeAdrenoPhaseDiagnostic,4096);
            if(dropped)return dropped;
        }
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::headWords(uint64_t handle,uint64_t iova,uint32_t *out,size_t count) const
{
    if(!out || !attached_ || poisoned_)return kIOReturnBadArgument;
    for(size_t k=0;k<count;++k)out[k]=0;
    const Mapping *m=find(handle);
    if(!m || iova<m->iova || iova-m->iova>=m->memory->bytes() || (iova&3))return kIOReturnBadArgument;
    const size_t offset=(size_t)(iova-m->iova),bytes=m->memory->bytes();
    if(m->memory->mapping()) {
        for(size_t k=0;k<count && offset+4*k+4<=bytes;++k)out[k]=static_cast<const volatile uint32_t *>(m->memory->mapping())[offset/4+k];
        return kIOReturnSuccess;
    }
    if(!native_adreno_cached_read32 && !native_adreno_dram_read32)return kIOReturnUnsupported;
    uint64_t physical=0;size_t run=0;
    for(size_t k=0;k<count && offset+4*k+4<=bytes;++k,physical+=4,run-=4) {
        if(run<4 && !physicalAt(*m->memory,offset+4*k,&physical,&run))return kIOReturnBadArgument;
        /* The cacheable reader only where the aperture has the page; a pool BO's words come through the uncached one. */
        int (*const read)(uint64_t,uint32_t *)=native_adreno_cached_read32 && kernelDram(physical)?native_adreno_cached_read32:native_adreno_dram_read32;
        if(!read || read(physical,&out[k]))return kIOReturnUnsupported;
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::auditRange(uint64_t iova,size_t bytes,uint32_t *lines,uint32_t *dirty,uint32_t *stale) const
{
    if(!lines || !dirty || !stale)return kIOReturnBadArgument;
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    if(!native_adreno_line_audit)return kIOReturnUnsupported;
    if(!bytes || iova>UINT64_MAX-bytes)return kIOReturnBadArgument;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(!m.memory || iova<m.iova || iova-m.iova>=m.memory->bytes())continue;
        if(!m.memory->writeCombined())return kIOReturnSuccess;   /* maintained before every submission anyway */
        /* Whole lines; the range is clipped to its BO. */
        size_t at=(size_t)(iova-m.iova)&~(size_t)63;
        const size_t end=(size_t)(iova-m.iova)+bytes>m.memory->bytes()?m.memory->bytes():(size_t)(iova-m.iova)+bytes;
        while(at<end) {
            const NativeAdrenoPhysicalSpan *span=nullptr;
            for(size_t j=0;j<m.memory->spanCount();++j) {
                const auto &s=m.memory->spans()[j];
                if(at>=s.offset && at-s.offset<s.bytes) {span=&s;break;}
            }
            if(!span)return kIOReturnBadArgument;
            const uint64_t physical=span->physical+(at-span->offset);
            size_t chunk=4096-(size_t)(physical&4095);
            if(chunk>span->offset+span->bytes-at)chunk=span->offset+span->bytes-at;
            if(chunk>end-at)chunk=(end-at+63)&~(size_t)63;
            /* A page outside the kernel's DRAM (a pool BO) has no cacheable alias to compare with DRAM: nothing to audit, and no
             * reason to end the trust in write-combined BOs. */
            if(!kernelDram(physical)) {at+=chunk;continue;}
            if(native_adreno_line_audit(physical,chunk,dirty,stale))return kIOReturnIOError;
            *lines+=(uint32_t)(chunk/64);at+=chunk;
        }
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}
/* The DRAM word at offset of memory, through the board's uncached reader: system memory has no kernel mapping. */
static bool dramWord(const NativeAdrenoMemory &memory,size_t offset,uint32_t *value)
{
    if(!native_adreno_dram_read32)return false;
    for(size_t j=0;j<memory.spanCount();++j) {
        const auto &span=memory.spans()[j];
        if(offset>=span.offset && offset-span.offset<span.bytes)return !native_adreno_dram_read32(span.physical+(offset-span.offset),value);
    }
    return false;
}
IOReturn NativeAdrenoVm::peekWords(uint64_t iova,uint32_t *out,size_t count) const
{
    if(!out || !attached_ || poisoned_)return kIOReturnBadArgument;
    for(size_t k=0;k<count;++k)out[k]=0;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(!m.memory || iova<m.iova || iova-m.iova>=m.memory->bytes())continue;
        const size_t offset=(size_t)(iova-m.iova);
        if(!m.memory->mapping()) {
            if(!native_adreno_dram_read32)return kIOReturnUnsupported;
            const auto *spans=m.memory->spans();
            const size_t nspans=m.memory->spanCount();
            size_t sj=0;
            for(size_t k=0;k<count && offset+4*k+4<=m.memory->bytes();++k) {
                const size_t cur=offset+4*k;
                while(sj<nspans && cur>=spans[sj].offset && cur-spans[sj].offset>=spans[sj].bytes)++sj;
                if(sj<nspans && cur>=spans[sj].offset && cur-spans[sj].offset<spans[sj].bytes) {
                    if(native_adreno_dram_read32(spans[sj].physical+(cur-spans[sj].offset),&out[k]))return kIOReturnUnsupported;
                } else if(!dramWord(*m.memory,cur,&out[k])) {
                    return kIOReturnUnsupported;
                }
            }
            return kIOReturnSuccess;
        }
        for(size_t k=0;k<count && offset+4*k+4<=m.memory->bytes();++k)out[k]=static_cast<const volatile uint32_t *>(m.memory->mapping())[offset/4+k];
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}
IOReturn NativeAdrenoVm::peekWordsUncached(uint64_t iova,uint32_t *out,size_t count) const
{
    if(!out || !attached_ || poisoned_ || !count)return kIOReturnBadArgument;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(!m.memory || iova<m.iova || iova-m.iova>=m.memory->bytes())continue;
        if(!m.memory->mapping())return peekWords(iova,out,count);   /* read from DRAM already */
        const size_t offset=(size_t)(iova-m.iova),first=offset&~(size_t)4095;
        const size_t end=offset+4*count<m.memory->bytes()?offset+4*count:m.memory->bytes();
        const size_t bytes=((end+4095)&~(size_t)4095)-first;
        IOReturn status=NativeAdrenoMaintainOwnedPages(static_cast<unsigned char *>(m.memory->mapping())+first,bytes,NativeAdrenoCleanInvalidate);
        NativeAdrenoNotePhase(NativeAdrenoPhaseDiagnostic,bytes);
        if(status)return status;
        return peekWords(iova,out,count);
    }
    return kIOReturnBadArgument;
}
bool NativeAdrenoVm::leafPhysical(uint64_t target,uint64_t *physical) const
{
    if(!physical || !attached_)return false;
    for(const auto &region:regions_) {
        const NativeAdrenoTablePages *tables=region.tables;
        if(!tables)continue;
        for(size_t p=0;p<tables->pageCount();++p) {
            const volatile uint64_t *words=tables->pageMapping(p);
            for(size_t i=0;i<512;++i) {
                const uint64_t d=words[i];
                if((d&3)==3 && (d&UINT64_C(0x0000fffffffff000))==target) {*physical=tables->pagePhysical(p)+8*i;return true;}
            }
        }
    }
    return false;
}
uint64_t NativeAdrenoVm::handleAt(uint64_t iova) const
{
    if(!attached_ || !mappings_)return 0;
    for(size_t i=0;i<high_;++i) {
        const Mapping &m=mappings_[i];
        if(m.memory && iova>=m.iova && iova-m.iova<m.memory->bytes())return m.handle;
    }
    return 0;
}
IOReturn NativeAdrenoVm::faultState(uint32_t out[4]) const
{
    if(!out || !attached_ || poisoned_)return kIOReturnBadArgument;
    uint64_t offset=0;
    for(const auto &region:regions_)if(region.state && region.state->context_offset)offset=region.state->context_offset;
    if(!offset)return kIOReturnNotReady;
    VmOobScope oob(oob_acquire_,oob_release_,oob_cookie_);
    if(!oob.ok)return kIOReturnIOError;
    static const uint32_t regs[4]={0x58,0x60,0x64,0x68};
    for(unsigned i=0;i<4;++i)if(io_.read32(io_.cookie,(size_t)offset+regs[i],&out[i]))return kIOReturnIOError;
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::holdJob(uint64_t handle)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    Mapping *record=find(handle);if(!record)return kIOReturnBadArgument;
    if(record->jobs==UINT32_MAX)return kIOReturnNoResources;
    IOReturn status=record->memory->holdForDevice();if(status)return status;
    ++record->jobs;return kIOReturnSuccess;
}
IOReturn NativeAdrenoVm::retireJobAfterCompletion(uint64_t handle)
{
    if(!attached_ || poisoned_)return kIOReturnNotReady;
    Mapping *record=find(handle);if(!record || !record->jobs)return kIOReturnBadArgument;
    IOReturn status=record->memory->retireAfterQuiescence();if(status)return status;
    --record->jobs;return kIOReturnSuccess;
}

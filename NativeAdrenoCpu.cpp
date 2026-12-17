/* SPDX-License-Identifier: MIT */
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoPool.h"
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/cpu_data.h>
#include <vm/vm_map.h>
#include <mach/vm_param.h>
#include <kern/clock.h>
#include <vm/memory_types.h>
#include <kern/thread_call.h>
#include <machine/machine_routines.h>
extern "C" int get_preemption_level(void);
extern "C" vm_offset_t phystokv(uint64_t pa);
/* Whether a physical page is memory the kernel manages (and phystokv covers): its own range, and on a kernel that adopts DRAM
 * outside that range (a second bank) the adopted pages too. Device memory and memory the firmware keeps are not. */
extern "C" boolean_t pmap_valid_address(uint64_t physical);
static inline bool kernelPage(uint64_t physical) {return pmap_valid_address(physical)!=0;}
extern "C" void pmap_set_cache_attributes(ppnum_t pn,unsigned int cacheattr);
extern "C" unsigned int pmap_cache_attributes(ppnum_t pn);
struct NativeAdrenoUplPageInfo {
    ppnum_t phys_addr;
    uint32_t flags;
};
struct NativeAdrenoUnifiedPageList {
    struct {
        NativeAdrenoUplPageInfo *upl_info;
        unsigned int upl_size;
    } upl;
    uint8_t type; /* 0 = UNIFIED_PAGE_LIST_TYPE_UPL_ARRAY */
};
extern "C" void pmap_batch_set_cache_attributes(const NativeAdrenoUnifiedPageList *,unsigned int) __attribute__((weak));
/* Time and bytes of every CPU cache maintenance pass (the board page shows them per submission), and the pages user BOs made
 * write-combined: [0] ticks, [1] bytes, [2] longest pass in ticks, [3] passes, [4] write-combined pages now. */
extern "C" {volatile uint64_t native_adreno_cache_stats[5];}
/* Time spent checking and re-asserting write-combined page attributes (NativeAdrenoReassertWriteCombined), for the board page. */
extern "C" {volatile uint64_t native_adreno_reassert_ticks;}
extern "C" {volatile uint64_t native_adreno_maint_phase[8][2];}
void NativeAdrenoNotePhase(unsigned phase,size_t bytes)
{
    __atomic_fetch_add(&native_adreno_maint_phase[phase&7][0],1,__ATOMIC_RELAXED);
    __atomic_fetch_add(&native_adreno_maint_phase[phase&7][1],(bytes+1023)>>10,__ATOMIC_RELAXED);
}
bool NativeAdrenoPagesUncached(const NativeAdrenoPhysicalSpan *spans,size_t count)
{
    if(!spans || !count)return false;
    for(size_t i=0;i<count;++i)
        for(uint64_t offset=0;offset<spans[i].bytes;offset+=4096) {
            const uint64_t page=spans[i].physical+offset;
            /* Outside the kernel's DRAM (device memory such as the firmware framebuffer): never cached. */
            if(!kernelPage(page))continue;
            /* Write-combined, device, posted and real-time attributes all carry VM_MEM_NOT_CACHEABLE; write-through does not. */
            if(!(pmap_cache_attributes((ppnum_t)(page/NativeAdrenoCpuPageBytes()))&VM_MEM_NOT_CACHEABLE))return false;
        }
    return true;
}
static void noteMaintenance(uint64_t began,size_t bytes)
{
    const uint64_t ticks=mach_absolute_time()-began;
    __atomic_fetch_add(&native_adreno_cache_stats[0],ticks,__ATOMIC_RELAXED);
    __atomic_fetch_add(&native_adreno_cache_stats[1],bytes,__ATOMIC_RELAXED);
    __atomic_fetch_add(&native_adreno_cache_stats[3],1,__ATOMIC_RELAXED);
    uint64_t longest=__atomic_load_n(&native_adreno_cache_stats[2],__ATOMIC_RELAXED);
    while(ticks>longest && !__atomic_compare_exchange_n(&native_adreno_cache_stats[2],&longest,ticks,true,__ATOMIC_RELAXED,__ATOMIC_RELAXED)) {}
}

size_t NativeAdrenoCpuPageBytes() { return PAGE_SIZE; }

IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out)
{
    if(!out)return kIOReturnBadArgument;
    *out={};
    disable_preemption();
    __asm__ volatile("mrs %0, tcr_el1" : "=r"(out->tcr));
    __asm__ volatile("mrs %0, ttbr0_el1" : "=r"(out->ttbr0));
    __asm__ volatile("mrs %0, ttbr1_el1" : "=r"(out->ttbr1));
    __asm__ volatile("mrs %0, sctlr_el1" : "=r"(out->sctlr));
    out->kernel_page_bytes=page_size;
    out->kernel_map_page_bytes=vm_map_page_size(kernel_map);
    enable_preemption();
    const bool native=NativeAdrenoCpuGeometryMatches(*out,PAGE_SIZE);
    return native?kIOReturnSuccess:kIOReturnUnsupported;
}
static IOReturn maintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation op)
{
    /* Whole owned pages avoid IVAC corruption of a neighbour's dirty line.
     * No Apple coherent-I/O shortcut is used for these noncoherent DMA paths.
     * Pin this CPU while reading its CTR and issuing a run of cache operations: runs of up to 64 pages, each closed by a DSB on the
     * core that issued it, so preemption stays off for a bounded time (xnu-12377 panics past 6.25 ms; the 1.5 GiB pool took 41 ms). */
    if(!mapping || !bytes || (((uintptr_t)mapping|bytes)&4095) ||
        bytes>UINTPTR_MAX-(uintptr_t)mapping || op>NativeAdrenoInvalidate || op<NativeAdrenoClean)
        return kIOReturnBadArgument;
    uintptr_t address=(uintptr_t)mapping;
    const uintptr_t end=address+bytes;
    while(address<end) {
        disable_preemption();
        uint64_t ctr;__asm__ volatile("mrs %0, ctr_el0":"=r"(ctr));
        size_t line=(size_t)4<<((ctr>>16)&15);
        if(line>4096) {enable_preemption();return kIOReturnUnsupported;}
        const uintptr_t stop=end-address>64*4096?address+64*4096:end;
        __asm__ volatile("dsb sy":::"memory");
        for(;address<stop;address+=line) {
            if(op==NativeAdrenoClean)__asm__ volatile("dc cvac, %0"::"r"(address):"memory");
            else if(op==NativeAdrenoCleanInvalidate)__asm__ volatile("dc civac, %0"::"r"(address):"memory");
            else __asm__ volatile("dc ivac, %0"::"r"(address):"memory");
        }
        __asm__ volatile("dsb sy":::"memory");
        enable_preemption();
    }
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoMaintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation op)
{
    const uint64_t began=mach_absolute_time();
    const IOReturn status=maintainOwnedPages(mapping,bytes,op);
    if(!status)noteMaintenance(began,bytes);
    return status;
}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)
{
    if(!physical || !bytes || ((physical|bytes)&4095) || physical>UINT64_MAX-bytes || op>NativeAdrenoInvalidate || op<NativeAdrenoClean)
        return kIOReturnBadArgument;
    const uint64_t began=mach_absolute_time();
    /* One barrier pair per run of up to 64 pages instead of per page (an imported 3048x2032 surface is 5952 pages): preemption stays off
     * for a bounded run, and the closing DSB on the issuing core completes every operation of that run. */
    for(size_t offset=0;offset<bytes;) {
        disable_preemption();
        uint64_t ctr;__asm__ volatile("mrs %0, ctr_el0":"=r"(ctr));
        const size_t line=(size_t)4<<((ctr>>16)&15);
        if(line>4096) {enable_preemption();return kIOReturnUnsupported;}
        __asm__ volatile("dsb sy":::"memory");
        for(unsigned run=0;run<64 && offset<bytes;++run,offset+=4096) {
            /* A page outside the kernel's DRAM is device memory (the firmware framebuffer the display hand-off imports): the CPU maps it
             * uncached (kIOMapInhibitCache), no cache line of it exists to maintain, and phystokv would panic on it (int-080: illegal PA
             * 0xb8000000). */
            const uint64_t page=physical+offset;
            if(!kernelPage(page))continue;
            const vm_offset_t alias=phystokv(page);
            if(!alias) {__asm__ volatile("dsb sy":::"memory");enable_preemption();return kIOReturnUnsupported;}
            for(uintptr_t address=alias,end=alias+4096;address<end;address+=line) {
                if(op==NativeAdrenoClean)__asm__ volatile("dc cvac, %0"::"r"(address):"memory");
                else if(op==NativeAdrenoCleanInvalidate)__asm__ volatile("dc civac, %0"::"r"(address):"memory");
                else __asm__ volatile("dc ivac, %0"::"r"(address):"memory");
            }
        }
        __asm__ volatile("dsb sy":::"memory");
        enable_preemption();
    }
    noteMaintenance(began,bytes);
    return kIOReturnSuccess;
}
namespace {
struct NativeAdrenoCacheRange {
    uintptr_t address;
    size_t bytes;
};
template<NativeAdrenoCacheOperation Op>
void maintainRangeLines(const NativeAdrenoCacheRange *ranges,unsigned count,size_t line)
{
    for(unsigned i=0;i<count;++i) {
        const uintptr_t end=ranges[i].address+ranges[i].bytes;
        for(uintptr_t address=ranges[i].address;address<end;address+=line) {
            if constexpr(Op==NativeAdrenoClean)__asm__ volatile("dc cvac, %0"::"r"(address):"memory");
            else if constexpr(Op==NativeAdrenoCleanInvalidate)__asm__ volatile("dc civac, %0"::"r"(address):"memory");
            else __asm__ volatile("dc ivac, %0"::"r"(address):"memory");
        }
    }
}
IOReturn maintainPhysicalBatch(const NativeAdrenoCacheRange *ranges,unsigned count,NativeAdrenoCacheOperation op)
{
    if(!count)return kIOReturnSuccess;
    disable_preemption();
    uint64_t ctr;__asm__ volatile("mrs %0, ctr_el0":"=r"(ctr));
    const size_t line=(size_t)4<<((ctr>>16)&15);
    if(line>4096) {enable_preemption();return kIOReturnUnsupported;}
    __asm__ volatile("dsb sy":::"memory");
    if(op==NativeAdrenoClean)maintainRangeLines<NativeAdrenoClean>(ranges,count,line);
    else if(op==NativeAdrenoCleanInvalidate)maintainRangeLines<NativeAdrenoCleanInvalidate>(ranges,count,line);
    else maintainRangeLines<NativeAdrenoInvalidate>(ranges,count,line);
    __asm__ volatile("dsb sy":::"memory");
    enable_preemption();
    return kIOReturnSuccess;
}
IOReturn walkPhysicalSpans(const NativeAdrenoPhysicalSpan *spans,size_t count,size_t offset,size_t bytes,NativeAdrenoCacheOperation op)
{
    const size_t end=offset+bytes;
    NativeAdrenoCacheRange ranges[64];
    unsigned used=0;
    size_t batch_bytes=0;
    bool did_batch=false;
    constexpr size_t kMaxBatchBytes=64u*4096u;
    for(size_t i=0;i<count && offset<end;++i) {
        const NativeAdrenoPhysicalSpan &span=spans[i];
        if(!span.physical || !span.bytes || ((span.offset|span.physical|span.bytes)&4095) ||
            span.physical>UINT64_MAX-span.bytes || span.offset>offset)return kIOReturnBadArgument;
        uint64_t within=offset-span.offset;
        if(within>=span.bytes)continue;
        while(within<span.bytes && offset<end) {
            const uint64_t page=span.physical+within;
            if(kernelPage(page)) {
                const uintptr_t alias=phystokv(page);
                if(!alias || alias>UINTPTR_MAX-4096u)return kIOReturnUnsupported;
                if(used>0 && ranges[used-1].address+ranges[used-1].bytes==alias) {
                    ranges[used-1].bytes+=4096u;
                } else {
                    ranges[used++]={alias,4096u};
                }
                batch_bytes+=4096u;
                if(used==64u || batch_bytes>=kMaxBatchBytes) {
                    const IOReturn status=maintainPhysicalBatch(ranges,used,op);
                    if(status)return status;
                    did_batch=true;
                    used=0;batch_bytes=0;
                }
            }
            within+=4096u;
            offset+=4096u;
        }
    }
    if(offset!=end)return kIOReturnBadArgument;
    if(used)return maintainPhysicalBatch(ranges,used,op);
    if(!did_batch)__asm__ volatile("dsb sy":::"memory");
    return kIOReturnSuccess;
}
struct ReadCleanJob {
    const NativeAdrenoPhysicalSpan *spans;
    size_t count,offset,bytes;
    NativeAdrenoCacheOperation op;
    IOReturn status;
};
thread_call_t gReadCleanWorkers[3]={nullptr,nullptr,nullptr};
bool gReadCleanWorkerBusy=false;
void runReadCleanTail(thread_call_param_t,thread_call_param_t context)
{
    auto &job=*static_cast<ReadCleanJob *>(context);
    job.status=walkPhysicalSpans(job.spans,job.count,job.offset,job.bytes,job.op);
}
thread_call_t ensureReadCleanWorker(unsigned idx)
{
    if(idx>=3u)return nullptr;
    thread_call_t worker=__atomic_load_n(&gReadCleanWorkers[idx],__ATOMIC_ACQUIRE);
    if(worker)return worker;
    worker=thread_call_allocate_with_priority(runReadCleanTail,nullptr,THREAD_CALL_PRIORITY_HIGH);
    if(!worker)return nullptr;
    thread_call_t empty=nullptr;
    if(!__atomic_compare_exchange_n(&gReadCleanWorkers[idx],&empty,worker,false,__ATOMIC_RELEASE,__ATOMIC_ACQUIRE)) {
        thread_call_free(worker);
        return empty;
    }
    return worker;
}
}
IOReturn NativeAdrenoMaintainPhysicalSpans(const NativeAdrenoPhysicalSpan *spans,size_t count,size_t offset,size_t bytes,NativeAdrenoCacheOperation op)
{
    if(!spans || !count || !bytes || ((offset|bytes)&4095) || offset>SIZE_MAX-bytes || op>NativeAdrenoInvalidate || op<NativeAdrenoClean)
        return kIOReturnBadArgument;
    const uint64_t began=mach_absolute_time();
    IOReturn status=kIOReturnSuccess;
    bool idle=false;
    if(bytes>=512u*1024u && ml_get_interrupts_enabled() &&
        !ml_at_interrupt_context() && !get_preemption_level() &&
        __atomic_compare_exchange_n(&gReadCleanWorkerBusy,&idle,true,false,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED)) {
        const unsigned wantWorkers=(bytes>=2u*1024u*1024u)?3u:1u;
        thread_call_t workers[3]={nullptr,nullptr,nullptr};
        unsigned nWorkers=0;
        for(unsigned w=0;w<wantWorkers;++w) {
            thread_call_t tc=ensureReadCleanWorker(w);
            if(!tc)break;
            workers[nWorkers++]=tc;
        }
        if(nWorkers) {
            const unsigned parts=nWorkers+1u;
            const size_t chunk=(bytes/parts)&~size_t(4095u);
            ReadCleanJob jobs[3];
            size_t cur=offset+chunk;
            for(unsigned w=0;w<nWorkers;++w) {
                const size_t len=(w+1u==nWorkers)?(offset+bytes-cur):chunk;
                jobs[w]={spans,count,cur,len,op,kIOReturnNotReady};
                cur+=len;
            }
            __asm__ volatile("dsb sy":::"memory");
            for(unsigned w=0;w<nWorkers;++w)thread_call_enter1(workers[w],&jobs[w]);
            status=walkPhysicalSpans(spans,count,offset,chunk,op);
            for(unsigned w=0;w<nWorkers;++w) {
                if(thread_call_cancel_wait(workers[w])) {
                    if(!status)runReadCleanTail(nullptr,&jobs[w]);
                    else jobs[w].status=status;
                }
            }
            __atomic_store_n(&gReadCleanWorkerBusy,false,__ATOMIC_RELEASE);
            for(unsigned w=0;w<nWorkers;++w)if(!status)status=jobs[w].status;
        } else {
            __atomic_store_n(&gReadCleanWorkerBusy,false,__ATOMIC_RELEASE);
            status=walkPhysicalSpans(spans,count,offset,bytes,op);
        }
    } else {
        status=walkPhysicalSpans(spans,count,offset,bytes,op);
    }
    if(status)return status;
    noteMaintenance(began,bytes);
    return kIOReturnSuccess;
}
/* A user BO's pages become Normal non-cacheable (write-combined) for every CPU mapping the pmap tracks: the kernel's own mapping and each
 * client view. The views did not get the cache mode their mapping asked for (int-070: Turnip's write-combine view left IB words in a CPU
 * cache line), but they do take the page's own attribute. That is the Linux msm model for its WC BOs: CPU writes reach DRAM, the GPU's
 * non-cacheable reads see them and CPU reads see GPU writes without per-submission maintenance. The physical aperture keeps its cacheable
 * block mapping on this kernel (no __ARM_PTE_PHYSMAP__); nothing writes through it, and the caller cleans and invalidates the pages first.
 * Before the pages go back to the VM they get the default attribute again. */
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans,size_t count,bool write_combined)
{
    const size_t cpu=NativeAdrenoCpuPageBytes();
    if(!spans || !count || (cpu!=4096 && cpu!=16384))return kIOReturnBadArgument;
    uint64_t pages=0;
    for(size_t i=0;i<count;++i) {
        const NativeAdrenoPhysicalSpan &span=spans[i];
        if(!span.bytes || ((span.physical|span.bytes)&(cpu-1)) || span.physical>UINT64_MAX-span.bytes ||
            !kernelPage(span.physical) || !kernelPage(span.physical+span.bytes-cpu))return kIOReturnBadArgument;
        pages+=span.bytes/cpu;
    }
    const unsigned int attr=write_combined?VM_WIMG_WCOMB:VM_WIMG_USE_DEFAULT;
    if(pages>1 && pages<=UINT32_MAX && pmap_batch_set_cache_attributes) {
        NativeAdrenoUplPageInfo *list=IONewData(NativeAdrenoUplPageInfo,(size_t)pages);
        if(list) {
            uint64_t idx=0;
            for(size_t i=0;i<count;++i)
                for(uint64_t offset=0;offset<spans[i].bytes;offset+=cpu)
                    list[idx++]={(ppnum_t)((spans[i].physical+offset)/cpu),0u};
            NativeAdrenoUnifiedPageList batch{};
            batch.upl.upl_info=list;
            batch.upl.upl_size=(unsigned int)pages;
            batch.type=0u;
            pmap_batch_set_cache_attributes(&batch,attr);
            IODeleteData(list,NativeAdrenoUplPageInfo,(size_t)pages);
        } else {
            NativeAdrenoUplPageInfo chunk[256];
            unsigned int n=0;
            for(size_t i=0;i<count;++i) {
                for(uint64_t offset=0;offset<spans[i].bytes;offset+=cpu) {
                    chunk[n++]={(ppnum_t)((spans[i].physical+offset)/cpu),0u};
                    if(n==256u) {
                        NativeAdrenoUnifiedPageList batch{};
                        batch.upl.upl_info=chunk;batch.upl.upl_size=n;batch.type=0u;
                        pmap_batch_set_cache_attributes(&batch,attr);
                        n=0;
                    }
                }
            }
            if(n) {
                NativeAdrenoUnifiedPageList batch{};
                batch.upl.upl_info=chunk;batch.upl.upl_size=n;batch.type=0u;
                pmap_batch_set_cache_attributes(&batch,attr);
            }
        }
    } else {
        for(size_t i=0;i<count;++i)
            for(uint64_t offset=0;offset<spans[i].bytes;offset+=cpu)
                pmap_set_cache_attributes((ppnum_t)((spans[i].physical+offset)/cpu),attr);
    }
    if(write_combined)__atomic_fetch_add(&native_adreno_cache_stats[4],pages,__ATOMIC_RELAXED);
    else __atomic_fetch_sub(&native_adreno_cache_stats[4],pages,__ATOMIC_RELAXED);
    return kIOReturnSuccess;
}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *spans,size_t count,uint32_t *reset)
{
    const size_t cpu=NativeAdrenoCpuPageBytes();
    if(!spans || !count || !reset || (cpu!=4096 && cpu!=16384))return kIOReturnBadArgument;
    for(size_t i=0;i<count;++i) {
        const NativeAdrenoPhysicalSpan &span=spans[i];
        if(!span.bytes || ((span.physical|span.bytes)&(cpu-1)) || span.physical>UINT64_MAX-span.bytes ||
            !kernelPage(span.physical) || !kernelPage(span.physical+span.bytes-cpu))return kIOReturnBadArgument;
    }
    const uint64_t began=mach_absolute_time();
    for(size_t i=0;i<count;++i) {
        const NativeAdrenoPhysicalSpan &span=spans[i];
        for(uint64_t offset=0;offset<span.bytes;offset+=cpu) {
            const ppnum_t pn=(ppnum_t)((span.physical+offset)/cpu);
            /* From the default attribute the pmap also cleans and invalidates the page (pmap_sync_wimg), so lines a cacheable view
             * dirtied reach DRAM before the GPU reads it. */
            if((pmap_cache_attributes(pn)&VM_WIMG_MASK)!=VM_WIMG_WCOMB) {pmap_set_cache_attributes(pn,VM_WIMG_WCOMB);++*reset;}
        }
    }
    __atomic_fetch_add(&native_adreno_reassert_ticks,mach_absolute_time()-began,__ATOMIC_RELAXED);
    return kIOReturnSuccess;
}
/* The kernel keeps no mapping of a pool range: a whole range mapped at registration (several hundred MiB, write-combined, in the
 * kernel map, before the GPU's own windows are mapped) kept the GPU from powering up on sheng. The value the allocator takes for a
 * range's "mapping" is the range's physical address, and each scrub maps just the run it fills for the time it takes. */
void *NativeAdrenoPoolMapRange(uint64_t physical,size_t bytes,void **owner)
{
    /* The legacy pool scrubs, maps and recycles runs in 4 KiB units. */
    if(NativeAdrenoCpuPageBytes()!=4096 || !owner || !physical || !bytes || ((physical|bytes)&4095))return nullptr;
    *owner=nullptr;
    return reinterpret_cast<void *>(physical);
}
/* Before a pool page goes to its next owner. A page a client could map may have lines in a CPU cache (the client chooses the cache
 * mode of its own IOKit mapping): they are dropped first, by the run mapping's addresses, so none is written over the zeros or over
 * the next owner's data later. The pages have no other mapping at this point, so nothing is lost with a dropped line. The zero fill
 * goes through a write-combined mapping of the run made for it, and the barrier completes it before the GPU or a client can read
 * the pages; the mapping is gone again before the call returns. */
/* The run each CPU is zero-filling (physical address, bytes), 0 between fills: a store the system refuses panics in the fill, and
 * the board's panic record names the run. */
extern "C" {volatile uint64_t native_adreno_pool_scrubbing[16][2];}
extern "C" int cpu_number(void);
IOReturn NativeAdrenoPoolScrub(void *mapping,size_t bytes,bool drop_lines)
{
    const uint64_t physical=reinterpret_cast<uintptr_t>(mapping);
    if(!physical || !bytes || ((physical|bytes)&4095))return kIOReturnBadArgument;
    IOMemoryDescriptor *run=IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)physical,bytes,kIODirectionInOut);
    if(!run)return kIOReturnNoMemory;
    IOMemoryMap *map=run->createMappingInTask(kernel_task,0,kIOMapAnywhere|kIOMapWriteCombineCache);
    run->release();
    if(!map)return kIOReturnNoMemory;
    void *const address=reinterpret_cast<void *>(map->getVirtualAddress());
    IOReturn status=(!address || ((uintptr_t)address&4095) || map->getLength()!=bytes)?kIOReturnNoMemory:kIOReturnSuccess;
    if(!status && drop_lines)status=maintainOwnedPages(address,bytes,NativeAdrenoInvalidate);
    if(!status) {
        volatile uint64_t *const mine=native_adreno_pool_scrubbing[(unsigned)cpu_number()&15];
        mine[1]=bytes;mine[0]=physical;
        bzero(address,bytes);
        __asm__ volatile("dsb sy":::"memory");
        mine[0]=0;
    }
    map->release();
    return status;
}

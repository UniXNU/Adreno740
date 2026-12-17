/* SPDX-License-Identifier: MIT */
/* The owned-page map on a board whose kernel range lies above 4 GiB and whose kernel adopts the DRAM right below it (the window at
 * the top of a bank): a buffer on adopted pages above 4 GiB is the driver's as much as one in the window or one below 4 GiB. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoMemory.h"
#include <cstdio>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
extern "C" int proc_selfpid() {return 7;}
IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out) {CHECK(out);*out={};return kIOReturnSuccess;}
IOReturn NativeAdrenoMaintainOwnedPages(void *,size_t,NativeAdrenoCacheOperation) {return kIOReturnSuccess;}
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *,size_t,bool) {return kIOReturnSuccess;}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *,size_t,uint32_t *) {return kIOReturnSuccess;}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t,size_t,NativeAdrenoCacheOperation) {return kIOReturnSuccess;}
bool NativeAdrenoPagesUncached(const NativeAdrenoPhysicalSpan *,size_t) {return false;}
void NativeAdrenoNotePhase(unsigned,size_t) {}
extern "C" unsigned int native_pmap_user_mappings(ppnum_t,void **,uint64_t *,char *) {return 0;}
static const uint64_t kBase=UINT64_C(0x980000000),kSize=UINT64_C(0x180000000),kBytes=64u<<10;
/* A contiguous kernel buffer of 64 KiB at a chosen physical address. */
static void bufferAt(NativeAdrenoMemory &memory,uint64_t physical)
{
    fixture.next_physical=physical;
    CHECK(!memory.allocate(kBytes,40,true,kBytes) && memory.spanCount()==1 && memory.spans()[0].physical==physical);
}
static bool owned(uint64_t physical)
{
    const NativeAdrenoPhysicalSpan page{0,physical,4096};
    return NativeAdrenoMemory::ownsAnyPage(&page,1);
}
int main()
{
    gPhysBase=kBase;gPhysSize=kSize;   /* sheng with 12 GiB: the kernel's range is the top 6 GiB of the bank that starts at 0x880000000 */
    NativeAdrenoMemory window,adopted,low,edge,first;
    bufferAt(window,UINT64_C(0xA00000000));
    bufferAt(adopted,UINT64_C(0x8C0000000));   /* adopted memory under the window, above 4 GiB */
    bufferAt(low,UINT64_C(0x90000000));        /* adopted memory of the low bank */
    bufferAt(edge,kBase-kBytes);               /* the last pages under the window */
    bufferAt(first,0x10000);                   /* near the bottom of the address space */
    CHECK(owned(UINT64_C(0xA00000000)) && owned(UINT64_C(0x90000000)));
    CHECK(owned(UINT64_C(0x8C0000000)) && owned(UINT64_C(0x8C0000000)+kBytes-4096));
    CHECK(owned(kBase-4096) && owned(0x10000));
    /* Every page has a bit of its own: the pages beside each buffer are not the driver's. */
    CHECK(!owned(UINT64_C(0xA00000000)+kBytes) && !owned(UINT64_C(0x8C0000000)+kBytes) && !owned(UINT64_C(0x8C0000000)-4096));
    CHECK(!owned(UINT64_C(0x90000000)+kBytes) && !owned(kBase) && !owned(kBase-kBytes-4096) && !owned(0) && !owned(0x10000+kBytes));
    /* The same offset in the window, under it and from the bottom: three different bits. */
    CHECK(!owned(kBase+UINT64_C(0x8C0000000)-UINT64_C(0x880000000)) && !owned(UINT64_C(0x8C0000000)-kBase+kSize));
    /* Memory above the kernel's range has no bit and is never the driver's. */
    CHECK(!owned(kBase+kSize) && !owned(UINT64_C(1)<<40));
    /* A release gives the pages up. */
    CHECK(!adopted.release() && !owned(UINT64_C(0x8C0000000)) && !owned(UINT64_C(0x8C0000000)+kBytes-4096));
    CHECK(owned(UINT64_C(0xA00000000)) && owned(UINT64_C(0x90000000)) && owned(kBase-4096));
    CHECK(!edge.release() && !owned(kBase-4096) && !first.release() && !owned(0x10000));
    CHECK(!window.release() && !low.release() && fixture.live.empty() && fixture.metadata.empty());
    std::puts("PASS: owned-page map with the kernel's range above 4 GiB: window, adopted memory above and below 4 GiB, the pages at both ends, release");
    return 0;
}

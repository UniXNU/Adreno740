/* SPDX-License-Identifier: MIT */
/* Real VM, ring and execbuf code over two software register peers. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoSubmit.h"
#include <cstdio>
#include <cstring>
#include <vector>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
#define SMMU_BYTES 0x40000
#define CB 0x22000
extern "C" {
extern volatile uint32_t native_adreno_stall_hang;
extern volatile uint32_t native_adreno_stall_capture_status;
extern volatile uint32_t native_adreno_stall[24];
extern volatile uint32_t native_adreno_stall_find[14];
extern volatile uint32_t native_adreno_stall_fault[32];
extern volatile uint32_t native_adreno_switch_timeouts;
extern volatile uint32_t native_adreno_recover_trace[4];
}
static bool test_boot_aging_set=false;
static uint32_t test_boot_aging_val=0;
static bool test_boot_min_slice_set=false;
static uint32_t test_boot_min_slice_val=0;
extern "C" boolean_t PE_parse_boot_argn(const char *name,void *out,int len)
{
    if(test_boot_aging_set && name && std::strcmp(name,"gpu-preempt-aging-us")==0 && out && len>=(int)sizeof(uint32_t)) {
        std::memcpy(out,&test_boot_aging_val,sizeof(uint32_t));
        return 1;
    }
    if(test_boot_min_slice_set && name && std::strcmp(name,"gpu-preempt-min-slice-us")==0 && out && len>=(int)sizeof(uint32_t)) {
        std::memcpy(out,&test_boot_min_slice_val,sizeof(uint32_t));
        return 1;
    }
    return 0;
}
IOReturn NativeAdrenoQueryCpuPages(NativeAdrenoCpuState *out)
{CHECK(out);*out={};return kIOReturnSuccess;}
IOReturn NativeAdrenoMaintainOwnedPages(void *mapping,size_t bytes,NativeAdrenoCacheOperation op)
{
    CHECK(mapping && bytes && !(((uintptr_t)mapping|bytes)&4095));
    CHECK(op==NativeAdrenoClean || op==NativeAdrenoCleanInvalidate || op==NativeAdrenoInvalidate);
    ++fixture.cache_calls;
    return fixture.cache_calls==fixture.cache_fail_call?kIOReturnIOError:kIOReturnSuccess;
}
/* SMMUv2 register peer. */
static uint32_t mmio[SMMU_BYTES/4];
static struct {unsigned calls,fail_call,after;} mf;
static ArmSmmu4KIo smmuio;
static ArmSmmu4KStreamState streams;
static ArmSmmu4KStream routes[2]={{2,0},{4,1}};
static ArmSmmu4KStreamResult route_result;
static ArmSmmu4KContextConfig context;
static ArmSmmu4KContextImage context_image;
static int mevent(void){return ++mf.calls==mf.fail_call;}
static int mread32(void *c,size_t at,uint32_t *v)
{CHECK(c==&mf && at%4==0 && at<=SMMU_BYTES-4);if(mevent())return 1;*v=mmio[at/4];return 0;}
static int mread64(void *c,size_t at,uint64_t *v)
{CHECK(c==&mf && at%8==0 && at<=SMMU_BYTES-8);if(mevent())return 1;std::memcpy(v,mmio+at/4,8);return 0;}
static int mwrite32(void *c,size_t at,uint32_t v)
{CHECK(c==&mf && at%4==0 && at<=SMMU_BYTES-4);int f=mevent();if(f && !mf.after)return 1;mmio[at/4]=v;return f;}
static int mwrite64(void *c,size_t at,uint64_t v)
{CHECK(c==&mf && at%8==0 && at<=SMMU_BYTES-8);int f=mevent();if(f && !mf.after)return 1;std::memcpy(mmio+at/4,&v,8);return f;}
static int mbarrier(void *c){CHECK(c==&mf);return mevent();}
/* CP register peer. */
struct CpPeer {
    std::vector<uint32_t> regs;
    std::vector<uint32_t> writes;
    unsigned publish=0,acquire=0,barriers=0,fail_publish=0,fail_acquire=0,fail_barrier=0;
    bool fail_stall=false;
    CpPeer():regs(0x10000,0){}
};
static CpPeer cp;
static uint64_t clock_us=0;
static int cwrite(void *c,uint32_t reg,uint32_t v)
{CHECK(c==&cp && reg<cp.regs.size());cp.regs[reg]=v;cp.writes.push_back(reg);return 0;}
static int cread(void *c,uint32_t reg,uint32_t *v)
{CHECK(c==&cp && v && reg<cp.regs.size());if(cp.fail_stall && reg==0x0210)return 1;*v=cp.regs[reg];return 0;}
static int cbarrier(void *c){CHECK(c==&cp);++cp.barriers;return cp.barriers==cp.fail_barrier;}
static int cpublish(void *c,const volatile uint32_t *w,size_t bytes)
{CHECK(c==&cp && w && (bytes==32768 || bytes==4096));++cp.publish;return cp.publish==cp.fail_publish;}
static int cacquire(void *c,volatile uint32_t *w,size_t bytes)
{CHECK(c==&cp && w && bytes==4096);++cp.acquire;return cp.acquire==cp.fail_acquire;}
static uint64_t cnow(void *c){CHECK(c==&cp);return clock_us;}
static int cidle(void *c){CHECK(c==&cp);clock_us+=1000;return 0;}
struct Path {
    NativeAdrenoTablePages tables;
    NativeAdrenoMemory object;
    ArmSmmu4KLiveArena arena;
    ArmSmmu4KLiveState state{};
    ArmSmmu4KLiveVisibility visibility;
    NativeAdrenoVm vm;
    NativeAdrenoRing ring;
    NativeAdrenoSubmit submit;
    uint64_t handle=0;
};
static uint32_t ringmem[8192],fencemem[1024];
static std::vector<uint64_t> dram_reads;
static NativeAdrenoRingIo ringio{&cp,cwrite,cread,cbarrier,nullptr,nullptr};
static NativeAdrenoRingCache ringcache{&cp,cpublish,cacquire};
static NativeAdrenoRingClock ringclock{&cp,cnow,cidle};
static void smmuReset(void)
{
    std::memset(mmio,0,sizeof(mmio));mf={};streams=(ArmSmmu4KStreamState){};
    smmuio=(ArmSmmu4KIo){&mf,SMMU_BYTES,mread32,mread64,mwrite32,mwrite64,mbarrier};
    mmio[0x20/4]=(1u<<30)|(1u<<27)|(4u<<9)|8;
    mmio[0x24/4]=0x40000010;mmio[0x28/4]=0x1433;mmio[0]=0x436;
    for(unsigned i=0;i<8;++i)mmio[(0xc00+4*i)/4]=0x20000;
    mmio[0x800/4]=1u<<31|9;mmio[0xc00/4]=3;
}
static int exposed(Path &p,bool write_combined=false)
{
    smmuReset();cp=CpPeer{};clock_us=0;
    std::memset(ringmem,0xef,sizeof(ringmem));std::memset(fencemem,0,sizeof(fencemem));
    if(NativeAdrenoPrepareSmmuMemory(&p.tables,32,40,0x800000,65536,0,16,&p.arena,&p.state,&p.visibility))
        return kIOReturnBadArgument;
    context=(ArmSmmu4KContextConfig){.lower=&p.arena.config,.lower_tables=&p.state.tables,
        .id0=mmio[0x20/4],.id2=mmio[0x28/4],.asid=1,.coherent_walk=1,
        .stall_on_fault=0,.continue_after_fault=1};
    ArmSmmu4KContextConfig actual=context;
    CHECK(ArmSmmu4KEncodeContext(&actual,&context_image)==ArmSmmu4KSuccess);
    mmio[0x1008/4]=context_image.cbar;mmio[0x1808/4]=context_image.cba2r;
    mmio[CB/4]=context_image.sctlr;mmio[(CB+0x10)/4]=context_image.tcr2;mmio[(CB+0x30)/4]=context_image.tcr;
    std::memcpy(mmio+(CB+0x20)/4,&context_image.ttbr0,8);
    std::memcpy(mmio+(CB+0x28)/4,&context_image.ttbr1,8);
    mmio[(CB+0x38)/4]=context_image.mair0;
    if(ArmSmmu4KAttachStreams(&smmuio,&streams,routes,2,2,&context,&route_result))return kIOReturnBadArgument;
    NativeAdrenoVmRegion lower={&p.tables,&p.arena,&p.state};
    if(p.vm.attach(&smmuio,&context,&streams,&lower,nullptr,32,1000))return kIOReturnBadArgument;
    if(p.object.allocate(8192,40,false,8192))return kIOReturnNoMemory;
    if(write_combined && p.object.makeWriteCombined())return kIOReturnNoMemory;
    if(p.vm.map(&p.object,0,0x800000,3,0,2,&p.handle))return kIOReturnBadArgument;
    if(p.ring.attach(&ringio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000))
        return kIOReturnBadArgument;
    return p.submit.attach(&p.vm,&p.ring);
}
void NativeAdrenoNotePhase(unsigned,size_t) {}
extern "C" {extern volatile uint32_t native_adreno_submit_ibs[4],native_adreno_diag,native_adreno_ib_log[4][4+28],native_adreno_ib_log_count;
    extern volatile uint64_t native_adreno_submit_us[8];}
int main()
{
    /* One validated indirect-buffer submission with exact ring bytes. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        /* Before the ring: clean+invalidate of the one mapped BO and a coherence sample of the IB's first word; no TLBIALL (a map fills only
         * invalid leaves and an unmap drops its own pages). */
        static_cast<volatile uint32_t *>(p.object.mapping())[0]=0x70970001u;
        const unsigned cache_calls=fixture.cache_calls;
        mmio[(CB+0x618)/4]=0xffffffffu;
        /* M4.8 R1-5b: default gpu-audit=0 skips coherence sampleWord() uncached mappings. */
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(fixture.cache_calls==cache_calls+1 && mmio[(CB+0x618)/4]==0xffffffffu);
        CHECK(native_adreno_coherence[0]==0);
        CHECK(cp.writes.back()==0x0807 && cp.regs[0x0807]==13+4+31);
        CHECK((ringmem[13]>>16&0x7fu)==0x3f && (ringmem[13]&0x3fffu)==3);
        CHECK(ringmem[14]==0x800000 && ringmem[15]==0 && ringmem[16]==1024);
        CHECK(p.object.deviceReferences()==2); /* mapping + job */
        CHECK(p.submit.outstanding()==1 && p.submit.stats().references_held==1);
        CHECK(p.submit.detach()==kIOReturnBusy);
        uint32_t observed=0;
        CHECK(p.ring.wait(1,&ringclock,1000,&observed)==NativeAdrenoRingFenceTimeout);
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnTimeout && p.submit.stats().timeouts==1);
        fencemem[1]=1;
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.outstanding()==0 && p.submit.stats().completed==1);
        CHECK(p.object.deviceReferences()==1 && p.submit.stats().references_retired==1);
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess); /* retired job: the ring says the CP passed it */
        CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnBadArgument); /* never submitted */
        /* With gpu-audit=1 enabled, the coherence sample runs on every 64th audited submission. */
        native_adreno_audit_mode=1;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==2 &&
            native_adreno_coherence[0]==1 && native_adreno_coherence[1]==0x70970001u &&
            native_adreno_coherence[2]==~0u && native_adreno_coherence[3]==~0u);
        fencemem[1]=2;
        CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==3 && native_adreno_coherence[0]==1);
        fencemem[1]=3;
        CHECK(p.submit.wait(3,&ringclock,1000)==kIOReturnSuccess);
        native_adreno_audit_mode=0;
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* Every retired job is timed by the driver's clock without the CP's stamps: from its submission, or from the retirement before it
     * on its ring, to its own; a job over 8 ms is named in the slow table and the longest stay in the long table. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        const uint32_t timed=native_adreno_job_time[0],slow=native_adreno_job_time[7],over=native_adreno_job_time[2];
        uint32_t fence=0;
        clock_us=1000;p.submit.nextOwner(77);
        CHECK(p.submit.submit(&p.vm,&buffer,1,5,&fence,&ringclock)==kIOReturnSuccess && fence==1);
        uint32_t second=0;p.submit.nextOwner(78);
        CHECK(p.submit.submit(&p.vm,&buffer,1,5,&second,&ringclock)==kIOReturnSuccess && second==2);
        clock_us=11000;fencemem[1]=1;CHECK(p.submit.retireCompleted()==kIOReturnSuccess);   /* 10 ms from its submission */
        clock_us=12000;fencemem[1]=2;CHECK(p.submit.retireCompleted()==kIOReturnSuccess);   /* 1 ms after the first retired */
        CHECK(native_adreno_job_time[0]==timed+2 && native_adreno_job_time[2]==over+1 && native_adreno_job_time[7]==slow+1);
        const volatile uint64_t *row=native_adreno_slow_jobs[slow&15];
        CHECK((uint32_t)row[0]==1 && (row[0]>>32&0xff)==1 && (row[0]>>52&15)==2 && row[1]==10000 && row[2]==4096 && (uint32_t)row[3]==77 &&
            row[4]==5 && row[5]==1000 && row[6]==10000);
        bool found=false;for(unsigned i=0;i<8;++i)found=found || (native_adreno_long_jobs[i][1]==10000 && (uint32_t)native_adreno_long_jobs[i][3]==77);
        CHECK(found && native_adreno_job_time[6]>=10000);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* Without gpu-audit the submissions compare no line: neither the write-combined IBs nor the synchronized driver buffers. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static unsigned calls;calls=0;
        native_adreno_line_audit=[](uint64_t,size_t,uint32_t *,uint32_t *) {++calls;return 0;};
        native_adreno_audit_mode=~0u;   /* read from the boot arguments: none on the host */
        const uint32_t wc=native_adreno_wc_audit[0],sync=native_adreno_sync_audit[0];
        for(uint32_t n=1;n<=4;++n) {
            uint32_t fence=0;
            CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==n);
            fencemem[1]=n;CHECK(p.submit.wait(n,&ringclock,1000)==kIOReturnSuccess);
        }
        CHECK(native_adreno_audit_mode==0 && calls==0 && native_adreno_wc_audit[0]==wc && native_adreno_sync_audit[0]==sync);
        CHECK(p.vm.writeCombinedTrusted());
        native_adreno_line_audit=nullptr;
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    native_adreno_audit_mode=1;   /* gpu-audit=1 for the audit tests below */
    /* int-100: a write-combined BO is not maintained while the IB audit finds no dirty line; a dirty line or a failed audit ends the
     * trust, and that submission already maintains every BO through its physical pages. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static std::vector<uint64_t> audited;static uint32_t dirty_lines,fail;
        audited.clear();dirty_lines=0;fail=0;
        native_adreno_line_audit=[](uint64_t physical,size_t bytes,uint32_t *dirty,uint32_t *stale) {
            audited.push_back(physical);audited.push_back(bytes);
            if(fail)return 1;
            *dirty+=dirty_lines;*stale+=1;return 0;};
        const uint32_t submissions=native_adreno_wc_audit[0],lines=native_adreno_wc_audit[1];
        const unsigned physical=fixture.physical_calls,owned=fixture.cache_calls;
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(audited.size()==2 && audited[0]==p.object.spans()[0].physical && audited[1]==4096);
        CHECK(native_adreno_wc_audit[0]==submissions+1 && native_adreno_wc_audit[1]==lines+64 && native_adreno_wc_distrusted==0);
        CHECK(fixture.physical_calls==physical && fixture.cache_calls==owned && p.vm.writeCombinedTrusted());   /* no maintenance */
        CHECK(p.submit.fencePending(1) && !p.submit.fencePending(2));   /* one ring: pending until the CP writes it; 2 was never handed out */
        fencemem[1]=1;CHECK(!p.submit.fencePending(1));
        CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess && !p.submit.fencePending(1));
        dirty_lines=2;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==2);
        CHECK(!p.vm.writeCombinedTrusted() && native_adreno_wc_distrusted);
        CHECK(fixture.physical_calls>physical);   /* this submission maintained the write-combined BO */
        const size_t calls=audited.size();
        fencemem[1]=2;CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && audited.size()==calls);   /* no audit once distrusted */
        fencemem[1]=3;CHECK(p.submit.wait(3,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* The audit compares only the first 16 submissions after attach; the re-assertion runs at each. */
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static unsigned calls;calls=0;
        native_adreno_line_audit=[](uint64_t,size_t,uint32_t *,uint32_t *stale) {++calls;*stale+=0;return 0;};
        const uint32_t submissions=native_adreno_wc_audit[0];
        for(uint32_t n=1;n<=24;++n) {
            uint32_t fence=0;
            CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==n);
            fencemem[1]=n;CHECK(p.submit.wait(n,&ringclock,1000)==kIOReturnSuccess);
        }
        CHECK(calls==16 && native_adreno_wc_audit[0]==submissions+16 && p.vm.writeCombinedTrusted());
        native_adreno_line_audit=nullptr;
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    {
        Path p;CHECK(exposed(p,true)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        native_adreno_line_audit=[](uint64_t,size_t,uint32_t *,uint32_t *) {return 1;};
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        CHECK(!p.vm.writeCombinedTrusted() && native_adreno_wc_audit[4]==kIOReturnIOError);
        native_adreno_line_audit=nullptr;native_adreno_wc_distrusted=0;
        fencemem[1]=1;CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* Refusals precede references, ring bytes and WPTR updates. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        const uint32_t wptr=cp.regs[0x0807];
        uint32_t fence=0;
        CHECK(p.submit.submit(nullptr,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer zero[1]={{p.handle,0x800000,0}};
        CHECK(p.submit.submit(zero,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer unaligned[1]={{p.handle,0x800000,4098}};
        CHECK(p.submit.submit(unaligned,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer wrong[1]={{p.handle,0x802000,4096}};
        CHECK(p.submit.submit(wrong,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer overrun[1]={{p.handle,0x800000,8192+4}};
        CHECK(p.submit.submit(overrun,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer unknown[1]={{p.handle+7,0x800000,4096}};
        CHECK(p.submit.submit(unknown,1,0,&fence)==kIOReturnBadArgument);
        NativeAdrenoSubmitBuffer many[NativeAdrenoSubmitMaxBuffers+1];
        for(auto &b:many)b={p.handle,0x800000,4096};
        CHECK(p.submit.submit(many,NativeAdrenoSubmitMaxBuffers+1,0,&fence)==kIOReturnBadArgument);
        CHECK(p.object.deviceReferences()==1 && cp.regs[0x0807]==wptr && p.submit.outstanding()==0);
        /* Duplicate buffers share one device reference. */
        NativeAdrenoSubmitBuffer twice[2]={{p.handle,0x800000,4096},{p.handle,0x800000,4096}};
        CHECK(p.submit.submit(twice,2,0,&fence)==kIOReturnSuccess);
        CHECK(p.object.deviceReferences()==2 && cp.regs[0x0807]==13+8+31);
        fencemem[1]=1;
        CHECK(p.submit.wait(1,&ringclock,100)==kIOReturnSuccess && p.object.deviceReferences()==1);
        CHECK(p.submit.detach()==kIOReturnSuccess);
    }
    /* A commit that poisons the ring retains every reference and disables execbuf. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        cp.fail_publish=cp.publish+1;
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnIOError);
        CHECK(!fence && p.submit.poisoned() && p.ring.poisoned());
        CHECK(p.submit.outstanding()==1 && p.submit.stats().poisoned_jobs==1);
        CHECK(p.object.deviceReferences()==2); /* never retired */
        CHECK(p.submit.detach()==kIOReturnBusy && p.submit.wait(1,&ringclock,10)==kIOReturnNotReady);
        CHECK(p.ring.detach()==kIOReturnBusy && p.vm.detach()==kIOReturnBusy);
        CHECK(p.object.release()==kIOReturnBusy);
    }
    /* A refused attach leaves both peers untouched. */
    {
        Path p;NativeAdrenoRing ring;NativeAdrenoSubmit submit;
        CHECK(submit.attach(nullptr,&ring)==kIOReturnBadArgument);
        CHECK(submit.attach(&p.vm,nullptr)==kIOReturnBadArgument);
        CHECK(submit.detach()==kIOReturnNotReady);
        CHECK(submit.submit(nullptr,1,0,nullptr)==kIOReturnBadArgument);
    }
    /* A low-word SMMU fault is searched in the hung job's own command memory. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        auto *words=static_cast<uint32_t *>(p.object.mapping());
        std::memset(words,0,4096);
        words[8]=0x123456;words[16]=0x123416;
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess);
        mmio[(CB+0x58)/4]=0x80000402;mmio[(CB+0x60)/4]=0x123456;
        bool hung=false;
        for(unsigned i=0;i<4 && !hung;++i)CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess);
        CHECK(hung && native_adreno_stall_fault[0]==1 && native_adreno_stall_fault[1]==1);
        CHECK(native_adreno_stall_fault[2]==1 && native_adreno_stall_fault[3]==0x800000 && native_adreno_stall_fault[5]==8);
        CHECK(native_adreno_stall_fault[16]==0x123416 && native_adreno_stall_fault[17]==64 && native_adreno_stall_fault[30]==1);
        std::puts("PASS hang snapshot searches the job's fault address and nearest base");
    }
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess);
        native_adreno_stall[2]=0xdeadbeef;cp.fail_stall=true;
        bool hung=false;
        for(unsigned i=0;i<4 && !hung;++i)CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess);
        CHECK(hung && native_adreno_stall_capture_status && native_adreno_stall[2]==0);
        cp.fail_stall=false;
        std::puts("PASS failed hang capture does not retain a previous CP snapshot");
    }
    /* msm hangcheck: no fence progress with work pending is a hang once the CP state stops moving or after three progress retries; recovery
     * marks the guilty job's VM, moves the fence past it, restarts the ring and replays the later jobs with their own fences. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        for(uint32_t n=1;n<=3;++n)CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==n);
        bool hung=true;
        for(uint32_t tick=1;tick<=3;++tick) {
            cp.regs[0x0928]=0x1000*tick;   /* CP_IB1_BASE moves: progress */
            CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
        }
        cp.regs[0x0928]=0x9000;
        native_adreno_stall_fault[30]=123;   /* an older address search must not survive a hang without an SMMU fault */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);   /* three retries spent */
        CHECK(native_adreno_stall_hang==1 && native_adreno_stall[12]==0x9000 && !native_adreno_stall_fault[30]);
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);   /* progress retries start again: one retry for the changed state */
        static uint32_t restarted;restarted=~0u;
        auto restart=[](void *,NativeAdrenoRing *ring,uint32_t completed)->IOReturn {restarted=completed;return ring->restart(completed);};
        NativeAdrenoRecovery result{};
        const uint32_t refs=p.object.deviceReferences();
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result)==kIOReturnSuccess);
        CHECK(restarted==1 && result.fence==1 && result.replayed==2 && result.guilty==&p.vm && p.vm.hangs()==1 && p.vm.faults()==0 && !p.vm.unusable());
        CHECK(fencemem[1]==1 && p.ring.lastSubmitted()==3 && p.submit.outstanding()==2 && p.object.deviceReferences()==refs-1);
        CHECK(p.submit.stats().restarts==1);
        fencemem[1]=3;
        CHECK(p.submit.wait(3,&ringclock,1000)==kIOReturnSuccess && p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.outstanding()==0);
        /* Completed recovery leaves the process usable. */
        p.vm.noteHang(true);
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess);
        /* A restart that fails leaves the submit object poisoned. */
        CHECK(p.submit.recover([](void *,NativeAdrenoRing *,uint32_t)->IOReturn {return kIOReturnIOError;},nullptr,&ringclock,&result)==kIOReturnIOError);
        CHECK(p.submit.poisoned());
    }
    /* Mode 1: the restart installs the kernel table. The next job in a client VM
     * still holds its BO, but its old fence has not been issued on the reset ring. */
    for (bool busy : {false, true}) {
        Path p;
        CHECK(exposed(p) == kIOReturnSuccess);
        Path client;
        CHECK(NativeAdrenoPrepareSmmuMemory(&client.tables,32,40,0x800000,65536,0,16,
            &client.arena,&client.state,&client.visibility) == kIOReturnSuccess);
        ArmSmmu4KContextConfig config = context;
        config.lower = &client.arena.config;
        config.lower_tables = &client.state.tables;
        config.asid = 16;
        config.ttbr0_switched = 1;
        client.state.detached = 1;
        client.state.context_offset = p.state.context_offset;
        NativeAdrenoVmRegion lower{&client.tables,&client.arena,&client.state};
        CHECK(client.vm.attach(&smmuio,&config,&streams,&lower,nullptr,32,1000) == kIOReturnSuccess);
        CHECK(client.vm.map(&p.object,0,0x800000,3,0,2,&client.handle) == kIOReturnSuccess);
        std::vector<uint64_t> tables;
        auto write = [](void *cookie, uint64_t ttbr0) -> IOReturn {
            static_cast<std::vector<uint64_t> *>(cookie)->push_back(ttbr0);
            return kIOReturnSuccess;
        };
        CHECK(p.submit.setTableSwitching(1,write,&tables) == kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{client.handle,0x800000,4096};
        uint32_t fence = 0;
        CHECK(p.submit.submit(&client.vm,&buffer,1,0,&fence,&ringclock) == kIOReturnSuccess && fence == 1);
        CHECK(p.submit.submit(&client.vm,&buffer,1,0,&fence,&ringclock) == kIOReturnSuccess && fence == 2);
        auto restart = [](void *cookie, NativeAdrenoRing *ring, uint32_t completed) -> IOReturn {
            cp.regs[0x0210] = *static_cast<bool *>(cookie) ? 1u << 23 : 0;
            return ring->restart(completed);
        };
        NativeAdrenoRingClock clock{&cp,[](void *) -> uint64_t { return clock_us += 100000; },cidle};
        NativeAdrenoRecovery result{};
        const IOReturn recovered = p.submit.recover(restart,&busy,&clock,&result);
        CHECK(result.fence == 1 && tables.size() >= 2);
        CHECK(tables[0] == client.vm.ttbr0() && tables[1] == p.vm.ttbr0());
        if (busy) {
            CHECK(recovered == kIOReturnIOError && p.submit.poisoned());
            CHECK(native_adreno_recover_trace[0] == 5 && native_adreno_recover_trace[1] == kIOReturnTimeout);
            CHECK(result.replayed == 0 && tables.size() == 2);
        } else {
            CHECK(recovered == kIOReturnSuccess && !p.submit.poisoned());
            CHECK(result.replayed == 1 && tables.size() == 3 && tables[2] == client.vm.ttbr0());
            CHECK(p.submit.outstanding() == 1 && p.ring.lastSubmitted() == 2);
            fencemem[1] = 2;
            CHECK(p.submit.wait(2,&ringclock,0) == kIOReturnSuccess);
            CHECK(p.submit.submit(&client.vm,&buffer,1,0,&fence,&ringclock) == kIOReturnSuccess && fence == 3);
            fencemem[1] = 3;
            CHECK(p.submit.wait(3,&ringclock,0) == kIOReturnSuccess && !p.submit.outstanding());
        }
    }
    std::puts("PASS CPU table recovery replays pending client work and refuses to switch a busy ring");
    /* The BV thread's progress counts as the CP's: with concurrent binning BR waits for the visibility pass, so BR's own words stand
     * still while BV's dwords left go down. Three such checks are progress; with BV still too the fence is hung. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        uint32_t fence=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        uint32_t bv[5]={};
        cp.regs[0x0a66]=0x21;cp.regs[0x0a6d]=0x5000;cp.regs[0x0a71]=0x7000;cp.regs[0x0a70]=40;cp.regs[0x0a74]=9;cp.regs[0x0a90]=3u<<16;cp.regs[0x0a91]=2u<<16;
        CHECK(p.ring.bvProgressState(bv)==kIOReturnSuccess && bv[0]==0x21 && bv[1]==0x5000 && bv[2]==0x7000 && bv[3]==43 && bv[4]==11);
        CHECK(p.ring.bvProgressState(nullptr)==kIOReturnBadArgument);
        bool hung=true;
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);   /* the first check records both threads' words */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);    /* neither thread moved */
        CHECK(native_adreno_stall_hang==1 && native_adreno_stall[18]==0x21);
        cp.regs[0x0a70]=39;   /* CP_BV_IB1_REM_SIZE moves, BR's words do not */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
        cp.regs[0x0a66]=0x25;   /* the BV read pointer */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
        CHECK(native_adreno_stall[18]==0x21);   /* progress leaves the hung CP's snapshot intact */
        CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);    /* still again */
        CHECK(native_adreno_stall_hang==2 && native_adreno_stall[18]==0x25);
        for(uint32_t reg:{0x0a66u,0x0a6du,0x0a70u,0x0a71u,0x0a74u,0x0a90u,0x0a91u})cp.regs[reg]=0;
    }
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);NativeAdrenoRing low;
        uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
        CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==0);
        CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==0 && low.setPreempt(0x500000,0x600000,0x208008)==0);
        NativeAdrenoSubmit::PreemptSetup setup{};setup.io={&cp,cwrite,cread,cbarrier,nullptr,nullptr};
        setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
        setup.now=cnow;setup.clock=&cp;setup.mode=2;
        CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==0);
        auto write=[](void *,uint64_t)->IOReturn{return 0;};
        CHECK(p.submit.setTableSwitching(2,write,nullptr)==0);
        p.ring.tableInstalled(0xaaaa000);low.tableInstalled(0xbbbb000);p.ring.useContext(42);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t first=0,second=0;
        clock_us=1;p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&first,&ringclock)==0);
        CHECK(low.lastSubmitted()==first && p.ring.lastSubmitted()==0 && low.table()==p.vm.ttbr0() && p.ring.table()==0xaaaa000);
        CHECK(low.context()==42 && cp.regs[0x08a0]==0x341);
        uint32_t overtaking=0;
        p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&overtaking,&ringclock)==0);
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
        CHECK(cp.regs[0x08a0]==0x341 && p.submit.deadReason()==0); // immediately switch back for newly queued high work
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
        clock_us=300001;CHECK(p.submit.retireCompleted()==0 && cp.regs[0x08a0]==0x341);
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && cp.regs[0x08a0]==0x340); // aged low ring gets a time slice
        clock_us+=2001;CHECK(p.submit.retireCompleted()==0 && cp.regs[0x08a0]==0x341);
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && cp.regs[0x08a0]==0x340); // no immediate aging ping-pong
        fencemem[1]=overtaking;CHECK(p.submit.retireCompleted()==0);
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
        p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&second,&ringclock)==0);
        CHECK(low.lastSubmitted()==second && p.ring.lastSubmitted()==overtaking); // own queue cannot overtake
        lowfence[1]=second;CHECK(p.submit.retireCompleted()==0);
        CHECK(p.submit.submit(&p.vm,&buffer,1,7,&second,&ringclock)==0 && p.ring.lastSubmitted()==second);
        CHECK(p.ring.table()==p.vm.ttbr0());
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());fencemem[1]=second;CHECK(p.submit.retireCompleted()==0);
        p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&first,&ringclock)==0);
        cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
        // Verify default 1200 us Ring 1 minimum slice holds Ring 1 until 1200 us elapses when Ring 0 was idle on entry.
        {
            uint32_t probe_high=0;
            clock_us+=500; // within 1200 us min slice -> Ring 0 waits
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&probe_high,&ringclock)==0);
            CHECK(cp.regs[0x08a0]==0x340); // no immediate preempt ping-pong during 1200 us slice
            clock_us+=800; // > 1200 us -> Ring 0 preempts cleanly
            CHECK(p.submit.retireCompleted()==0 && cp.regs[0x08a0]==0x341);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            fencemem[0]=p.ring.writePointer();fencemem[1]=probe_high;
            CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==1);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
        }
        // Another ring can advance beyond the small fence-history table while this job remains pending.
        for(unsigned i=0;i<8193;++i) {
            clock_us+=1500;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&second,&ringclock)==0);
            cp.regs[0x08a0]=0x340;(void)p.submit.preemptIrq();
            fencemem[0]=p.ring.writePointer();fencemem[1]=second;
            CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==1);
            cp.regs[0x08a0]=0x340;(void)p.submit.preemptIrq();
        }
        uint32_t issued=0,retired=0;CHECK(p.submit.fenceProgress(&issued,&retired) && issued==second && retired==first-1);
        CHECK(p.submit.observeFence(first,nullptr,0)==kIOReturnTimeout);
        /* A waiter's check is its own ring's: the high ring's finished fence is not pending while the scanout's prefix still waits for
         * the low ring's older one. Neither an unknown fence nor fence 0 is pending (wait() answers those). */
        CHECK(p.submit.fencePending(first) && !p.submit.fencePending(second) && !p.submit.fencePending(second+1) && !p.submit.fencePending(0));
        p.submit.nextPriority(0);uint32_t running=0;CHECK(p.submit.submit(&p.vm,&buffer,1,8,&running,&ringclock)==0);
        cp.regs[0x08a0]=0x340;(void)p.submit.preemptIrq();
        CHECK(p.submit.fencePending(running) && p.submit.fencePending(first));
        fencemem[0]=p.ring.writePointer();fencemem[1]=running;
        CHECK(!p.submit.fencePending(running) && p.submit.fencePending(first));   /* written, not yet retired */
        CHECK(p.submit.wait(running,&ringclock,0)==0 && !p.submit.fencePending(running) && p.submit.outstanding()==1);second=running;
        cp.regs[0x08a0]=0x340;(void)p.submit.preemptIrq();
        lowfence[1]=first;CHECK(!p.submit.fencePending(first));
        CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
        CHECK(p.submit.fenceProgress(&issued,&retired) && issued==second && retired==second);
        CHECK(p.submit.wait(first,&ringclock,0)==0 && p.submit.observeFence(first,nullptr,0)==0);
        CHECK(p.submit.wait(second+1,&ringclock,0)==kIOReturnBadArgument);
        CHECK(p.submit.setTableSwitching(1,write,nullptr)==0);p.submit.nextPriority(2);
        CHECK(p.submit.submit(&p.vm,&buffer,1,7,&second,&ringclock)==0 && p.ring.lastSubmitted()==second);
        fencemem[1]=second;CHECK(p.submit.retireCompleted()==0);
        std::puts("PASS two-ring priorities, per-ring table/context, queue FIFO, fence-history rollover and CPU-table fallback");
    }
    {
        /* A wait that pauses under the caller's lock (a connection's teardown) for a low-ring job behind a busy high ring. The pause
         * plays the CP: the high job ends, a triggered switch finishes, and the low ring's job runs only once the CP was switched
         * to it. Nothing but the wait looks at the rings, so the wait itself has to trigger and complete the switch. */
        Path p;CHECK(exposed(p)==kIOReturnSuccess);NativeAdrenoRing low;
        static uint32_t lowfence[1024];std::memset(lowfence,0,sizeof(lowfence));
        uint32_t lowmem[8192]{};uint8_t rec[2][64]{},info[2][32]{};
        CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==0);
        CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==0 && low.setPreempt(0x500000,0x600000,0x208008)==0);
        NativeAdrenoSubmit::PreemptSetup setup{};setup.io={&cp,cwrite,cread,cbarrier,nullptr,nullptr};
        setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
        setup.now=cnow;setup.clock=&cp;setup.mode=2;
        CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==0);
        auto write=[](void *,uint64_t)->IOReturn{return 0;};
        CHECK(p.submit.setTableSwitching(2,write,nullptr)==0);
        p.ring.tableInstalled(0xaaaa000);low.tableInstalled(0xbbbb000);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static uint32_t high_fence,low_fence,pauses,switched;high_fence=low_fence=pauses=switched=0;
        clock_us=1;p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&high_fence,&ringclock)==0);
        p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&low_fence,&ringclock)==0);
        CHECK(p.ring.lastSubmitted()==high_fence && low.lastSubmitted()==low_fence && !(cp.regs[0x08a0]&1));   /* the high ring keeps the CP */
        const NativeAdrenoRingClock playing{&cp,cnow,[](void *)->int {
            clock_us+=1000;++pauses;
            if(pauses==1)fencemem[1]=high_fence;                                    /* the high ring goes idle */
            else if(cp.regs[0x08a0]&1) {cp.regs[0x08a0]&=~1u;switched=pauses;}      /* the CP finishes a triggered switch */
            else if(switched && pauses>switched)lowfence[1]=low_fence;              /* and only then runs the low ring's job */
            return 0;}};
        CHECK(p.submit.wait(low_fence,&playing,2000000)==kIOReturnSuccess);
        CHECK(switched && pauses<=8 && p.submit.preemptStats().triggers==1 && p.submit.preemptStats().completed==1);
        CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
        std::puts("PASS a pausing wait drives the ring switch for a low-ring job");
    }
    for(bool faulted:{false,true}) {
        /* A switch back to the first ring that the CP never finishes: the first-ring job behind it is stranded, not guilty. Its
         * client keeps its device, and the job runs again after the restart. */
        Path p;CHECK(exposed(p)==kIOReturnSuccess);NativeAdrenoRing low;
        static uint32_t lowfence[1024];std::memset(lowfence,0,sizeof(lowfence));
        uint32_t lowmem[8192]{};uint8_t rec[2][64]{},info[2][32]{};
        CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==0);
        CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==0 && low.setPreempt(0x500000,0x600000,0x208008)==0);
        NativeAdrenoSubmit::PreemptSetup setup{};setup.io={&cp,cwrite,cread,cbarrier,nullptr,nullptr};
        setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
        setup.now=cnow;setup.clock=&cp;setup.mode=2;
        CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==0);
        auto write=[](void *,uint64_t)->IOReturn{return 0;};
        CHECK(p.submit.setTableSwitching(2,write,nullptr)==0);
        p.ring.tableInstalled(0xaaaa000);low.tableInstalled(0xbbbb000);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t low_fence=0,high_fence=0;
        clock_us=1;p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&low_fence,&ringclock)==0);
        CHECK(cp.regs[0x08a0]&1);cp.regs[0x08a0]&=~1u;CHECK(p.submit.preemptIrq());   /* the CP is on the second ring */
        lowfence[1]=low_fence;CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
        p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&high_fence,&ringclock)==0);
        CHECK(cp.regs[0x08a0]&1);                                                    /* the switch back, which never finishes */
        const uint32_t timeouts=native_adreno_switch_timeouts;
        clock_us+=1100000;
        for(unsigned i=0;i<3;++i)CHECK(p.submit.retireCompleted()==0);
        CHECK(native_adreno_switch_timeouts==timeouts+1);
        bool hung=false;
        for(unsigned i=0;i<4 && !hung;++i) {clock_us+=1000;CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess);}
        CHECK(hung && p.submit.deadReason()==2);
        CHECK(native_adreno_stall_hang && native_adreno_stall[0]==high_fence);
        CHECK(native_adreno_stall_capture_status==0);
        NativeAdrenoRecovery result{};
        auto restart=[](void *,NativeAdrenoRing *ring,uint32_t completed)->IOReturn {return ring->restart(completed);};
        CHECK(p.submit.recover(restart,nullptr,&ringclock,&result,faulted?0x80000002u:0)==kIOReturnSuccess);
        if(faulted) {
            CHECK(result.guilty==&p.vm && !p.submit.lastRecoveryStranded() && !result.replayed &&
                result.completed==high_fence && p.submit.outstanding()==0 && p.vm.hangs()==1);
        } else {
            CHECK(!result.guilty && p.submit.lastRecoveryStranded() && result.replayed==1 &&
                result.completed==high_fence-1 && fencemem[1]==high_fence-1 && p.ring.lastSubmitted()==high_fence && p.submit.outstanding()==1);
        }
        std::puts(faulted?"PASS SMMU fault selects guilty recovery during a stranded switch":
            "PASS a stranded switch is counted once and replays the oldest pending job");
    }
    /* The driver's own synchronized buffers at a submission: not cleaned, and audited by the first 8 submissions and every 1024th. A
     * dirty line the audit finds ends the trust: that submission and every later one clean them again, and the audits stop. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoMemory driver;
        CHECK(driver.allocate(8192,40,true,8192)==kIOReturnSuccess && driver.declareSynchronized()==kIOReturnSuccess);
        uint64_t mapped=0;
        CHECK(p.vm.map(&driver,0,0x804000,3,0,2,&mapped)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static uint64_t dirty_page;static unsigned pages;dirty_page=0;pages=0;
        native_adreno_line_audit=[](uint64_t physical,size_t bytes,uint32_t *dirty,uint32_t *) {
            CHECK(bytes==4096);++pages;if(physical==dirty_page)*dirty+=1;return 0;};
        native_adreno_submit_ibs[0]=0;native_adreno_sync_audit[4]=0;
        const uint32_t audits=native_adreno_sync_audit[0],lines=native_adreno_sync_audit[1];
        uint32_t fence=0,n=0;
        auto run=[&](unsigned owned) {
            const unsigned before=fixture.cache_calls;
            CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==++n);
            CHECK(fixture.cache_calls==before+owned);
            fencemem[1]=n;CHECK(p.submit.wait(n,&ringclock,1000)==kIOReturnSuccess);
        };
        const unsigned physical=fixture.physical_calls;
        for(unsigned i=0;i<10;++i)run(1);   /* the IB's own buffer alone (kernel memory nobody declared) */
        CHECK(pages==16 && native_adreno_sync_audit[0]==audits+8 && native_adreno_sync_audit[1]==lines+8*128);
        CHECK(fixture.physical_calls==physical+16);   /* each audited page's lines dropped again */
        native_adreno_submit_ibs[0]=1023;run(1);
        CHECK(pages==18 && native_adreno_sync_audit[0]==audits+9 && !native_adreno_sync_audit[4]);
        native_adreno_submit_ibs[0]=2047;dirty_page=driver.spans()[0].physical+4096;
        run(2);   /* found dirty: cleaned from this submission on */
        CHECK(pages==20 && native_adreno_sync_audit[2]==1 && native_adreno_sync_audit[4]==native_adreno_sync_audit[0]);
        native_adreno_submit_ibs[0]=3071;run(2);
        CHECK(pages==20);
        native_adreno_line_audit=nullptr;native_adreno_sync_audit[4]=0;native_adreno_sync_audit[2]=0;
        run(1);   /* trusted again (the host's reset): left alone */
        CHECK(p.vm.unmap(mapped)==kIOReturnSuccess && driver.release()==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
        std::puts("PASS synchronized driver buffers at a submission, their audit and its distrust");
    }
    /* The submission log keeps the IB's address and size always and reads its words only with diag=1; the phases of a submission with
     * a clock are timed. */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};
        static_cast<volatile uint32_t *>(p.object.mapping())[0]=0x70970001u;
        uint32_t fence=0;
        native_adreno_diag=0;
        CHECK(p.submit.submit(&buffer,1,0,&fence)==kIOReturnSuccess && fence==1);
        const volatile uint32_t *row=native_adreno_ib_log[(native_adreno_ib_log_count-1)&3];
        CHECK(row[0]==1 && row[1]==0x800000 && row[3]==4096 && row[4]==0);
        fencemem[1]=1;CHECK(p.submit.wait(1,&ringclock,1000)==kIOReturnSuccess);
        native_adreno_diag=1;
        const uint64_t timed=native_adreno_submit_us[0],total=native_adreno_submit_us[6];
        clock_us=50;
        CHECK(p.submit.submit(&p.vm,&buffer,1,0,&fence,&ringclock)==kIOReturnSuccess && fence==2);
        row=native_adreno_ib_log[(native_adreno_ib_log_count-1)&3];
        CHECK(row[0]==2 && row[4]==0x70970001u);
        CHECK(native_adreno_submit_us[0]==timed+1 && native_adreno_submit_us[6]==total);   /* the host's clock stands still */
        native_adreno_diag=0;
        fencemem[1]=2;CHECK(p.submit.wait(2,&ringclock,1000)==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
        std::puts("PASS the submission log without and with diag=1, and the timed phases");
    }
    /* P0-4 regression tests: gpu-preempt-aging-us default/override/clamp, restore_wptr_ & keepalive barrier,
     * and bounded idle-stuck CP_CONTEXT_SWITCH_YIELD recovery (Subcase A bare yield, Subcase B deferred WPTR flush,
     * busy-GPU guard, and 2-nudge cap falling through to deadReason()==2 at 1 s). */
    {
        auto makePair=[&](Path &p,NativeAdrenoRing &low,uint32_t *lowmem,size_t lowmem_bytes,uint32_t *lowfence,
            size_t lowfence_bytes,uint8_t rec[2][64],uint8_t info[2][32],
            int (*gmu_write)(void *,uint32_t,uint32_t)=nullptr,void *gmu_cookie=nullptr) {
            CHECK(exposed(p)==kIOReturnSuccess);
            std::memset(lowmem,0,lowmem_bytes);std::memset(lowfence,0,lowfence_bytes);
            std::memset(rec,0,2*64);std::memset(info,0,2*32);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,lowmem_bytes,0x200000,lowfence,lowfence_bytes,0x208000)==0);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==0 && low.setPreempt(0x500000,0x600000,0x208008)==0);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,cwrite,cread,cbarrier,gmu_cookie,gmu_write};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==0);
            auto write=[](void *,uint64_t)->IOReturn{return 0;};
            CHECK(p.submit.setTableSwitching(2,write,nullptr)==0);
            p.ring.tableInstalled(0xaaaa000);low.tableInstalled(0xbbbb000);
        };
        /* 1. gpu-preempt-aging-us default (20 ms) and clamping [1 ms, 1000 ms]. */
        {
            test_boot_aging_set=false;
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            CHECK(p.submit.preemptAgingUs()==20000);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t hf=0,lf=0;
            clock_us=100;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            clock_us=20100;CHECK(p.submit.retireCompleted()==0 && !(cp.regs[0x08a0]&1));
            clock_us=20101;CHECK(p.submit.retireCompleted()==0 && cp.regs[0x08a0]==0x341);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            fencemem[1]=hf;lowfence[1]=lf;CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
        }
        for(const uint32_t tc[3][2]={{500u,1000u},{2000000u,1000000u},{45000u,45000u}}; const auto &pair:tc) {
            test_boot_aging_set=true;test_boot_aging_val=pair[0];
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            CHECK(p.submit.preemptAgingUs()==pair[1]);
            if(pair[1]==45000u) {
                NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t hf=0,lf=0;
                clock_us=100;
                p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
                p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
                clock_us=45100;CHECK(p.submit.retireCompleted()==0 && !(cp.regs[0x08a0]&1));
                clock_us=45101;CHECK(p.submit.retireCompleted()==0 && cp.regs[0x08a0]==0x341);
            }
        }
        test_boot_aging_set=false;
        /* 2. restore_wptr_ cleared on trigger() (no redundant WPTR write on idle completeSwitch) + releaseKeepalive() barrier. */
        {
            struct GmuLog {std::vector<uint32_t> vals;std::vector<unsigned> barriers_at;} gmu;
            auto gwrite=[](void *c,uint32_t reg,uint32_t v)->int {
                CHECK(reg==0x1f8c4);
                auto *g=static_cast<GmuLog *>(c);
                g->vals.push_back(v);g->barriers_at.push_back(cp.barriers);
                return 0;
            };
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info,gwrite,&gmu);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0,hf1=0,hf2=0;
            clock_us=10;
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            CHECK((cp.regs[0x08a0]&1) && !low.restorePending());
            cp.writes.clear();const unsigned b_before=cp.barriers;
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            bool wrote_wptr=false;
            for(uint32_t r:cp.writes)if(r==0x0807)wrote_wptr=true;
            CHECK(!wrote_wptr && p.submit.preemptStats().restored_wptr==0);
            CHECK(gmu.vals.size()==2 && gmu.vals[0]==1 && gmu.vals[1]==0 && cp.barriers>b_before && cp.barriers>gmu.barriers_at[1]);
            /* Work queued on incoming ring during an in-flight switch still restores WPTR once on completion (past 1200 us min slice). */
            clock_us+=1500;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf1,&ringclock)==0);
            CHECK((cp.regs[0x08a0]&1) && !p.ring.restorePending());
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf2,&ringclock)==0);
            CHECK(p.ring.restorePending());
            cp.writes.clear();cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            wrote_wptr=false;for(uint32_t r:cp.writes)if(r==0x0807)wrote_wptr=true;
            CHECK(wrote_wptr && !p.ring.restorePending() && cp.regs[0x0807]==p.ring.writePointer() && p.submit.preemptStats().restored_wptr==1);
        }
        /* 2b. gpu-preempt-min-slice-us=0 rollback restores immediate Ring 0 preemption at 0 us. */
        {
            test_boot_min_slice_set=true;test_boot_min_slice_val=0;
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0,hf=0;
            clock_us=10;
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            CHECK((cp.regs[0x08a0]&1)!=0); // immediate switch back with min-slice=0
            test_boot_min_slice_set=false;
        }
        /* 3. Idle-stuck ring 1 -> ring 0 Subcase A: re-bracketed 32-word yield + rearm at 300 us. */
        {
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0,hf=0;
            clock_us=100;
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            lowfence[0]=low.writePointer();lowfence[1]=lf;
            CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
            /* Exact M4.6 R2/R3 hardware signature: RBBM_STATUS=1, CP_RB_RPTR==CP_RB_WPTR==low.writePointer(). */
            const uint32_t before_wptr=low.writePointer();
            cp.regs[0x0210]=1;cp.regs[0x0806]=before_wptr;cp.regs[0x0807]=before_wptr;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            CHECK(cp.regs[0x08a0]==0x341);
            const uint32_t nudges0=native_adreno_preempt_nudges;
            clock_us+=200;CHECK(p.submit.retireCompleted()==0);
            CHECK(native_adreno_preempt_nudges==nudges0 && low.writePointer()==before_wptr);
            clock_us+=200;CHECK(p.submit.retireCompleted()==0);
            const uint32_t expected_wptr=(before_wptr+32u)&8191u;
            CHECK(native_adreno_preempt_nudges==nudges0+1 && low.writePointer()==expected_wptr && cp.regs[0x0807]==expected_wptr &&
                  cp.regs[0x08a0]==0x341u);
            /* Re-bracketed 32-word yield: THREAD_CONTROL(BR|SYNC), PSEUDO_REG, SET_AMBLE, THREAD_CONTROL(BOTH), MARKER(1, 0x101, 0x100), YIELD. */
            CHECK(((lowmem[(before_wptr+25)&8191]>>16)&0x7fu)==0x65u && lowmem[(before_wptr+26)&8191]==0x100u &&
                  lowmem[(before_wptr+27)&8191]==0x706b0004u && lowmem[(before_wptr+28)&8191]==0u &&
                  lowmem[(before_wptr+29)&8191]==0u && lowmem[(before_wptr+30)&8191]==1u && lowmem[(before_wptr+31)&8191]==0u);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && p.submit.deadReason()==0 && p.ring.current());
        }
        /* 4. Idle-stuck ring 1 -> ring 0 Subcase B: ring-1 job queued mid-switch -> deferred WPTR flushed without extra yield. */
        {
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf1=0,lf2=0,hf=0;
            clock_us=100;
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf1,&ringclock)==0);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            lowfence[0]=low.writePointer();lowfence[1]=lf1;
            CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
            const uint32_t hw_wptr=low.writePointer();
            cp.regs[0x0210]=1;cp.regs[0x0806]=hw_wptr;cp.regs[0x0807]=hw_wptr;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf2,&ringclock)==0);
            const uint32_t queued_wptr=low.writePointer();
            CHECK(queued_wptr!=hw_wptr && low.restorePending() && cp.regs[0x0807]==hw_wptr);
            const uint32_t nudges0=native_adreno_preempt_nudges;
            clock_us+=400;CHECK(p.submit.retireCompleted()==0);
            CHECK(native_adreno_preempt_nudges==nudges0+1 && low.writePointer()==queued_wptr &&
                  cp.regs[0x0807]==queued_wptr && !low.restorePending());
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && p.submit.deadReason()==0 && p.ring.current());
        }
        /* 5. Busy GPU is never nudged; hangCheck nudges without false hang; wedged CP escalates L1->L0 across 4 nudges and times out at 1 s. */
        {
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t hf0=0,lf=0,hf=0;
            clock_us=100;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf0,&ringclock)==0);
            fencemem[0]=p.ring.writePointer();fencemem[1]=hf0;CHECK(p.submit.retireCompleted()==0);
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            lowfence[0]=low.writePointer();lowfence[1]=lf;
            CHECK(p.submit.retireCompleted()==0 && p.submit.outstanding()==0);
            const uint32_t base_wptr=low.writePointer();
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            const uint32_t nudges0=native_adreno_preempt_nudges;
            /* Busy GPU (GPU_BUSY_IGN_AHB) or RPTR != WPTR must never be nudged. */
            cp.regs[0x0210]=0x800001;cp.regs[0x0806]=base_wptr;cp.regs[0x0807]=base_wptr;
            clock_us+=1000;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0);
            cp.regs[0x0210]=1;cp.regs[0x0806]=base_wptr-1;cp.regs[0x0807]=base_wptr;
            CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0);
            /* Prime hangCheck once before idle-stuck nudge, then verify hangCheck nudges cleanly without false hang. */
            bool hung=true;
            CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
            cp.regs[0x0806]=base_wptr;cp.regs[0x0807]=base_wptr;
            CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung && native_adreno_preempt_nudges==nudges0+1 && cp.regs[0x08a0]==0x341u);
            /* Simulate CP still stuck after 1st nudge -> 2nd (2 ms, 0x101), 3rd (4 ms, 0x001), 4th (6 ms, 0x341), capped at 4 until 1 s. */
            cp.regs[0x0806]=low.writePointer();cp.regs[0x0807]=low.writePointer();
            clock_us=100+1900;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+1);
            clock_us=100+2100;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+2 && cp.regs[0x08a0]==0x101u);
            cp.regs[0x0806]=low.writePointer();cp.regs[0x0807]=low.writePointer();
            clock_us=100+4100;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+3 && cp.regs[0x08a0]==0x001u);
            cp.regs[0x0806]=low.writePointer();cp.regs[0x0807]=low.writePointer();
            clock_us=100+6100;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+4 && cp.regs[0x08a0]==0x341u);
            cp.regs[0x0806]=low.writePointer();cp.regs[0x0807]=low.writePointer();
            clock_us=100+500000;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+4 && p.submit.deadReason()==0);
            clock_us=100+1000001;CHECK(p.submit.retireCompleted()==0 && native_adreno_preempt_nudges==nudges0+4 && p.submit.deadReason()==2);
        }
        std::puts("PASS P0-4 gpu-preempt-aging-us tunable, restore_wptr_/keepalive barrier, and idle-stuck yield recovery");
        /* M4.8 Component C: lock-free display fence-watch hooks (per-surface ring wake, global wake,
         * one-shot delivery, disarm, Dekker already-done wake, and recovery force-wake). */
        {
        struct WakeSpy { unsigned calls=0; };
        auto wakeCb=[](void *ctx) { ++static_cast<WakeSpy *>(ctx)->calls; };
        WakeSpy spy;
        native_adreno_register_display_wake(wakeCb,&spy);
        /* 1. Dual-ring per-surface watch fires when ring 0 reaches target even while ring 1 is still pending. */
        {
            Path p;NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            makePair(p,low,lowmem,sizeof(lowmem),lowfence,sizeof(lowfence),rec,info);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0,hf=0;
            clock_us=1000;
            p.submit.nextPriority(1);CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==0);
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf,&ringclock)==0);
            NativeAdrenoSurfaceFenceInfo sfi={};
            CHECK(p.submit.surfaceFenceProgress(0,0,0,&sfi));
            /* Arm per-surface watch for ring 0 target hf (ring 1 target 0). */
            native_adreno_arm_display_watch(hf,0,hf,true);
            CHECK(spy.calls==0);
            CHECK(p.submit.retireCompleted()==0 && spy.calls==0);
            /* Ring 0 completes hf while ring 1 job lf is STILL unfinished -> surface watch wakes once! */
            fencemem[0]=p.ring.writePointer();fencemem[1]=hf;
            CHECK(p.submit.retireCompleted()==0 && spy.calls==1);
            /* One-shot: subsequent retireCompleted does not fire again. */
            CHECK(p.submit.retireCompleted()==0 && spy.calls==1);
            /* Global watch for hf still waits until ring 1 lf finishes too! */
            native_adreno_arm_display_watch(0,0,hf,false);
            CHECK(spy.calls==1);
            CHECK(p.submit.retireCompleted()==0 && spy.calls==1);
            lowfence[0]=low.writePointer();lowfence[1]=lf;
            CHECK(p.submit.retireCompleted()==0 && spy.calls==2);
            /* Dekker already-reached check: arming after fence already retired fires immediately once. */
            native_adreno_arm_display_watch(hf,0,hf,true);
            CHECK(spy.calls==3);
            /* Disarm prevents firing when fence subsequently completes. */
            uint32_t hf2=0;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf2,&ringclock)==0);
            native_adreno_arm_display_watch(hf2,0,hf2,true);
            native_adreno_disarm_display_watch();
            fencemem[0]=p.ring.writePointer();fencemem[1]=hf2;
            CHECK(p.submit.retireCompleted()==0 && spy.calls==3);
            /* Recovery force-wakes an armed watch even if target not reached. */
            uint32_t hf3=0;
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf3,&ringclock)==0);
            native_adreno_arm_display_watch(hf3,0,hf3,true);
            CHECK(spy.calls==3);
            auto restartHook=[](void *,NativeAdrenoRing *r,uint32_t done)->IOReturn { return r->restart(done); };
            NativeAdrenoRecovery recOut={};
            CHECK(p.submit.recover(restartHook,nullptr,&ringclock,&recOut,0)==0);
            CHECK(spy.calls==4);
            /* Lock-free GPU-IRQ watch check: wakes armed surface watch directly from HW ring fence without retireCompleted(). */
            uint32_t hf4=0,lf4=0;
            p.submit.nextPriority(3);CHECK(p.submit.submit(&p.vm,&buffer,1,9,&lf4,&ringclock)==0);
            p.submit.nextPriority(0);CHECK(p.submit.submit(&p.vm,&buffer,1,8,&hf4,&ringclock)==0);
            native_adreno_arm_display_watch(hf4,0,hf4,true);
            p.submit.checkDisplayWatchLockFree();
            CHECK(spy.calls==4);
            fencemem[0]=p.ring.writePointer();fencemem[1]=hf4;
            uint32_t lfDone[2]={0,0},lfEpoch=0;
            CHECK(p.submit.hwRingDoneLockFree(lfDone,&lfEpoch) && lfDone[0]==hf4 && lfEpoch==p.submit.recoveryEpoch());
            p.submit.checkDisplayWatchLockFree();
            CHECK(spy.calls==5);
            /* One-shot: second lock-free check does not double-fire. */
            p.submit.checkDisplayWatchLockFree();
            CHECK(spy.calls==5);
            lowfence[0]=low.writePointer();lowfence[1]=lf4;
            CHECK(p.submit.retireCompleted()==0 && spy.calls==5);
        
        /* M4.9 R2-1: softwareFenceStatus() MUST clamp against ALL job.active entries (NEVER raw HW fence)
         * and expose per-ring retired fences for dual-ring inversion. */
        {
            uint32_t sub = 0, gret = 0, rret[2] = {0, 0};
            CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret));
            CHECK(gret == sub);
            const uint32_t recBefore = p.submit.recoveryEpoch();

            /* Case 1: Active job on r0 with HW fence ALREADY done -> softwareFenceStatus MUST clamp < hfA! */
            uint32_t hfA = 0;
            p.submit.nextPriority(0); CHECK(p.submit.submit(&p.vm, &buffer, 1, 8, &hfA, &ringclock) == 0);
            fencemem[0] = p.ring.writePointer(); fencemem[1] = hfA; /* HW finished, retireCompleted() NOT called yet! */
            CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret));
            CHECK(sub == hfA && gret == hfA - 1 && rret[0] == hfA - 1);

            /* Case 2: Dual-ring inversion: keep r0 HW < hfA BEFORE submitting lfB on r1 so submit() does not retire hfA! */
            fencemem[1] = hfA - 1;
            uint32_t lfB = 0;
            p.submit.nextPriority(3); CHECK(p.submit.submit(&p.vm, &buffer, 1, 9, &lfB, &ringclock) == 0);
            CHECK(lfB == hfA + 1);
            lowfence[0] = low.writePointer(); lowfence[1] = lfB;
            CHECK(p.submit.retireCompleted() == 0);
            CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret));
            CHECK(sub == lfB && gret == hfA - 1 && rret[0] == hfA - 1 && rret[1] == lfB);

            /* Now retire r0 (hfA): both global_retired and ring_retired[0] catch up! */
            fencemem[0] = p.ring.writePointer(); fencemem[1] = hfA;
            CHECK(p.submit.retireCompleted() == 0);
            CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret));
            CHECK(sub == lfB && gret == lfB && rret[0] == hfA && rret[1] == lfB);
            CHECK(p.submit.recoveryEpoch() == recBefore);
            std::puts("PASS M4.9 R2-1 softwareFenceStatus (active-job clamp + dual-ring inversion)");
        }
        }
        native_adreno_register_display_wake(nullptr,nullptr);
        /* Unregistered callback never fires. */
        native_adreno_arm_display_watch(1,0,1,true);
        CHECK(spy.calls==5);
        native_adreno_disarm_display_watch();
        std::puts("PASS M4.8 Component C display fence-watch hooks");
        }
    }
    /* R5 Fix B: Two-phase unlocked completion cache maintenance (strict per-ring order, DMA/cache exclusion, abort cleanup, jobs_-full deferral). */
    {
        Path p; CHECK(exposed(p) == kIOReturnSuccess);
        NativeAdrenoMemory imp, extra, unpinned;
        void *task = reinterpret_cast<void *>(0x99);
        CHECK(imp.importTask(task, 0x40000000, 8192, 36, 16384) == kIOReturnSuccess);
        CHECK(extra.allocate(4096, 36, false, 4096) == kIOReturnSuccess);
        CHECK(unpinned.allocate(4096, 36, false, 4096) == kIOReturnSuccess);
        uint64_t imp_h = 0, extra_h = 0, unpinned_h = 0;
        CHECK(p.vm.map(&imp, 0, 0x804000, 3u, 0u, 2u, &imp_h) == kIOReturnSuccess);
        CHECK(p.vm.map(&unpinned, 0, 0x80c000, 3u, 0u, 2u, &unpinned_h) == kIOReturnSuccess);

        /* Scoped manifest writing imp -> triggers WorkComplete dc civac. */
        NativeAdrenoSubmitManifest mf{};
        mf.has_manifest = true; mf.complete = true; mf.count = 1;
        mf.entries[0] = {imp_h, 0u, 2u, 3u, 0u};
        NativeAdrenoSubmitBuffer sb{p.handle, 0x800000, 64};
        uint32_t f1 = 0;
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f1, &ringclock, &mf) == kIOReturnSuccess && f1 == 1);

        /* Hardware completes fence f1, but defer_submit_acquire=true causes submit() to skip dc civac job. */
        p.submit.setDeferSubmitAcquire(true);
        fencemem[0] = p.ring.writePointer(); fencemem[1] = f1;
        uint32_t f2 = 0;
        NativeAdrenoSubmitManifest mf_ro{};
        mf_ro.has_manifest = true; mf_ro.complete = true; mf_ro.count = 0;
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f2, &ringclock, &mf_ro) == kIOReturnSuccess && f2 == 2);
        CHECK(p.submit.outstanding() == 2); /* f1 deferred because it needs dc civac */

        /* Finding #1: Complete f2 too, then run Phase 1. Strict per-ring ordering MUST NOT retire f2 inline ahead of retiring f1! */
        fencemem[0] = p.ring.writePointer(); fencemem[1] = f2;
        NativeAdrenoSubmit::RetireBatch batch{};
        const size_t phys_before = fixture.physical_calls;
        CHECK(p.submit.beginRetireCompleted(&batch) == kIOReturnSuccess);
        CHECK(batch.inline_retired == 0);     /* f2 MUST stay blocked behind f1 on ring 0! */
        CHECK(batch.more == true);            /* signals fencePass() to run another pass for f2 */
        CHECK(batch.job_count == 1);          /* f1 collected for unlocked acquire */
        CHECK(batch.acquire_count == 1);
        CHECK(batch.acquires[0].vm == &p.vm && batch.acquires[0].vm_handle == imp_h);
        CHECK(batch.acquires[0].memory == &imp && batch.acquires[0].offset == 0 && batch.acquires[0].bytes == 8192);
        CHECK(fixture.physical_calls == phys_before); /* NO dc civac ran during Phase 1! */

        /* Invariants while unlocked in Phase 1.5 (Findings #1, #2): */
        CHECK(p.submit.hasAnyRetiring());
        CHECK(p.submit.hasRetiringFenceAtOrBefore(f1));
        CHECK(p.submit.hasRetiringFenceAtOrBefore(f2)); /* f2 > f1 on same ring MUST report retiring! */
        CHECK(!p.submit.hasRetiringFenceAtOrBefore(f2 + 10)); /* bogus future fence is NOT retiring */
        CHECK(p.submit.fencePending(f1));
        CHECK(p.submit.fencePending(f2));
        uint32_t sub = 0, gret = 0, rret[2] = {};
        CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret) && rret[0] == 0); /* clamped before f1! */
        CHECK(p.vm.unmap(imp_h) == kIOReturnBusy);   /* maint_pins blocks unmap! */
        CHECK(p.submit.wait(f1, &ringclock, 0) == kIOReturnBusy);
        CHECK(p.submit.wait(f2, &ringclock, 0) == kIOReturnBusy); /* wait(f2) refuses while f1 is retiring! */
        CHECK(p.submit.observeFence(f2, &ringclock, 0) == kIOReturnBusy);
        CHECK(p.submit.retireCompleted(false) == kIOReturnSuccess); /* neither f1 nor f2 retires while f1 retiring! */
        CHECK(p.submit.outstanding() == 2);

        /* Findings #2/#101/#104: Any submit() (same-VM or cross-VM, owned or imported, scoped or fallback)
         * MUST return kIOReturnBusy while unlocked dc civac is in flight so cross-VM owned<->imported physical
         * aliases can NEVER run concurrent dc cvac / GPU DMA; runCore() retries via waitRetireIdleLocked(),
         * while BoMap/unpinned ops stay 100% unlocked! */
        uint32_t f_conflict = 0;
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f_conflict, &ringclock, &mf) == kIOReturnBusy);
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f_conflict, &ringclock, nullptr) == kIOReturnBusy);
        NativeAdrenoSubmitManifest mf_ok{};
        mf_ok.has_manifest = true; mf_ok.complete = true; mf_ok.count = 1;
        mf_ok.entries[0] = {unpinned_h, 0u, 1u, 3u, 0u};
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f_conflict, &ringclock, &mf_ok) == kIOReturnBusy);
        {
            NativeAdrenoTablePages tables2;
            ArmSmmu4KLiveArena arena2;
            ArmSmmu4KLiveState state2{};
            ArmSmmu4KLiveVisibility vis2;
            CHECK(NativeAdrenoPrepareSmmuMemory(&tables2, 32, 40, 0x800000, 65536, 0, 16, &arena2, &state2, &vis2) == kIOReturnSuccess);
            state2.detached = 1;
            state2.context_offset = p.state.context_offset;
            ArmSmmu4KContextConfig ctx2 = context;
            ctx2.lower = &arena2.config;
            ctx2.lower_tables = &state2.tables;
            ctx2.asid = 2;
            ctx2.ttbr0_switched = 1;
            NativeAdrenoVmRegion lower2 = {&tables2, &arena2, &state2};
            NativeAdrenoVm vm2;
            vm2.keepStreamsOnFailure();
            CHECK(vm2.attach(&smmuio, &ctx2, &streams, &lower2, nullptr, 32, 1000) == kIOReturnSuccess);
            NativeAdrenoMemory ib2, imp2, own2;
            CHECK(ib2.allocate(4096, 36, false, 4096) == kIOReturnSuccess);
            CHECK(imp2.importTask(task, 0x40000000, 8192, 36, 16384) == kIOReturnSuccess);
            CHECK(own2.allocate(4096, 36, false, 4096) == kIOReturnSuccess);
            uint64_t ib2_h = 0, imp2_h = 0, own2_h = 0;
            CHECK(vm2.map(&ib2, 0, 0x800000, 1u, 0u, 2u, &ib2_h) == kIOReturnSuccess);
            CHECK(vm2.map(&imp2, 0, 0x804000, 3u, 0u, 2u, &imp2_h) == kIOReturnSuccess);
            CHECK(vm2.map(&own2, 0, 0x808000, 3u, 0u, 2u, &own2_h) == kIOReturnSuccess);
            NativeAdrenoSubmitBuffer sb2{ib2_h, 0x800000, 64};
            NativeAdrenoSubmitManifest mf_imp2{};
            mf_imp2.has_manifest = true; mf_imp2.complete = true; mf_imp2.count = 1;
            mf_imp2.entries[0] = {imp2_h, 0u, 2u, 1u, 0u};
            NativeAdrenoSubmitManifest mf_own2{};
            mf_own2.has_manifest = true; mf_own2.complete = true; mf_own2.count = 1;
            mf_own2.entries[0] = {own2_h, 0u, 1u, 3u, 0u};
            uint32_t f_xvm_busy = 0;
            CHECK(p.submit.submit(&vm2, &sb2, 1, 2, &f_xvm_busy, &ringclock, &mf_imp2) == kIOReturnBusy);
            CHECK(p.submit.submit(&vm2, &sb2, 1, 2, &f_xvm_busy, &ringclock, &mf_own2) == kIOReturnBusy);
            CHECK(p.submit.submit(&vm2, &sb2, 1, 2, &f_xvm_busy, &ringclock, nullptr) == kIOReturnBusy);
            CHECK(vm2.unmap(ib2_h) == kIOReturnSuccess);
            CHECK(vm2.unmap(imp2_h) == kIOReturnSuccess);
            CHECK(vm2.unmap(own2_h) == kIOReturnSuccess);
            CHECK(vm2.detach() == kIOReturnSuccess);
        }

        /* Concurrent map causing potential VM growth while unlocked succeeds cleanly. */
        CHECK(p.vm.map(&extra, 0, 0x808000, 1u, 0u, 2u, &extra_h) == kIOReturnSuccess);

        /* Finding #3: Verify abortRetireBatch cleanly unwinds maint_pins & job.retiring without leaking or poisoning! */
        p.submit.abortRetireBatch(batch);
        CHECK(!p.submit.hasAnyRetiring());
        CHECK(!p.submit.hasRetiringFenceAtOrBefore(f1));
        /* Re-run beginRetireCompleted now that f1 is unpinned -> cleanly collects f1 again! */
        CHECK(p.submit.beginRetireCompleted(&batch) == kIOReturnSuccess);
        CHECK(batch.job_count == 1 && batch.acquire_count == 1 && batch.more == true);

        /* Phase 1.5 unlocked acquireDeviceWrites(): */
        batch.acquires[0].status = batch.acquires[0].memory->acquireDeviceWrites(
            batch.acquires[0].offset, batch.acquires[0].bytes, NativeAdrenoPhaseComplete);
        CHECK(batch.acquires[0].status == kIOReturnSuccess);
        CHECK(fixture.physical_calls > phys_before);

        /* Phase 2 finishRetireCompleted(): unpins & releases f1; then second pass retires f2 inline! */
        CHECK(p.submit.finishRetireCompleted(batch) == kIOReturnSuccess);
        CHECK(!p.submit.hasAnyRetiring());
        CHECK(!p.submit.fencePending(f1));
        CHECK(p.submit.outstanding() == 1); /* only f2 remains */
        NativeAdrenoSubmit::RetireBatch batch2{};
        CHECK(p.submit.beginRetireCompleted(&batch2) == kIOReturnSuccess);
        CHECK(batch2.inline_retired == 1 && batch2.job_count == 0 && batch2.acquire_count == 0);
        CHECK(!p.submit.fencePending(f2));
        CHECK(p.submit.softwareFenceStatus(&sub, &gret, rret) && rret[0] == f2);

        /* Immediately after finishRetireCompleted clears retiring, submit() succeeds cleanly! */
        uint32_t f3 = 0;
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f3, &ringclock, &mf_ok) == kIOReturnSuccess && f3 == 3);
        fencemem[0] = p.ring.writePointer(); fencemem[1] = f3;
        CHECK(p.submit.retireCompleted(false) == kIOReturnSuccess);
        CHECK(p.submit.outstanding() == 0);

        /* Finding #5: Fill all 64 jobs_ slots with deferred dc civac jobs (hardware complete), then verify submit()
         * synchronously drains them instead of returning false kIOReturnNoMemory! */
        for (int k = 0; k < 64; ++k) {
            uint32_t fk = 0;
            CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &fk, &ringclock, &mf) == kIOReturnSuccess);
            fencemem[0] = p.ring.writePointer(); fencemem[1] = fk;
        }
        CHECK(p.submit.outstanding() == 64); /* all 64 deferred */
        uint32_t f_overflow = 0;
        CHECK(p.submit.submit(&p.vm, &sb, 1, 1, &f_overflow, &ringclock, &mf_ro) == kIOReturnSuccess);
        CHECK(p.submit.outstanding() == 1); /* drained all 64 deferred jobs and admitted f_overflow! */
        fencemem[0] = p.ring.writePointer(); fencemem[1] = f_overflow;
        CHECK(p.submit.retireCompleted(false) == kIOReturnSuccess);
        CHECK(p.submit.outstanding() == 0);

        CHECK(p.vm.unmap(imp_h) == kIOReturnSuccess);
        CHECK(p.vm.unmap(extra_h) == kIOReturnSuccess);
        CHECK(p.vm.unmap(unpinned_h) == kIOReturnSuccess);
        p.submit.setDeferSubmitAcquire(false);
        std::puts("PASS R5 Fix B: Two-phase unlocked acquire (per-ring ordering, DMA exclusion, abort cleanup, jobs_-full drain)");
    }
    /* Inline Method 5 scoped import submissions: mode=1 (read), mode=2 (DPU scanout write), mode=3 (read+write),
     * conservative duplicate merge, OPT-E1 surfaceFenceProgress, and coalesced retireCompleted(). */
    {
        Path p;CHECK(exposed(p)==kIOReturnSuccess);
        NativeAdrenoMemory s0,s1,s2,s3;
        void *task=reinterpret_cast<void *>(0x77);
        CHECK(s0.importTask(task,0x10000000,4096,40,4096)==kIOReturnSuccess);
        CHECK(s1.importTask(task,0x20000000,4096,40,4096)==kIOReturnSuccess);
        CHECK(s2.importTask(task,0x30000000,4096,40,4096)==kIOReturnSuccess);
        CHECK(s3.importTask(task,0x40000000,4096,40,4096)==kIOReturnSuccess);
        uint64_t h0=0,h1=0,h2=0,h3=0;
        CHECK(p.vm.map(&s0,0,0x804000,3,0,2,&h0)==kIOReturnSuccess &&
            p.vm.map(&s1,0,0x806000,3,0,2,&h1)==kIOReturnSuccess &&
            p.vm.map(&s2,0,0x808000,3,0,2,&h2)==kIOReturnSuccess &&
            p.vm.map(&s3,0,0x80a000,3,0,2,&h3)==kIOReturnSuccess);
        NativeAdrenoSubmitBuffer ib{p.handle,0x800000,4096};
        NativeAdrenoSubmitImport bad0{h0,0},bad4{h0,4};
        uint32_t f1=0,f2=0,f3=0,f4=0,f5=0;
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f1,&ringclock,true,&bad0,1)==kIOReturnBadArgument);
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f1,&ringclock,true,&bad4,1)==kIOReturnBadArgument);
        const NativeAdrenoSubmitImport imp1[3]={{h0,1},{h1,3},{h2,2}},imp2[2]={{h1,3},{h2,2}};
        const unsigned phys0=fixture.physical_calls;
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f1,&ringclock,true,imp1,3)==kIOReturnSuccess);
        CHECK(fixture.physical_calls==phys0+2);   /* s0+s1 published; s2 (mode 2) and s3 skipped */
        CHECK(s2.deviceReferences()==2 && p.vm.unmap(h2)==kIOReturnBusy);
        /* OPT-E1 surfaceFenceProgress matches written s2/s1, skips read-only s0 and untouched s3! */
        NativeAdrenoSurfaceFenceInfo sfi{};
        const uint64_t pa0=s0.spans()[0].physical,pa2=s2.spans()[0].physical,pa3=s3.spans()[0].physical;
        CHECK(p.submit.surfaceFenceProgress(pa2,pa2,pa2,&sfi) && sfi.surf_target[0]==f1 && !(sfi.flags&1u));
        CHECK(p.submit.surfaceFenceProgress(pa0,pa0,pa0,&sfi) && sfi.surf_target[0]==0 && !(sfi.flags&1u));
        CHECK(p.submit.surfaceFenceProgress(pa3,pa3,pa3,&sfi) && sfi.surf_target[0]==0 && !(sfi.flags&1u));
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f2,&ringclock,true,imp2,2)==kIOReturnSuccess);
        CHECK(fixture.physical_calls==phys0+3 && s2.deviceReferences()==3);
        fencemem[1]=f2;
        const unsigned phys_before_retire=fixture.physical_calls;
        CHECK(p.submit.retireCompleted()==kIOReturnSuccess && p.submit.outstanding()==0);
        CHECK(fixture.physical_calls==phys_before_retire+1 && s2.deviceReferences()==1);
        const NativeAdrenoSubmitImport dup22[2]={{h2,2},{h2,2}};
        const unsigned phys_dup22=fixture.physical_calls;
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f3,&ringclock,true,dup22,2)==kIOReturnSuccess);
        CHECK(fixture.physical_calls==phys_dup22 && s2.deviceReferences()==2);
        fencemem[1]=f3;
        CHECK(p.submit.retireCompleted()==kIOReturnSuccess && fixture.physical_calls==phys_dup22 && s2.deviceReferences()==1);
        const NativeAdrenoSubmitImport dup21[2]={{h2,2},{h2,1}};
        const unsigned phys_dup21=fixture.physical_calls;
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f4,&ringclock,true,dup21,2)==kIOReturnSuccess);
        CHECK(fixture.physical_calls==phys_dup21+1 && s2.deviceReferences()==2);
        fencemem[1]=f4;
        CHECK(p.submit.retireCompleted()==kIOReturnSuccess && fixture.physical_calls==phys_dup21+2 && s2.deviceReferences()==1);
        native_adreno_maint_all=1;
        const NativeAdrenoSubmitImport only2[1]={{h2,2}};
        const unsigned phys_all=fixture.physical_calls;
        CHECK(p.submit.submit(&p.vm,&ib,1,0,&f5,&ringclock,true,only2,1)==kIOReturnSuccess);
        CHECK(fixture.physical_calls==phys_all+4);
        fencemem[1]=f5;
        CHECK(p.submit.retireCompleted()==kIOReturnSuccess && fixture.physical_calls==phys_all+8);
        native_adreno_maint_all=0;
        {
            uint32_t wf1=0,wf2=0;
            const NativeAdrenoSubmitImport wimp1[1]={{h0,3}},wimp2[1]={{h2,2}};
            const unsigned phys_submit=fixture.physical_calls;
            CHECK(p.submit.submit(&p.vm,&ib,1,0,&wf1,&ringclock,true,wimp1,1)==kIOReturnSuccess);
            CHECK(p.submit.submit(&p.vm,&ib,1,0,&wf2,&ringclock,true,wimp2,1)==kIOReturnSuccess);
            CHECK(fixture.physical_calls==phys_submit+1 && p.submit.outstanding()==2 &&
                s0.deviceReferences()==2 && s2.deviceReferences()==2);
            fencemem[1]=wf2;
            const unsigned phys_before_retire2=fixture.physical_calls;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.submit.outstanding()==0 && s0.deviceReferences()==1 && s2.deviceReferences()==1);
            CHECK(fixture.physical_calls==phys_before_retire2+1);
        }
        CHECK(p.vm.unmap(h0)==kIOReturnSuccess && p.vm.unmap(h1)==kIOReturnSuccess &&
            p.vm.unmap(h2)==kIOReturnSuccess && p.vm.unmap(h3)==kIOReturnSuccess);
        CHECK(s0.release()==kIOReturnSuccess && s1.release()==kIOReturnSuccess &&
            s2.release()==kIOReturnSuccess && s3.release()==kIOReturnSuccess);
        CHECK(p.submit.detach()==kIOReturnSuccess);
        std::puts("PASS inline scoped import maintenance (modes 1/2/3), OPT-E1 surfaceFenceProgress, and coalesced retireCompleted");
    }
    /* Bounded snapshot() IB scan: a 2 MiB (512K-dword) unmapped multi-span IB1 with SMMU far=0x240 must
     * scan <= 16384 dwords total, prioritize the CP neighborhood window around reached, and obey the
     * 50 ms wall-clock deadline so a hang never freezes the driver lock for minutes. */
    {
        auto setupLarge=[&](Path &p,NativeAdrenoMemory &bigIb,uint64_t &bigHandle,size_t ibBytes) {
            smmuReset();cp=CpPeer{};clock_us=1000000ull;
            std::memset(ringmem,0xef,sizeof(ringmem));std::memset(fencemem,0,sizeof(fencemem));
            CHECK(NativeAdrenoPrepareSmmuMemory(&p.tables,32,40,0x800000,4u<<20,0,1024,&p.arena,&p.state,&p.visibility)==kIOReturnSuccess);
            context=(ArmSmmu4KContextConfig){.lower=&p.arena.config,.lower_tables=&p.state.tables,
                .id0=mmio[0x20/4],.id2=mmio[0x28/4],.asid=1,.coherent_walk=1,
                .stall_on_fault=0,.continue_after_fault=1};
            ArmSmmu4KContextConfig actual=context;
            CHECK(ArmSmmu4KEncodeContext(&actual,&context_image)==ArmSmmu4KSuccess);
            mmio[0x1008/4]=context_image.cbar;mmio[0x1808/4]=context_image.cba2r;
            mmio[CB/4]=context_image.sctlr;mmio[(CB+0x10)/4]=context_image.tcr2;mmio[(CB+0x30)/4]=context_image.tcr;
            std::memcpy(mmio+(CB+0x20)/4,&context_image.ttbr0,8);
            std::memcpy(mmio+(CB+0x28)/4,&context_image.ttbr1,8);
            mmio[(CB+0x38)/4]=context_image.mair0;
            CHECK(ArmSmmu4KAttachStreams(&smmuio,&streams,routes,2,2,&context,&route_result)==ArmSmmu4KSuccess);
            NativeAdrenoVmRegion lower={&p.tables,&p.arena,&p.state};
            CHECK(p.vm.attach(&smmuio,&context,&streams,&lower,nullptr,32,1000)==kIOReturnSuccess);
            CHECK(bigIb.allocateSystem(ibBytes,40,ibBytes,true)==kIOReturnSuccess);
            CHECK(bigIb.mapping()==nullptr);
            CHECK(p.vm.map(&bigIb,0,0x800000,3,0,2,&bigHandle)==kIOReturnSuccess);
            CHECK(p.ring.attach(&ringio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(p.submit.attach(&p.vm,&p.ring)==kIOReturnSuccess);
        };
        /* Case 1: 512K-dword (2 MiB) IB1 stopped at dword 262,144 -> CP window hits IB2 + far=0x240, total <= 16384 dwords. */
        {
            Path p;NativeAdrenoMemory bigIb;uint64_t bigHandle=0;
            constexpr uint32_t kTotalDwords=512u*1024u;
            constexpr uint32_t kReached=262144u;
            setupLarge(p,bigIb,bigHandle,(size_t)kTotalDwords*4u);
            static uint64_t ib2_pa_0=0,ib2_pa_1=0,far_pa=0;
            static uint32_t dram_calls=0;
            dram_calls=0;
            auto spanPhys=[&](uint32_t dword_idx) -> uint64_t {
                const size_t off=(size_t)dword_idx*4u;
                for(size_t j=0;j<bigIb.spanCount();++j) {
                    const auto &sp=bigIb.spans()[j];
                    if(off>=sp.offset && off-sp.offset<sp.bytes)return sp.physical+(off-sp.offset);
                }
                std::abort();
            };
            ib2_pa_0=spanPhys(kReached+10u);
            ib2_pa_1=spanPhys(kReached+11u);
            far_pa=spanPhys(kReached+40u);
            native_adreno_dram_read32=[](uint64_t physical,uint32_t *value) -> int {
                ++dram_calls;
                if(physical==ib2_pa_0)*value=(7u<<28)|(0x3fu<<16)|3u;
                else if(physical==ib2_pa_1)*value=0x00880000u;
                else if(physical==far_pa)*value=0x240u;
                else *value=0u;
                return 0;
            };
            NativeAdrenoSubmitBuffer buffer{bigHandle,0x800000,kTotalDwords*4u};
            uint32_t fence=0;
            CHECK(p.submit.submit(&p.vm,&buffer,1,0,&fence,&ringclock)==kIOReturnSuccess);
            uint32_t ib_rptr=0;
            for(uint32_t ri=0;ri+4<=p.ring.writePointer();++ri) {
                if((ringmem[ri]>>28)==7u && ((ringmem[ri]>>16)&0x7fu)==0x3fu && (ringmem[ri]&0x3fffu)==3u) {
                    ib_rptr=ri+4u;break;
                }
            }
            CHECK(ib_rptr!=0u);
            cp.regs[0x0806]=ib_rptr;                           /* RingRptr: immediately after IB1 packet (CP inside IB1) */
            cp.regs[0x092a]=kTotalDwords-kReached;             /* CP_IB1_REM_SIZE -> reached = 262,144 */
            cp.regs[0x092b]=0x00880000u;                       /* CP_IB2_BASE_LO */
            mmio[(CB+0x58)/4]=0x80000402u;                     /* SMMU fault active */
            mmio[(CB+0x60)/4]=0x240u;                          /* far_low = 0x240, far_high = 0 */
            bool hung=false;
            for(unsigned i=0;i<4 && !hung;++i)CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess);
            native_adreno_dram_read32=nullptr;
            const uint32_t total_scanned=native_adreno_stall_find[12]+native_adreno_stall_fault[31];
            CHECK(hung && total_scanned<=16384u && dram_calls<=16384u+64u);
            CHECK(native_adreno_stall_find[0]>=1u && native_adreno_stall_find[4]==kReached+10u);
            CHECK(native_adreno_stall_fault[0]>=1u && native_adreno_stall_fault[5]==kReached+40u);
            fencemem[1]=fence;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.vm.unmap(bigHandle)==kIOReturnSuccess && bigIb.release()==kIOReturnSuccess);
            CHECK(p.submit.detach()==kIOReturnSuccess);
            std::puts("PASS bounded snapshot scan caps 512K-dword unmapped IB1 at <=16384 dwords and catches CP-window IB2+fault");
        }
        /* Case 2: Slow DRAM reads exceeding 50 ms wall-clock budget abort snapshot scan immediately. */
        {
            Path p;NativeAdrenoMemory bigIb;uint64_t bigHandle=0;
            constexpr uint32_t kTotalDwords=256u*1024u;
            setupLarge(p,bigIb,bigHandle,(size_t)kTotalDwords*4u);
            static uint32_t slow_calls=0;
            slow_calls=0;
            native_adreno_dram_read32=[](uint64_t,uint32_t *value) -> int {
                ++slow_calls;
                clock_us+=60ull;   /* 1024 dwords = 61.44 ms > 50 ms budget */
                *value=0u;
                return 0;
            };
            NativeAdrenoSubmitBuffer buffer{bigHandle,0x800000,kTotalDwords*4u};
            uint32_t fence=0;
            CHECK(p.submit.submit(&p.vm,&buffer,1,0,&fence,&ringclock)==kIOReturnSuccess);
            uint32_t ib_rptr=0;
            for(uint32_t ri=0;ri+4<=p.ring.writePointer();++ri) {
                if((ringmem[ri]>>28)==7u && ((ringmem[ri]>>16)&0x7fu)==0x3fu && (ringmem[ri]&0x3fffu)==3u) {
                    ib_rptr=ri+4u;break;
                }
            }
            CHECK(ib_rptr!=0u);
            cp.regs[0x0806]=ib_rptr;
            cp.regs[0x092a]=kTotalDwords/2u;
            cp.regs[0x092b]=0x00880000u;
            mmio[(CB+0x58)/4]=0x80000402u;
            mmio[(CB+0x60)/4]=0x240u;
            bool hung=false;
            for(unsigned i=0;i<4 && !hung;++i)CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess);
            native_adreno_dram_read32=nullptr;
            const uint32_t total_scanned=native_adreno_stall_find[12]+native_adreno_stall_fault[31];
            CHECK(hung && total_scanned<=2048u && slow_calls<=2048u+64u);
            fencemem[1]=fence;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.vm.unmap(bigHandle)==kIOReturnSuccess && bigIb.release()==kIOReturnSuccess);
            CHECK(p.submit.detach()==kIOReturnSuccess);
            std::puts("PASS bounded snapshot scan enforces 50 ms wall-clock deadline on slow DRAM reads");
        }
    }
    /* SM8550 IFPC + Ring 1 preemption: single OOB window, Ring 0 pseudo-reg restore before 0 -> 1,
     * idle 1 -> 0 return releasing OOB, zero-leak timeout/dead/reset, and forgetVm() preemption serialization. */
    {
        struct OobTracker {
            int depth=0;
            unsigned acquires=0,releases=0;
            bool fail_acquire=false,auto_r0_rptr=true;
            uint32_t seed_wptr_seen=0;
            bool saw_seed_before_stop=false;
        };
        static OobTracker oob;
        auto oobAcq=[](void *ck) -> bool {
            auto &t=*static_cast<OobTracker *>(ck);
            if(t.fail_acquire)return false;
            ++t.depth;++t.acquires;return true;
        };
        auto oobRel=[](void *ck) {
            auto &t=*static_cast<OobTracker *>(ck);
            CHECK(t.depth>0);
            --t.depth;++t.releases;
        };
        auto oobRingWrite=[](void *cookie,uint32_t reg,uint32_t value) -> int {
            const int rc=cwrite(cookie,reg,value);
            if(!rc && reg==0x0807 && oob.auto_r0_rptr) {
                fencemem[0]=value;
                if(oob.depth>0)oob.seed_wptr_seen=value;
            }
            if(!rc && reg==0x08a0 && (value&1u)) {
                CHECK(oob.depth==1);
                if(oob.seed_wptr_seen!=0)oob.saw_seed_before_stop=true;
            }
            return rc;
        };
        /* Case 1: Idle Ring 0 -> Ring 1 submit -> OOB held + Ring 0 pseudo-regs restored BEFORE STOP=1 ->
         * Ring 1 runs with OOB held -> Ring 1 drains -> automatic 1 -> 0 idle return -> OOB released (0 leaks). */
        {
            oob=OobTracker{};
            Path p;CHECK(exposed(p)==kIOReturnSuccess);
            NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            NativeAdrenoRingIo oob_rio{&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr};
            CHECK(p.ring.detach()==kIOReturnSuccess);
            CHECK(p.ring.attach(&oob_rio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==kIOReturnSuccess);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==kIOReturnSuccess &&
                  low.setPreempt(0x500000,0x600000,0x208008)==kIOReturnSuccess);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr,&oob,oobAcq,oobRel};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==kIOReturnSuccess);
            CHECK(oob.depth==0 && oob.acquires==1 && oob.releases==1);   /* attach balanced */
            oob.acquires=0;oob.releases=0;
            auto writeTbl=[](void *,uint64_t)->IOReturn{return kIOReturnSuccess;};
            CHECK(p.submit.setTableSwitching(2,writeTbl,nullptr)==kIOReturnSuccess);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0;
            const uint32_t r0_before=p.ring.writePointer();
            clock_us=100;
            p.submit.nextPriority(1);
            CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==kIOReturnSuccess);
            /* Ring 0 emitted 32-word pseudo-reg restore packet BEFORE STOP=1, all under ONE OOB ref! */
            CHECK(oob.depth==1 && oob.acquires==1 && oob.releases==0 && oob.saw_seed_before_stop);
            CHECK(p.ring.writePointer()==((r0_before+32u)&8191u) && (cp.regs[0x08a0]&1u));
            CHECK(((ringmem[(r0_before+6)&8191]>>16)&0x7fu)==0x56u && ((ringmem[(r0_before+19)&8191]>>16)&0x7fu)==0x55u);
            CHECK(((ringmem[(r0_before+25)&8191]>>16)&0x7fu)==0x65u && ringmem[(r0_before+26)&8191]==0x100u &&
                  ((ringmem[(r0_before+27)&8191]>>16)&0x7fu)==0x6bu);
            /* 0 -> 1 completes: OOB MUST STAY HELD during Ring 1 residency! */
            cp.regs[0x08a0]=0x340;
            CHECK(p.submit.preemptIrq());
            CHECK(oob.depth==1 && oob.acquires==1 && oob.releases==0 && low.current());
            /* Ring 1 job finishes -> wait() triggers automatic idle 1 -> 0 return under SAME OOB ref! */
            lowfence[0]=low.writePointer();lowfence[1]=lf;
            CHECK(p.submit.wait(lf,&ringclock,1000)==kIOReturnSuccess && p.submit.outstanding()==0);
            CHECK((cp.regs[0x08a0]&1u) && oob.depth==1 && oob.acquires==1 && oob.releases==0);
            /* 1 -> 0 completes -> back on Ring 0 -> OOB releases cleanly to 0! */
            cp.regs[0x08a0]=0x340;
            CHECK(p.submit.preemptIrq());
            CHECK(oob.depth==0 && oob.acquires==1 && oob.releases==1 && p.ring.current());
            CHECK(p.submit.detach()==kIOReturnSuccess && oob.depth==0);
        }
        /* Case 2: words the CP has not read yet are waited for again, not written again; OOB stays held meanwhile and is never leaked. */
        for(const unsigned mode:{0u,1u,2u}) {   /* 0: read by the second pass, 1: never read, 2: gpu-recover=0 */
            oob=OobTracker{};oob.auto_r0_rptr=false;
            Path p;CHECK(exposed(p)==kIOReturnSuccess);
            NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            NativeAdrenoRingIo oob_rio{&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr};
            CHECK(p.ring.detach()==kIOReturnSuccess);
            CHECK(p.ring.attach(&oob_rio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208008)==kIOReturnSuccess);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==kIOReturnSuccess &&
                  low.setPreempt(0x500000,0x600000,0x208008)==kIOReturnSuccess);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr,&oob,oobAcq,oobRel};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==kIOReturnSuccess);
            auto writeTbl=[](void *,uint64_t)->IOReturn{return kIOReturnSuccess;};
            CHECK(p.submit.setTableSwitching(2,writeTbl,nullptr)==kIOReturnSuccess);
            static unsigned asked;asked=0;
            p.submit.setSwitchRetry([](void *){++asked;},nullptr);
            if(mode==2)p.submit.setRecoverMode(0);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0;
            const uint32_t before=p.ring.writePointer();
            cp.regs[0x08a0]=0;clock_us=100;
            p.submit.nextPriority(1);
            CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==kIOReturnSuccess);
            if(mode==2) {
                CHECK(p.submit.deadReason()==1 && oob.depth==0 && oob.acquires==oob.releases && asked==0);
                lowfence[1]=lf;CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            } else {
                CHECK(p.submit.deadReason()==0 && oob.depth==1 && asked==1 && !(cp.regs[0x08a0]&1u));
                CHECK(p.ring.writePointer()==((before+32u)&8191u));
                if(mode==0) {
                    fencemem[0]=p.ring.writePointer();clock_us+=2000;
                    CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
                    CHECK(p.ring.writePointer()==((before+32u)&8191u) && (cp.regs[0x08a0]&1u) && p.submit.deadReason()==0);
                    cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && low.current());
                    lowfence[0]=low.writePointer();lowfence[1]=lf;oob.auto_r0_rptr=true;
                    CHECK(p.submit.wait(lf,&ringclock,1000)==kIOReturnSuccess);
                    cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq() && p.ring.current());
                } else {
                    clock_us+=1100000;
                    CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
                    CHECK(p.submit.deadReason()==1 && p.ring.writePointer()==((before+32u)&8191u));
                    lowfence[1]=lf;CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
                }
            }
            CHECK(p.submit.detach()==kIOReturnSuccess && oob.depth==0 && oob.acquires==oob.releases);
        }
        /* Case 2b: a second-ring job the CP never got to, on a board whose restart is unsupported (fuxi, 2026-12-29 t=521 s). */
        for(const unsigned mode:{0u,1u,2u}) {   /* 0: the CP stands idle, 1: it is busy and ends later, 2: busy, gpu-recover without a second look */
            oob=OobTracker{};oob.auto_r0_rptr=false;
            Path p;CHECK(exposed(p)==kIOReturnSuccess);
            NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            NativeAdrenoRingIo oob_rio{&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr};
            CHECK(p.ring.detach()==kIOReturnSuccess);
            CHECK(p.ring.attach(&oob_rio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208008)==kIOReturnSuccess);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==kIOReturnSuccess &&
                  low.setPreempt(0x500000,0x600000,0x208008)==kIOReturnSuccess);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr,&oob,oobAcq,oobRel};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==kIOReturnSuccess);
            auto writeTbl=[](void *,uint64_t)->IOReturn{return kIOReturnSuccess;};
            CHECK(p.submit.setTableSwitching(2,writeTbl,nullptr)==kIOReturnSuccess);
            if(mode==2)p.submit.setRecoverMode(NativeAdrenoRecoverRetrySwitch|NativeAdrenoRecoverIdle);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0,next=0;
            cp.regs[0x08a0]=0;clock_us=100;
            p.submit.nextPriority(1);
            CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==kIOReturnSuccess);
            clock_us+=1100000;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess && p.submit.deadReason()==1);
            const uint32_t at=p.ring.writePointer();
            fencemem[0]=at;cp.regs[0x0806]=at;cp.regs[0x0821]=0;cp.regs[0x0210]=mode?1u<<23:1u;
            bool hung=false;
            CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);
            static unsigned restarts;restarts=0;
            auto unsupported=[](void *,NativeAdrenoRing *,uint32_t)->IOReturn{++restarts;return kIOReturnUnsupported;};
            NativeAdrenoRecovery got{};
            const IOReturn first=p.submit.recover(unsupported,nullptr,&ringclock,&got,0);
            if(mode) {
                CHECK(first!=kIOReturnSuccess && restarts==1 && p.submit.poisoned());
                CHECK(p.submit.submit(&p.vm,&buffer,1,7,&next,&ringclock)!=kIOReturnSuccess);
                cp.regs[0x0210]=1u;clock_us+=900000;
                CHECK(p.submit.hangCheck(&hung)==kIOReturnNotReady && !hung);
                clock_us+=200000;
                if(mode==2) {
                    CHECK(p.submit.hangCheck(&hung)==kIOReturnNotReady && !hung);
                    continue;
                }
                CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && hung);
                CHECK(p.submit.recover(unsupported,nullptr,&ringclock,&got,0)==kIOReturnSuccess);
            } else CHECK(first==kIOReturnSuccess);
            /* The job now sits on the first ring under its own number, and the client goes on. */
            CHECK(restarts==(mode?1u:0u) && !p.submit.poisoned() && got.replayed==1 && !got.guilty && oob.depth==0);
            CHECK(p.ring.lastSubmitted()==lf && p.ring.writePointer()!=at && cp.regs[0x0807]==p.ring.writePointer());
            CHECK(fencemem[1]==lf-1 && p.submit.fencePending(lf));
            fencemem[0]=p.ring.writePointer();fencemem[1]=lf;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess && p.submit.outstanding()==0);
            CHECK(p.submit.submit(&p.vm,&buffer,1,7,&next,&ringclock)==kIOReturnSuccess && next==lf+1);
            /* A write pointer the register lost is given again before the ring is called hung. */
            cp.regs[0x0807]=0;
            for(unsigned k=0;k<4 && cp.regs[0x0807]!=p.ring.writePointer();++k)CHECK(p.submit.hangCheck(&hung)==kIOReturnSuccess && !hung);
            CHECK(cp.regs[0x0807]==p.ring.writePointer());
            fencemem[0]=p.ring.writePointer();fencemem[1]=next;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.submit.detach()==kIOReturnSuccess && oob.depth==0 && oob.acquires==oob.releases);
        }
        {
            oob=OobTracker{};
            Path p;CHECK(exposed(p)==kIOReturnSuccess);
            NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            NativeAdrenoRingIo oob_rio{&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr};
            CHECK(p.ring.detach()==kIOReturnSuccess);
            CHECK(p.ring.attach(&oob_rio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==kIOReturnSuccess);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==kIOReturnSuccess &&
                  low.setPreempt(0x500000,0x600000,0x208008)==kIOReturnSuccess);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr,&oob,oobAcq,oobRel};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==kIOReturnSuccess);
            auto writeTbl=[](void *,uint64_t)->IOReturn{return kIOReturnSuccess;};
            CHECK(p.submit.setTableSwitching(2,writeTbl,nullptr)==kIOReturnSuccess);
            NativeAdrenoSubmitBuffer buffer{p.handle,0x800000,4096};uint32_t lf=0;
            clock_us=100;
            p.submit.nextPriority(1);
            CHECK(p.submit.submit(&p.vm,&buffer,1,7,&lf,&ringclock)==kIOReturnSuccess);
            CHECK(oob.depth==1);
            /* Switch never finishes -> times out at >1 s -> deadReason==2 releases OOB to 0 immediately! */
            clock_us+=1100000;
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.submit.deadReason()==2 && oob.depth==0 && oob.acquires==oob.releases);
            /* Recovery restart also preserves exact 0 OOB balance (no double-release!). */
            NativeAdrenoRecovery recOut{};
            auto restartFn=[](void *,NativeAdrenoRing *r,uint32_t c)->IOReturn{return r->restart(c);};
            CHECK(p.submit.recover(restartFn,nullptr,&ringclock,&recOut,0)==kIOReturnSuccess);
            CHECK(oob.depth==0 && oob.acquires==oob.releases);
            fencemem[1]=lf;CHECK(p.submit.retireCompleted()==kIOReturnSuccess);
            CHECK(p.submit.detach()==kIOReturnSuccess && oob.depth==0 && oob.acquires==oob.releases);
        }
        /* Case 3: forgetVm() waits for preempt_.inFlight() before writing TTBR0 and refuses on stuck switch. */
        {
            oob=OobTracker{};
            Path p;CHECK(exposed(p)==kIOReturnSuccess);
            /* Create a second VM with its own ASID/root on the same SMMU context bank. */
            NativeAdrenoTablePages pTables;ArmSmmu4KLiveArena pArena{};ArmSmmu4KLiveState pState{};ArmSmmu4KLiveVisibility pVis{};
            CHECK(NativeAdrenoPrepareSmmuMemory(&pTables,32,40,0x800000,65536,0,16,&pArena,&pState,&pVis)==kIOReturnSuccess);
            ArmSmmu4KContextConfig pCfg=context;
            pCfg.lower=&pArena.config;pCfg.lower_tables=&pState.tables;pCfg.asid=42;pCfg.ttbr0_switched=1;
            pState.detached=1;pState.context_offset=CB;
            NativeAdrenoVm procVm;procVm.keepStreamsOnFailure();
            NativeAdrenoVmRegion pLower{&pTables,&pArena,&pState};
            CHECK(procVm.attach(&smmuio,&pCfg,&streams,&pLower,nullptr,64,1000)==kIOReturnSuccess);
            uint64_t procHandle=0;
            CHECK(procVm.map(&p.object,0,0x800000,ArmSmmu4KRead,0,2,&procHandle)==kIOReturnSuccess);
            context.ttbr0_switched=1;

            NativeAdrenoRing low;uint32_t lowmem[8192]{},lowfence[1024]{};uint8_t rec[2][64]{},info[2][32]{};
            NativeAdrenoRingIo oob_rio{&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr};
            CHECK(p.ring.detach()==kIOReturnSuccess);
            CHECK(p.ring.attach(&oob_rio,&ringcache,ringmem,sizeof(ringmem),0x100000,fencemem,sizeof(fencemem),0x108000)==kIOReturnSuccess);
            CHECK(low.attachSecondary(&ringio,&ringcache,lowmem,sizeof(lowmem),0x200000,lowfence,sizeof(lowfence),0x208000)==kIOReturnSuccess);
            CHECK(p.ring.setPreempt(0x300000,0x400000,0x108008)==kIOReturnSuccess &&
                  low.setPreempt(0x500000,0x600000,0x208008)==kIOReturnSuccess);
            NativeAdrenoSubmit::PreemptSetup setup{};
            setup.io={&cp,oobRingWrite,cread,cbarrier,nullptr,nullptr,&oob,oobAcq,oobRel};
            setup.pages={{0x300000,0x500000},{0x400000,0x600000},{rec[0],rec[1]},{info[0],info[1]}};
            setup.now=cnow;setup.clock=&cp;setup.mode=2;
            CHECK(p.submit.setPreemption(&p.ring,&low,setup,true)==kIOReturnSuccess);

            struct TblSpy { unsigned calls=0; uint64_t last=0; bool saw_inflight=false; NativeAdrenoSubmit *sub=nullptr; };
            static TblSpy spy; spy={0,0,false,&p.submit};
            auto writeTbl=[](void *ck,uint64_t ttbr0) -> IOReturn {
                auto &s=*static_cast<TblSpy *>(ck);
                ++s.calls;s.last=ttbr0;
                NativeAdrenoPreemptStats st{};uint32_t loaded=0,cntl=0;bool inflight=false;
                CHECK(s.sub->preemptStats(&st,&loaded,&inflight,&cntl));
                if(inflight)s.saw_inflight=true;
                return kIOReturnSuccess;
            };
            CHECK(p.submit.setTableSwitching(2,writeTbl,&spy)==kIOReturnSuccess);
            NativeAdrenoSubmitBuffer buffer{procHandle,0x800000,4096};uint32_t lf=0;
            clock_us=100;
            p.submit.nextPriority(1);
            CHECK(p.submit.submit(&procVm,&buffer,1,7,&lf,&ringclock)==kIOReturnSuccess);
            cp.regs[0x08a0]=0x340;CHECK(p.submit.preemptIrq());
            /* Ring 1 completes procVm job -> retireCompleted triggers idle 1 -> 0 switch (inFlight==true, outstanding==0)! */
            lowfence[0]=low.writePointer();lowfence[1]=lf;
            lowfence[32]=(uint32_t)procVm.ttbr0();lowfence[33]=(uint32_t)(procVm.ttbr0()>>32);
            CHECK(p.submit.retireCompleted()==kIOReturnSuccess && p.submit.outstanding()==0);
            CHECK(cp.regs[0x08a0]&1u);

            /* Subcase 3a: Stuck in-flight preemption causes forgetVm() to timeout WITHOUT touching TTBR0! */
            const NativeAdrenoRingClock stuckClk{&cp,cnow,[](void *) -> int { clock_us+=10; return 0; }};
            CHECK(p.submit.forgetVm(&procVm,&stuckClk,30)==kIOReturnTimeout);
            CHECK(spy.calls==0);

            /* Subcase 3b: Preemption completes during forgetVm() wait -> writeTbl runs ONLY AFTER !inFlight(), and smmu_cpu[] is refreshed! */
            static unsigned ticks=0; ticks=0;
            const NativeAdrenoRingClock drainClk{&cp,cnow,[](void *) -> int {
                clock_us+=10;
                if(++ticks==2)cp.regs[0x08a0]=0x340;
                return 0;
            }};
            CHECK(p.submit.forgetVm(&procVm,&drainClk,1000)==kIOReturnSuccess);
            CHECK(ticks>=2 && spy.calls==1 && !spy.saw_inflight && spy.last==p.vm.ttbr0());
            CHECK(oob.depth==0 && oob.acquires==oob.releases);
            /* Verify smmu_cpu[0] and smmu_cpu[1] now carry default TTBR0, not procVm's freed TTBR0. */
            uint64_t smmu0=0,smmu1=0;
            std::memcpy(&smmu0,info[0]+8,8);std::memcpy(&smmu1,info[1]+8,8);
            CHECK(smmu0==p.vm.ttbr0() && smmu1==p.vm.ttbr0());

            CHECK(procVm.unmap(procHandle)==kIOReturnSuccess && procVm.detach()==kIOReturnSuccess && pTables.release()==kIOReturnSuccess);
            CHECK(p.submit.detach()==kIOReturnSuccess);
        }
        std::puts("PASS SM8550 IFPC single OOB window, Ring 0 pseudo-reg restore, idle 1->0 return, zero-leak error/timeout, and forgetVm preemption serialization");
    }
    std::printf("PASS: 1 execbuf submission with exact IB packet and fence, 8 pre-reference refusals, 1 duplicate-buffer reference case and 1 poisoned-commit retention case over software SMMU/CP peers; 2 write-combine audit cases (trusted, dirty and failed); 1 hangcheck and 1 recovery with replay, 1 usable VM after recovery and 1 failed restart\n");
}
/* Physical-page maintenance (imported BOs): record it; no host page is touched. */
/* Host double: the page attribute change of user BOs has no host equivalent (no host page is touched). */
IOReturn NativeAdrenoSetPagesCacheMode(const NativeAdrenoPhysicalSpan *spans,size_t count,bool){return spans && count?kIOReturnSuccess:kIOReturnBadArgument;}
IOReturn NativeAdrenoReassertWriteCombined(const NativeAdrenoPhysicalSpan *spans,size_t count,uint32_t *reset)
{return spans && count && reset?kIOReturnSuccess:kIOReturnBadArgument;}
IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical,size_t bytes,NativeAdrenoCacheOperation op)
{
    if(!physical || !bytes || ((physical|bytes)&4095) || op>NativeAdrenoInvalidate)std::abort();
    ++fixture.physical_calls;fixture.physical_bytes+=bytes;return kIOReturnSuccess;
}

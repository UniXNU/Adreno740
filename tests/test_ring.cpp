/* SPDX-License-Identifier: MIT */
/* Real ring/fence code over a software CP register peer. No GPU access. */
#include "XnuMemoryFixture.h"
#include "NativeAdrenoRing.h"
#include <cstdio>
#include <cstring>
#include <vector>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
struct Peer {
    std::vector<uint32_t> regs;
    std::vector<std::pair<uint32_t,uint32_t>> writes;
    unsigned read_calls=0,publish=0,acquire=0,barriers=0;
    unsigned fail_write=0,fail_read=0,fail_barrier=0,fail_publish=0,fail_acquire=0;
    bool log_order=false,auto_rptr_fence0=false;std::vector<const char *> order;
    Peer():regs(0x10000,0){}
};
static Peer peer;
static uint64_t clock_us=0;
static uint32_t fence[1024];
static int write32(void *cookie,uint32_t reg,uint32_t value)
{
    CHECK(cookie==&peer && reg<peer.regs.size());
    if(peer.writes.size()+1==peer.fail_write)return 1;
    peer.regs[reg]=value;peer.writes.emplace_back(reg,value);
    if(reg==0x0807 && peer.auto_rptr_fence0)fence[0]=value;
    if(peer.log_order)peer.order.push_back("write");
    return 0;
}
static int read32(void *cookie,uint32_t reg,uint32_t *value)
{
    CHECK(cookie==&peer && value && reg<peer.regs.size());++peer.read_calls;
    if(peer.read_calls==peer.fail_read)return 1;
    *value=peer.regs[reg];return 0;
}
static int barrier(void *cookie){CHECK(cookie==&peer);++peer.barriers;
    if(peer.barriers==peer.fail_barrier)return 1;
    if(peer.log_order)peer.order.push_back("barrier");return 0;}
static int publish(void *cookie,const volatile uint32_t *words,size_t bytes)
{
    CHECK(cookie==&peer && words && (bytes==32768 || bytes==4096));++peer.publish;
    if(peer.log_order)peer.order.push_back("publish");
    return peer.publish==peer.fail_publish;
}
static int acquire(void *cookie,volatile uint32_t *words,size_t bytes)
{
    CHECK(cookie==&peer && words && bytes==4096);++peer.acquire;
    return peer.acquire==peer.fail_acquire;
}
static uint64_t now(void *cookie){CHECK(cookie==&peer);return clock_us;}
static int idle(void *cookie){CHECK(cookie==&peer);clock_us+=1000;return 0;}
static uint32_t ring[8192];
static NativeAdrenoRingIo io{&peer,write32,read32,barrier,nullptr,nullptr};
/* The GMU's AHB fence: the next `dropped` WPTR writes are flagged as dropped; a clear resets the flag. */
static unsigned dropped=0,fence_reads=0,fence_clears=0;static bool flagged=false;
static int fence_status(void *cookie,int clear,uint32_t *status)
{
    CHECK(cookie==&peer && status);
    if(clear){++fence_clears;flagged=false;return 0;}
    ++fence_reads;
    if(!flagged && dropped){--dropped;flagged=true;}
    *status=flagged?1u:0u;
    if(flagged && !dropped)flagged=false;   /* the next read after the last drop sees the write land */
    return 0;
}
static NativeAdrenoRingCache cache{&peer,publish,acquire};
static NativeAdrenoRingClock clock_{&peer,now,idle};
static void reset(void)
{
    peer=Peer{};clock_us=0;
    for(auto &v:ring)v=0xdeadbeef;
    for(auto &v:fence)v=0xa5a5a5a5;
}
static int attach(NativeAdrenoRing &r)
{return r.attach(&io,&cache,ring,sizeof(ring),0x100000,fence,sizeof(fence),0x108000);}
int main()
{
    /* Exact register programming and one complete submission. */
    {
        reset();NativeAdrenoRing r;
        CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t expected[][2]={
            {0x0800,0x100000},{0x0801,0},{0x0802,(12u)|(2u<<8)},
            {0x0804,0x108000},{0x0805,0},{0x0807,0},{0x0885,0}};
        CHECK(peer.writes.size()==sizeof(expected)/sizeof(expected[0]));
        for(size_t i=0;i<peer.writes.size();++i)
            CHECK(peer.writes[i].first==expected[i][0] && peer.writes[i].second==expected[i][1]);
        CHECK(peer.read_calls==1 && r.readPointer()==0 && r.outstanding()==0);
        const uint32_t words[4]={0x11111111,0x22222222,0x33333333,0x44444444};
        uint32_t end=0;
        peer.log_order=true;
        CHECK(r.submitFramed(words,4,&end)==kIOReturnSuccess && end==1 && r.outstanding()==1);
        CHECK(peer.writes.back().first==0x0807 && peer.writes.back().second==48);
        /* a7xx_submit() framing: both threads + IFPC off FIRST (before context reset/SMMU/flush), then BR sync,
         * BR-only GPU cache flush/invalidate (CACHE_FLUSH7, CACHE_INVALIDATE7, CP_WAIT_FOR_IDLE), both threads for
         * the user words, then the fence epilogue. */
        auto op=[](uint32_t header) {return (header>>28)==7u?(header>>16)&0x7fu:0xffu;};
        CHECK(op(ring[0])==0x17 && ring[1]==3 && op(ring[2])==0x65 && ring[3]==0x101);
        CHECK(op(ring[4])==0x17 && ring[5]==0x80000001u);
        CHECK(op(ring[6])==0x46 && ring[7]==0x32 && op(ring[8])==0x46 && ring[9]==0x33 && op(ring[10])==0x26 && (ring[10]&0x3fffu)==0);
        CHECK(op(ring[11])==0x17 && ring[12]==3);
        for(unsigned i=0;i<4;++i)CHECK(ring[13+i]==words[i]);
        CHECK((ring[17]>>8&0x3ffffu)==0x885 && (ring[17]&0x3fu)==1 && ring[18]==1);
        CHECK(op(ring[19])==0x17 && ring[20]==1 && op(ring[21])==0x46 && ring[22]==0x18 && op(ring[23])==0x46 && ring[24]==0x19);
        CHECK(op(ring[25])==0x17 && ring[26]==2);
        CHECK(op(ring[27])==0x46 && ring[28]==(0x31u|(1u<<27)) && ring[29]==0x10800c && ring[30]==0 && ring[31]==1);   /* BV timestamp */
        CHECK(op(ring[32])==0x17 && ring[33]==1);
        CHECK(op(ring[34])==0x14 && ring[35]==0 && ring[36]==0x10800c && ring[37]==0 && ring[38]==1);   /* BR waits for BV */
        CHECK(op(ring[39])==0x46 && ring[40]==(0x31u|(1u<<27)|(1u<<31)));
        CHECK(ring[41]==0x108004 && ring[42]==0 && ring[43]==1);   /* msm_rbmemptrs.fence, where wait() reads */
        CHECK(op(ring[44])==0x17 && ring[45]==3 && op(ring[46])==0x65 && ring[47]==0x100);
        CHECK(peer.publish==1);
        /* Cache publication precedes the barrier, which precedes WPTR. */
        CHECK(peer.order.size()==3 && !std::strcmp(peer.order[0],"publish") &&
            !std::strcmp(peer.order[1],"barrier") && !std::strcmp(peer.order[2],"write"));
        uint32_t observed=0;
        CHECK(r.wait(1,&clock_,5000,&observed)==NativeAdrenoRingFenceTimeout && !observed);
        fence[1]=1;
        CHECK(r.wait(1,&clock_,5000,&observed)==NativeAdrenoRingFenceComplete &&
            observed==1 && r.outstanding()==0 && r.completedFence()==1);
        CHECK(r.wait(2,&clock_,5000,&observed)==NativeAdrenoRingFenceArgument);
        CHECK(r.detach()==kIOReturnSuccess);
    }
    /* Timeline stamps: the CP's always-on counter is read into the fence page before the user words and after them, and read back by fence. */
    {
        reset();NativeAdrenoRing r;
        CHECK(attach(r)==kIOReturnSuccess);
        r.setTimeline(true);
        const uint32_t words[4]={0x11111111,0x22222222,0x33333333,0x44444444};
        uint32_t end=0;
        CHECK(r.submitFramed(words,4,&end)==kIOReturnSuccess && end==1);
        CHECK(peer.writes.back().first==0x0807 && peer.writes.back().second==48+8);
        auto op=[](uint32_t header) {return (header>>28)==7u?(header>>16)&0x7fu:0xffu;};
        CHECK(op(ring[0])==0x17 && ring[1]==3 && op(ring[2])==0x65 && ring[3]==0x101);
        CHECK(op(ring[10])==0x26 && op(ring[11])==0x3e && ring[12]==(0x980u|(2u<<18)|(1u<<30)) && ring[13]==0x108000u+512+16 && ring[14]==0);
        CHECK(op(ring[15])==0x17 && ring[16]==3);
        for(unsigned i=0;i<4;++i)CHECK(ring[17+i]==words[i]);
        CHECK(op(ring[23])==0x17 && ring[24]==1 && op(ring[25])==0x3e && ring[26]==(0x980u|(2u<<18)|(1u<<30)) && ring[27]==0x108000u+512+16+8 && ring[28]==0);
        CHECK(op(ring[29])==0x46 && ring[30]==0x18);
        uint64_t start=0,stop=0;
        fence[132]=1000;fence[133]=0;fence[134]=1700;fence[135]=0;
        CHECK(r.timeline(1,&start,&stop)==31 && start==1000 && stop==1700);
        fence[134]=0;fence[135]=0;
        CHECK(r.timeline(1,&start,&stop)==31 && start==1000 && stop==0);
        NativeAdrenoRing off;
        CHECK(attach(off)==kIOReturnSuccess && off.timeline(1,&start,&stop)==5);
    }
    /* A requested context reset puts a6xx_set_pagetable()'s A7XX context entry into the next framed prologue, once. */
    {
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t words[1]={0x11111111};
        uint32_t end=0;
        r.requestContextReset();
        CHECK(r.submitFramed(words,1,&end)==kIOReturnSuccess && end==1);
        CHECK(peer.writes.back().first==0x0807 && peer.writes.back().second==13+26+1+31);
        auto op=[](uint32_t header) {return (header>>28)==7u?(header>>16)&0x7fu:0xffu;};
        CHECK(op(ring[0])==0x17 && ring[1]==3 && op(ring[2])==0x65 && ring[3]==0x101);
        CHECK(op(ring[4])==0x17 && ring[5]==0x80000001u);
        CHECK(op(ring[6])==0x14 && ring[7]==0 && ring[8]==0x108004 && ring[9]==0 && ring[10]==0);   /* wait for the last fence */
        CHECK(op(ring[11])==0x17 && ring[12]==0x80000003u && op(ring[13])==0x1f && ring[14]==0xf);
        CHECK(op(ring[15])==0x17 && ring[16]==0x80000003u && op(ring[17])==0x46 && ring[18]==0x26);
        CHECK(op(ring[19])==0x17 && ring[20]==0x80000001u && (ring[21]>>8&0x3ffffu)==0x50e && ring[22]==1);
        CHECK(op(ring[23])==0x46 && ring[24]==0x31);
        CHECK(op(ring[25])==0x3c && ring[26]==3 && ring[27]==0x50f && ring[28]==0 && ring[29]==1 && ring[30]==1 && ring[31]==0);
        CHECK(op(ring[32])==0x46 && ring[33]==0x32 && op(ring[34])==0x46 && ring[35]==0x33 && op(ring[36])==0x26);
        CHECK(op(ring[37])==0x17 && ring[38]==3 && ring[39]==words[0]);
        fence[1]=1;
        CHECK(r.submitFramed(words,1,&end)==kIOReturnSuccess && end==2);
        CHECK(peer.writes.back().second==71+13+1+31 && op(ring[71+0])==0x17 && ring[71+3]==0x101 && op(ring[71+6])==0x46 && op(ring[71+11])==0x17 && ring[71+12]==3);
    }
    /* A change of submitting client is a context switch: the next framed prologue carries the context entry, the same client's
     * next one does not. */
    {
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t words[1]={0x11111111};
        uint32_t end=0;
        r.useContext(1);
        CHECK(r.submitFramed(words,1,&end)==kIOReturnSuccess && peer.writes.back().second==13+26+1+31);
        fence[1]=1;r.useContext(1);
        CHECK(r.submitFramed(words,1,&end)==kIOReturnSuccess && peer.writes.back().second==71+13+1+31);
        fence[1]=2;r.useContext(2);
        CHECK(r.submitFramed(words,1,&end)==kIOReturnSuccess && peer.writes.back().second==116+13+26+1+31);
    }
    /* WPTR is a fenced write: a dropped write is given again until the GMU reports it landed. */
    {
        reset();NativeAdrenoRing r;
        NativeAdrenoRingIo fenced=io;fenced.fence_cookie=&peer;fenced.fence_status=fence_status;
        CHECK(r.attach(&fenced,&cache,ring,sizeof(ring),0x100000,fence,sizeof(fence),0x108000)==kIOReturnSuccess);
        const uint32_t one[1]={0xabc};uint32_t end=0;
        size_t before=0;for(auto &w:peer.writes)before+=w.first==0x0807;
        dropped=3;fence_reads=0;
        CHECK(r.submit(one,1,&end)==kIOReturnSuccess);
        size_t after=0;for(auto &w:peer.writes)after+=w.first==0x0807;
        CHECK(after-before==4 && fence_clears==3 && fence_reads==4);   /* the first write and three repeats */
        dropped=0;CHECK(r.kick()==kIOReturnSuccess);
    }
    /* Wrap-around emission keeps packets contiguous modulo the ring. */
    {
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t big[1]={0xabc};
        uint32_t end=0;
        CHECK(r.submit(big,1,&end)==kIOReturnSuccess);
        CHECK(r.submit(nullptr,0,&end)==kIOReturnBadArgument);
        /* Re-attach is refused while the object is live. */
        CHECK(attach(r)==kIOReturnBusy);
        CHECK(r.detach()==kIOReturnBusy); /* one unobserved submission */
    }
    {
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        uint32_t words[sizeof(ring)/4-57];
        for(auto &w:words)w=0x5a5a5a5a;
        uint32_t end=0;
        CHECK(r.submitFramed(words,sizeof(words)/sizeof(words[0]),&end)==kIOReturnSuccess);
        /* Consume the whole submission, then a second one wraps past the end. */
        CHECK(end==1 && peer.writes.back().second==8179);
        peer.regs[0x0806]=8179;
        CHECK(r.submitFramed(words,4,&end)==kIOReturnSuccess);
        CHECK(peer.writes.back().first==0x0807 && peer.writes.back().second==35);
        CHECK(ring[8179]>=0x70000000u && ring[8182]==0x101 && ring[8191]==3);
        CHECK(ring[0]==words[0] && ring[1]==words[1] && ring[2]==words[2] && ring[3]==words[3]);
        CHECK((ring[4]>>8&0x3ffffu)==0x885 && ring[5]==2);
        CHECK(ring[28]==0x108004 && ring[30]==2 && ring[34]==0x100);
        CHECK(r.detach()==kIOReturnBusy); /* unobserved submissions */
    }
    /* Argument refusals never touch registers or memory. */
    {
        reset();NativeAdrenoRing r;
        CHECK(r.attach(nullptr,&cache,ring,sizeof(ring),0x100000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,nullptr,ring,sizeof(ring),0x100000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,nullptr,sizeof(ring),0x100000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,ring,4096,0x100000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,ring,16384+4096,0x100000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,ring,sizeof(ring),0x104000,fence,sizeof(fence),0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,ring,sizeof(ring),0x100000,fence,32,0x108000)==kIOReturnBadArgument);
        CHECK(r.attach(&io,&cache,ring,sizeof(ring),0x100000,fence,sizeof(fence),0x108004)==kIOReturnBadArgument);
        CHECK(peer.writes.empty() && peer.read_calls==0);
        CHECK(r.submit(nullptr,1,nullptr)==kIOReturnBadArgument);
        uint32_t end=0;CHECK(r.submit(nullptr,1,&end)==kIOReturnNotReady);
        CHECK(r.detach()==kIOReturnNotReady);
        CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t one=1;
        CHECK(r.submit(nullptr,1,&end)==kIOReturnBadArgument);
        CHECK(r.submit(&one,0,&end)==kIOReturnBadArgument);
        uint32_t huge[sizeof(ring)/4];CHECK(r.submit(huge,sizeof(huge)/sizeof(huge[0]),&end)==kIOReturnNoResources);
        CHECK(r.submit(&one,1,&end)==kIOReturnSuccess && end==1);
        CHECK(r.detach()==kIOReturnBusy);
        fence[1]=1;uint32_t observed=0;
        CHECK(r.wait(1,&clock_,1000,&observed)==NativeAdrenoRingFenceComplete);
        CHECK(r.detach()==kIOReturnSuccess);
    }
    /* Every attach register-write failure leaves the ring unusable and owned. */
    {
        unsigned cases=0;
        for(unsigned failure=1;failure<=7;++failure) {
            reset();NativeAdrenoRing r;peer.fail_write=failure;
            CHECK(attach(r)==kIOReturnIOError && r.poisoned());
            CHECK(r.detach()==kIOReturnBusy);
            uint32_t end=0;CHECK(r.submit(&failure,1,&end)==kIOReturnNotReady);
            CHECK(peer.writes.size()+1==failure);
            ++cases;
        }
        reset();NativeAdrenoRing broken;peer.fail_read=1;
        CHECK(attach(broken)==kIOReturnIOError && broken.poisoned() && broken.detach()==kIOReturnBusy);++cases;
        /* Publication, barrier and WPTR failures poison after partial commit. */
        for(unsigned kind=0;kind<3;++kind) {
            reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
            if(kind==0)peer.fail_publish=1;
            if(kind==1)peer.fail_barrier=1;
            if(kind==2)peer.fail_write=peer.writes.size()+1;
            const uint32_t one=0x1234;uint32_t end=0;
            CHECK(r.submit(&one,1,&end)==kIOReturnIOError && !end && r.poisoned());
            CHECK(r.outstanding()==0 && r.detach()==kIOReturnBusy);
            CHECK(fence[1]==0); /* never completed */
            ++cases;
        }
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        const uint32_t one=1;uint32_t end=0;
        CHECK(r.submit(&one,1,&end)==kIOReturnSuccess);
        peer.fail_acquire=peer.acquire+1;
        uint32_t observed=0;
        CHECK(r.wait(1,&clock_,10,&observed)==NativeAdrenoRingFencePoisoned && r.poisoned());++cases;
        std::printf("PASS: 1 exact ring programming and submission, 1 wrap submission, 1 refused re-attach, 7 write/1 read attach failures and 4 post-commit poison cases over a software CP register peer (%u failure cases)\n",
            cases);
    }
    {
        reset();NativeAdrenoRing r;CHECK(attach(r)==kIOReturnSuccess);
        CHECK(r.setPreempt(0x200000,0x300000,0x108008)==kIOReturnSuccess);
        CHECK((fence[16]>>16&127)==0x21 && fence[17]==0x050e && fence[18]==0 && fence[19]==1);
        CHECK((fence[20]>>16&127)==0x3c && fence[21]==3 && fence[22]==0x050f && fence[24]==1 && fence[25]==1);
        CHECK(r.resetExecutedTable(0x1234000010000000ull)==kIOReturnSuccess);
        uint64_t table=0;CHECK(r.executedTable(&table)==kIOReturnSuccess && table==0x1234000010000000ull);
        r.useTable(0x5678000020000000ull);r.useContext(42);
        const uint32_t nop=0x70100000;uint32_t end=0;
        CHECK(r.submitFramed(&nop,1,&end)==kIOReturnSuccess);
        auto op=[](uint32_t header) {return (header>>28)==7u?(header>>16)&0x7fu:0xffu;};
        bool update=false,snapshot=false,amble=false;
        int yield_at=-1,marker_end_at=-1;
        for(size_t i=0;i<r.writePointer();++i) {
            const auto h=ring[i];if(h>>28!=7)continue;
            if((h>>16&127)==0x53) {CHECK(ring[i+1]==0x20000000 && ring[i+2]==0x56780000);update=true;}
            if((h>>16&127)==0x3d) {CHECK(update && ring[i+1]==0x108080 && ring[i+3]==0x20000000 && ring[i+4]==0x56780000);snapshot=true;}
            if((h>>16&127)==0x55) {CHECK(ring[i+1]==0x108040 && ring[i+3]==(11|(3<<20)));amble=true;}
            if((h>>16&127)==0x6b) yield_at=(int)i;
            if((h>>16&127)==0x65 && i+1<r.writePointer() && ring[i+1]==0x100u) marker_end_at=(int)i;
        }
        CHECK(update && snapshot && amble);
        /* Upstream Linux a6xx_gpu.c:630-635 order: CP_SET_MARKER(0x100) MUST strictly precede CP_CONTEXT_SWITCH_YIELD (0x6b). */
        CHECK(marker_end_at>0 && yield_at==marker_end_at+2);
        CHECK(r.executedTable(&table)==kIOReturnSuccess && table==0x1234000010000000ull); // CPU queued, GPU has not executed
        fence[32]=0x20000000;fence[33]=0x56780000;
        CHECK(r.executedTable(&table)==kIOReturnSuccess && table==0x5678000020000000ull);
        /* nudgePreemptYield emits CP_SET_MARKER(0x100) strictly BEFORE CP_CONTEXT_SWITCH_YIELD (0x6b). */
        const uint32_t nudge_start=r.writePointer();
        fence[0]=nudge_start;
        CHECK(r.nudgePreemptYield(nudge_start)==kIOReturnSuccess && r.writePointer()==((nudge_start+32u)&8191u));
        CHECK(op(ring[(nudge_start+23)&8191])==0x65 && ring[(nudge_start+24)&8191]==0x101u);
        CHECK(op(ring[(nudge_start+25)&8191])==0x65 && ring[(nudge_start+26)&8191]==0x100u);
        CHECK(op(ring[(nudge_start+27)&8191])==0x6b && ring[(nudge_start+28)&8191]==0u &&
              ring[(nudge_start+29)&8191]==0u && ring[(nudge_start+30)&8191]==1u && ring[(nudge_start+31)&8191]==0u);
        /* restorePreemptState emits PSEUDO_REG + SET_AMBLE + MARKER(0x100) before YIELD and polls RPTR == end. */
        const uint32_t seed_start=r.writePointer();
        fence[0]=seed_start;
        /* Case A: static clock + stuck RPTR times out cleanly without hanging. */
        CHECK(r.restorePreemptState(now,&peer,5)==kIOReturnTimeout);
        const uint32_t seed_end=(seed_start+32u)&8191u;
        CHECK(r.writePointer()==seed_end && peer.regs[0x0807]==seed_end);
        CHECK(op(ring[(seed_start+0)&8191])==0x17 && ring[(seed_start+1)&8191]==3u);
        CHECK(op(ring[(seed_start+2)&8191])==0x65 && ring[(seed_start+3)&8191]==0x101u);
        CHECK(op(ring[(seed_start+4)&8191])==0x17 && ring[(seed_start+5)&8191]==0x80000001u);
        CHECK(op(ring[(seed_start+6)&8191])==0x56 && ring[(seed_start+10)&8191]==1u &&
              ring[(seed_start+11)&8191]==0x200000u && ring[(seed_start+12)&8191]==0u);
        CHECK(op(ring[(seed_start+19)&8191])==0x55 && ring[(seed_start+20)&8191]==0x108040u &&
              ring[(seed_start+22)&8191]==(11u|(3u<<20)));
        CHECK(op(ring[(seed_start+23)&8191])==0x17 && ring[(seed_start+24)&8191]==3u);
        CHECK(op(ring[(seed_start+25)&8191])==0x65 && ring[(seed_start+26)&8191]==0x100u);
        CHECK(op(ring[(seed_start+27)&8191])==0x6b && ring[(seed_start+30)&8191]==1u);
        /* Case B: CP_RB_RPTR (0x0806) advancing to end succeeds even if shadow fence[0] lags (non-8-aligned end). */
        const uint32_t seed2_start=r.writePointer();
        fence[0]=seed2_start;
        peer.regs[0x0806]=(seed2_start+32u)&8191u;
        CHECK(r.restorePreemptState(now,&peer,10)==kIOReturnSuccess);
        /* Case C: fence[0] shadow advancing to end after WPTR write succeeds too. */
        const uint32_t seed3_start=r.writePointer();
        fence[0]=seed3_start;
        peer.regs[0x0806]=0;
        peer.auto_rptr_fence0=true;
        CHECK(r.restorePreemptState(now,&peer,10)==kIOReturnSuccess);
        peer.auto_rptr_fence0=false;

        r.setCurrent(false);peer.regs[0x0806]=8191;fence[0]=r.writePointer();
        const unsigned reads=peer.read_calls;
        CHECK(r.submitFramed(&nop,1,&end)==kIOReturnSuccess && peer.read_calls==reads);
        CHECK(r.restart(2)==kIOReturnSuccess && (fence[16]>>16&127)==0x21);
        std::puts("PASS preemption postamble, MARKER(0x100)-before-YIELD, restorePreemptState, executed table snapshot, inactive-ring read pointer and restart");
    }
    {
        /* Optional bounded spin before clock->idle(): default 0 preserves immediate idle(). */
        NativeAdrenoRing r;peer=Peer{};uint32_t ring[8192]={};uint32_t local_fence[1024]={};uint32_t seq=0;
        CHECK(r.spinUs()==0);
        r.setSpinUs(9999);CHECK(r.spinUs()==2000);
        r.setSpinUs(0);CHECK(r.spinUs()==0);
        const NativeAdrenoRingIo io{&peer,write32,read32,barrier,nullptr,nullptr};
        const NativeAdrenoRingCache cache{&peer,publish,acquire};
        CHECK(r.attach(&io,&cache,ring,sizeof(ring),0x200000,local_fence,sizeof(local_fence),0x300000)==kIOReturnSuccess);
        const uint32_t nop=0x70000000u;
        CHECK(r.submit(&nop,1,&seq)==kIOReturnSuccess);

        struct SpinCtx {uint64_t t;uint32_t *fence;uint32_t target;unsigned idles;uint64_t complete_at;};
        auto spin_now=[](void *c)->uint64_t{auto *s=static_cast<SpinCtx *>(c);s->t+=10;if(s->complete_at && s->t>=s->complete_at)s->fence[1]=s->target;return s->t;};
        auto spin_idle=[](void *c)->int{auto *s=static_cast<SpinCtx *>(c);++s->idles;s->t+=100;return 0;};

        /* Default (spin_us=0) immediately invokes idle(). */
        SpinCtx c0{0,local_fence,seq,0,0};
        const NativeAdrenoRingClock clk0{&c0,spin_now,spin_idle};
        CHECK(r.wait(seq,&clk0,50,nullptr)==NativeAdrenoRingFenceTimeout && c0.idles==1);

        /* Spin window (50 us) absorbs early completion with zero idle() calls. */
        r.setSpinUs(50);
        SpinCtx c1{0,local_fence,seq,0,30};
        const NativeAdrenoRingClock clk1{&c1,spin_now,spin_idle};
        CHECK(r.wait(seq,&clk1,200,nullptr)==NativeAdrenoRingFenceComplete && c1.idles==0);

        /* Spin window falls through to idle() and still respects timeout_us. */
        local_fence[1]=0;
        CHECK(r.submit(&nop,1,&seq)==kIOReturnSuccess);
        SpinCtx c2{0,local_fence,seq,0,0};
        const NativeAdrenoRingClock clk2{&c2,spin_now,spin_idle};
        CHECK(r.wait(seq,&clk2,100,nullptr)==NativeAdrenoRingFenceTimeout && c2.idles==1);

        /* spin_us > timeout_us caps spinning at timeout_us and times out with zero idle() calls. */
        r.setSpinUs(200);
        SpinCtx c3{0,local_fence,seq,0,0};
        const NativeAdrenoRingClock clk3{&c3,spin_now,spin_idle};
        CHECK(r.wait(seq,&clk3,50,nullptr)==NativeAdrenoRingFenceTimeout && c3.idles==0 && c3.t>=60);

        /* timeout_us == 0 never spins or invokes idle(). */
        SpinCtx c4{0,local_fence,seq,0,0};
        const NativeAdrenoRingClock clk4{&c4,spin_now,spin_idle};
        CHECK(r.wait(seq,&clk4,0,nullptr)==NativeAdrenoRingFenceTimeout && c4.idles==0 && c4.t==20);
        std::puts("PASS optional fence spin wait (default off, clamp, early completion, idle fallback, timeout cap)");
    }

}

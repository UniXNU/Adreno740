// SPDX-License-Identifier: MIT
#include "NativeAdrenoPreempt.h"
#include <cassert>
#include <cstdio>
#include <vector>
extern "C" volatile uint32_t native_adreno_diag;
struct Peer {
    uint32_t cntl=0;
    uint64_t now=0;
    bool fail=false,fail_barrier=false,fail_oob=false,enforce_oob=false;
    int oob_depth=0;
    unsigned oob_acquires=0,oob_releases=0,gx_reads=0,gx_writes=0;
    std::vector<uint32_t> order;
};
static bool oobAcquire(void *v)
{
    auto &p=*(Peer*)v;
    if(p.fail_oob)return false;
    ++p.oob_depth;++p.oob_acquires;
    p.order.push_back(0x1111);
    return true;
}
static void oobRelease(void *v)
{
    auto &p=*(Peer*)v;
    assert(p.oob_depth>0);
    --p.oob_depth;++p.oob_releases;
    p.order.push_back(0x2222);
}
static int write(void *v,uint32_t r,uint32_t n)
{
    auto &p=*(Peer*)v;
    if(p.enforce_oob)assert(p.oob_depth>0);
    ++p.gx_writes;
    p.order.push_back(r);
    if(p.fail)return 1;
    if(r==0x08a0)p.cntl=n;
    return 0;
}
static int read(void *v,uint32_t r,uint32_t *n)
{
    auto &p=*(Peer*)v;
    if(p.enforce_oob)assert(p.oob_depth>0);
    ++p.gx_reads;
    *n=r==0x08a0?p.cntl:0;
    return 0;
}
static int barrier(void *v) {return ((Peer*)v)->fail_barrier?1:0;}
static int gmu(void *v,uint32_t,uint32_t n) {((Peer*)v)->order.push_back(n?0xaabb:0xccdd);return 0;}
static uint64_t now(void *v) {return ((Peer*)v)->now;}
int main() {
 /* 1. Zero-regression 6-arg aggregate initialization (UniXNU-sheng style, OOB hooks defaulted to nullptr). */
 {
  Peer p;NativeAdrenoPreempt a;NativeAdrenoPreemptIo io{&p,write,read,barrier,&p,gmu};
  assert(!a.hasOob() && !a.oobHeld());
  uint8_t r0[64]{},r1[64]{},s0[32]{},s1[32]{};
  NativeAdrenoPreemptRings rings{{0x10000,0x20000},{0x30000,0x40000},{r0,r1},{s0,s1}};
  assert(!a.attach(&io,rings,0,now,&p));p.order.clear();
  assert(a.trigger(1,true) && p.order.front()==0xaabb && p.cntl==0x341);
  assert(!a.complete() && a.stats().faulted==0);p.now=40000;assert(!a.timedOut(1000000));
  p.cntl=0x340;assert(a.complete() && a.loaded()==1 && p.order.back()!=0xccdd);
  assert(a.releaseKeepalive() && p.order.back()==0xccdd);
  assert(a.trigger(0,true));p.now+=1000001;assert(a.timedOut(1000000));a.noteTimeout(nullptr);assert(a.stats().faulted==1);
  a.restart(1);assert(p.order.back()==0xccdd && !a.inFlight());
  /* rearm() requires an in-flight switch; writes keepalive -> PreemptCntl(0) -> SMMU_INFO/RESTORE_ADDR -> PreemptCntl(cntl). */
  assert(!a.rearm(0x341));
  assert(a.trigger(0,true));p.order.clear();
  assert(a.rearm(0x101) && p.cntl==0x101 && a.inFlight() && a.next()==0);
  assert(p.order.size()==7 && p.order[0]==0xaabb && p.order[1]==0x08a0 && p.order[2]==0x08a1 &&
         p.order[3]==0x08a2 && p.order[4]==0x08a3 && p.order[5]==0x08a4 && p.order[6]==0x08a0);
  p.fail=true;assert(!a.rearm(0x001));p.fail=false;
  a.restart(1);assert(!a.inFlight());
  p.fail=true;assert(!a.trigger(0,true) && p.order.back()==0xccdd && a.stats().faulted==2);
  assert(!a.detach());
 }
 /* 2. Refcounted single OOB window across 0 -> 1, Ring 1 residency, and 1 -> 0 return, plus diag gating and error/teardown zero-leak. */
 {
  Peer p;p.enforce_oob=true;
  uint8_t r0[64]{},r1[64]{},s0[32]{},s1[32]{};
  NativeAdrenoPreemptRings rings{{0x10000,0x20000},{0x30000,0x40000},{r0,r1},{s0,s1}};
  NativeAdrenoPreempt bad;
  NativeAdrenoPreemptIo half{&p,write,read,barrier,&p,gmu,&p,oobAcquire,nullptr};
  assert(bad.attach(&half,rings,0,now,&p)==kIOReturnBadArgument);

  NativeAdrenoPreempt a;
  NativeAdrenoPreemptIo io{&p,write,read,barrier,&p,gmu,&p,oobAcquire,oobRelease};
  /* attach(loaded=0) acquires OOB for GX init writes and releases OOB cleanly. */
  assert(!a.attach(&io,rings,0,now,&p) && a.hasOob() && !a.oobHeld());
  assert(p.oob_depth==0 && p.oob_acquires==1 && p.oob_releases==1);

  /* readCntl() when idle temporarily acquires/releases OOB; fails closed when oob_acquire fails. */
  p.cntl=0x123;
  assert(a.readCntl()==0x123 && p.oob_depth==0 && p.oob_acquires==2 && p.oob_releases==2);
  const unsigned reads_before=p.gx_reads;
  p.fail_oob=true;
  assert(a.readCntl()==0xffffffffu && p.gx_reads==reads_before && p.oob_depth==0);
  p.fail_oob=false;

  /* 0 -> 1 -> Ring 1 residency -> 1 -> 0 with diag=0: ONE OOB window, ZERO extra GX diag reads! */
  native_adreno_diag=0;
  p.order.clear();p.gx_reads=0;p.oob_acquires=0;p.oob_releases=0;
  assert(a.trigger(1,true));
  assert(p.order[0]==0x1111 && p.order[1]==0xaabb);  /* OOB acquired BEFORE keepalive & GX writes */
  assert(a.oobHeld() && p.oob_depth==1 && p.oob_acquires==1 && p.oob_releases==0 && p.gx_reads==0);
  p.cntl=0x340;
  assert(a.complete() && a.loaded()==1 && a.oobHeld() && p.oob_depth==1 && p.gx_reads==1);  /* only 1 readCntl for STOP poll */
  assert(a.releaseKeepalive() && a.oobHeld() && p.oob_depth==1 && p.oob_acquires==1 && p.oob_releases==0);  /* Ring 1 keeps OOB held! */
  /* 1 -> 0 reuses the SAME held OOB window and releases only after releaseKeepalive() back on Ring 0! */
  assert(a.trigger(0,true) && p.oob_acquires==1 && p.oob_releases==0 && p.oob_depth==1);
  p.cntl=0x340;
  assert(a.complete() && a.loaded()==0 && a.oobHeld() && p.oob_depth==1);
  assert(a.releaseKeepalive() && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==1 && p.oob_releases==1);

  /* diag=1: trigger + closeEvent perform GX diagnostic reads strictly INSIDE held OOB (never cycling OOB). */
  native_adreno_diag=1;
  p.gx_reads=0;p.oob_acquires=0;p.oob_releases=0;
  assert(a.trigger(1,true) && p.gx_reads==1 && p.oob_acquires==1 && p.oob_depth==1);
  p.cntl=0x340;
  assert(a.complete() && p.gx_reads==8 && p.oob_depth==1);  /* 1 trigger + 1 STOP poll + 6 closeEvent GX reads, all inside OOB */
  assert(a.releaseKeepalive() && p.oob_depth==1 && p.oob_releases==0);
  native_adreno_diag=0;

  /* Timeout + restart(0) releases OOB cleanly with 0 leaked refs. */
  assert(a.trigger(0,true));p.now+=1000001;assert(a.timedOut(1000000));a.noteTimeout(nullptr);
  a.restart(0);
  assert(!a.inFlight() && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==p.oob_releases);

  /* Error paths from Ring 0 (GX write failure, barrier failure, OOB acquire failure) NEVER leak OOB! */
  p.fail=true;assert(!a.trigger(1,true) && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==p.oob_releases);p.fail=false;
  p.fail_barrier=true;assert(!a.trigger(1,true) && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==p.oob_releases);p.fail_barrier=false;
  p.fail_oob=true;assert(!a.trigger(1,true) && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==p.oob_releases);p.fail_oob=false;

  /* Detach while Ring 1 is loaded releases held OOB cleanly. */
  assert(a.trigger(1,true));p.cntl=0x340;assert(a.complete() && a.releaseKeepalive() && p.oob_depth==1);
  assert(!a.detach() && !a.oobHeld() && p.oob_depth==0 && p.oob_acquires==p.oob_releases);
 }
 std::puts("PASS preemption GMEM, keepalive ordering, single refcounted OOB window, diag gating, pending poll, rearm, timeout, restart and zero-leak error paths");
}

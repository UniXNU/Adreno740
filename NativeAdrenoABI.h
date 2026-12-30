/* SPDX-License-Identifier: MIT */
#ifndef NATIVE_ADRENO_ABI_H
#define NATIVE_ADRENO_ABI_H
#include <stdint.h>

/* Versioned kernel/user-client wire ABI for the native Adreno driver. This is
 * NOT the Metal, IOKit or Turnip ABI and it does not describe an ioctl. The
 * IOKit service will copy exactly these fixed-size records across its external
 * methods. All fields are little endian; both participants are ARM64. Every
 * array is inside one fixed record so a caller cannot pass a length that
 * disagrees with the storage. Unknown versions, methods and flags are refused
 * rather than ignored. */
enum {
    NativeAdrenoAbiVersion = 2,
    NativeAdrenoAbiMaxBuffers = 128,   /* a frame's IBs in one submission (Turnip splits a larger one) */
    NativeAdrenoAbiScopedMaxBuffers = 160, /* IBs and optional trailing scoped host-import descriptors (fits 4096-byte inband MIG limit with 8-byte tunnel header) */
    NativeAdrenoMethodQuery = 1,
    NativeAdrenoMethodBoAlloc = 2,
    NativeAdrenoMethodBoMap = 3,
    NativeAdrenoMethodBoFree = 4,
    NativeAdrenoMethodSubmit = 5,
    NativeAdrenoMethodWaitFence = 6,
    NativeAdrenoMethodGetTimestamp = 7,
    NativeAdrenoMethodGetStatus = 8,
    NativeAdrenoMethodSetMetadata = 9,
    NativeAdrenoMethodGetMetadata = 10,
    NativeAdrenoMethodCreateQueue = 11,
    NativeAdrenoMethodCloseQueue = 12,
    NativeAdrenoMethodBoCpuMap = 13,
    NativeAdrenoMethodBoCpuUnmap = 14,
    NativeAdrenoMethodGetDeviceInfo = 15,
    NativeAdrenoMethodBoImport = 16,
    NativeAdrenoMethodSetPriority = 17,
    NativeAdrenoMethodNote = 18,
    NativeAdrenoMethodSubmitManifest = 19,
    NativeAdrenoMethodGetSurfaceGen = 20,
    NativeAdrenoMethodSubmitManifestFlex = 21,
    NativeAdrenoMethodMapCompanion = 22,   /* another process's compressed companion of a surface, mapped into the caller */
    NativeAdrenoMethodUnmapCompanion = 23,
    NativeAdrenoAbiMaxManifestAccesses = 40,
    NativeAdrenoAbiMaxManifestLegacyAccesses = 60,
    NativeAdrenoAbiMaxManifestFlexBuffers = 32,
    NativeAdrenoAbiMaxManifestFlexAccesses = 160,
    NativeAdrenoAbiMaxManifestFlexEntries = 168,
    NativeAdrenoAbiMaxManifestFlexWireBytes = 4080,
    NativeAdrenoAbiMetadataBytes = 64
};
struct NativeAdrenoAbiParams {
    uint32_t abi_version;
    uint32_t input_bits;          /* GPU VA bits below 2^input_bits */
    uint32_t output_bits;         /* physical address bits */
    uint32_t flags;               /* NativeAdrenoParamsHostImport or zero */
    uint64_t max_bo_bytes;
};
enum {
    NativeAdrenoParamsHostImport = 1,  /* BoImport pins the caller's own pages (an IOSurface's) as a BO */
    NativeAdrenoParamsOwnedCoherent = 2, /* BOs are cacheable for the CPU and mapped write-back inner-shareable for the GPU (IO coherence): map them with the default cache mode, not write-combined */
    NativeAdrenoParamsMemoryPressure = 4,  /* now: the system could not give the last user BO its memory; give cached BOs back */
    NativeAdrenoParamsSubmitManifest = 8,  /* Method 19 (NativeAdrenoAbiSubmitManifest) accepted for OBS-3 / OPT-A1 */
    NativeAdrenoParamsSubmitManifestSeed = 16, /* Method 19 carries 24 B cpu_tag entries (P0-B1) + Method 20 GetSurfaceGen (3D-4) */
    NativeAdrenoParamsStatusPage = 32,         /* M4.9 R2-1: RO shared fence/status page via IOConnectMapMemory64(NativeAdrenoStatusPageType) */
    NativeAdrenoParamsSubmitManifestFlex = 64, /* Method 21: variable-packed SubmitManifestFlex (up to 32 IBs + 160 24B HasCpuTags accesses, <= 4080 B) */
    NativeAdrenoParamsImportRwCoherent = 128,  /* Client VM_WIMG_DEFAULT RW imports may request WB-IS coherent map (non-compositor) */
    NativeAdrenoParamsMapCompanion = 1 << 16,  /* Methods 22 and 23 */
    NativeAdrenoParamsImportUncachedProbe = 256 /* BoMap reserved=NativeAdrenoMapFlagRequireUncached succeeds iff imported pages are verified ownerUncached (WC/NC) */
};
enum {
    NativeAdrenoMapFlagRequireUncached = 1     /* BoMap reserved flag: require imported RW non-coherent (wb=0, sh=2) BO to have ownerUncached()==true, else kIOReturnUnsupported */
};
struct NativeAdrenoAbiBoAlloc {
    uint64_t bytes;               /* 4KiB multiple, <= max_bo_bytes */
    uint32_t align_log2;          /* 12..24 */
    uint32_t contiguous;          /* 1 requires one raw physical span */
};
struct NativeAdrenoAbiBoAllocReply {
    uint64_t handle;              /* opaque to userspace, nonzero */
};
/* Pins [address, address + bytes) of the CALLING task and makes it a BO (reply: NativeAdrenoAbiBoAllocReply). The pages stay wired
 * until BoFree; they keep the caller's own CPU mapping and cache mode, so the caller cleans its caches before GPU use and invalidates
 * them after GPU writes (the GPU maps them non-cacheable). An imported BO has no CPU-map token. */
struct NativeAdrenoAbiBoImport {
    uint64_t address;             /* 4KiB aligned */
    uint64_t bytes;               /* 4KiB multiple, <= max_bo_bytes */
};
struct NativeAdrenoAbiBoMap {
    uint64_t handle;
    uint64_t iova;                /* 4KiB aligned, inside the mounted aperture */
    uint32_t permissions;         /* bit0 read, bit1 write; read required */
    uint32_t writeback;           /* 0 normal non-coherent, 1 WB/WA */
    uint32_t shareability;        /* 2 outer, 3 inner */
    uint32_t reserved;            /* zero */
};
struct NativeAdrenoAbiBoMapReply {
    uint64_t iova;
};
struct NativeAdrenoAbiBoFree {
    uint64_t handle;
};
#if defined(__cplusplus)
static constexpr uint32_t NativeAdrenoSubmitScopedImports = 0x80000000u;   /* reserved flag: buffers[buffer_count .. +import_count-1] describe touched host imports */
static constexpr uint32_t NativeAdrenoSubmitScopedImportMask = 0x0000ffffu;
static constexpr uint32_t NativeAdrenoScopedImportRead = 1u;               /* read-only: CPU publish before submit if non-coherent, skip acquire */
static constexpr uint32_t NativeAdrenoScopedImportScanoutWrite = 2u;       /* GPU-written DPU-scanout-only import (no CPU R/W): hold VM ref, skip CPU publish & acquire unless gpu-maint-all=1 */
static constexpr uint32_t NativeAdrenoScopedImportReadWrite = 3u;          /* read+write: CPU publish before submit and acquire on complete */
#else
#define NativeAdrenoSubmitScopedImports 0x80000000u
#define NativeAdrenoSubmitScopedImportMask 0x0000ffffu
#define NativeAdrenoScopedImportRead 1u
#define NativeAdrenoScopedImportScanoutWrite 2u
#define NativeAdrenoScopedImportReadWrite 3u
#endif
struct NativeAdrenoAbiSubmitBuffer {
    uint64_t handle;
    uint64_t iova;
    uint64_t bytes;               /* 4-byte multiple, dword count = bytes/4; or access mode (1 read, 2 DPU scanout write, 3 read+write) for trailing scoped import entries */
};
struct NativeAdrenoAbiSubmit {
    uint32_t buffer_count;        /* 1..NativeAdrenoAbiMaxBuffers */
    uint32_t reserved;            /* zero (legacy full-VM import maintenance), or NativeAdrenoSubmitScopedImports | import_count */
    uint64_t queue;               /* open queue; 0 is created by open() */
    uint64_t wait_fence;          /* zero or an earlier fence of this client */
    uint64_t wait_timeout_ns;     /* used only when wait_fence is nonzero */
    NativeAdrenoAbiSubmitBuffer buffers[NativeAdrenoAbiMaxBuffers];
};
struct NativeAdrenoAbiSubmitScoped {
    uint32_t buffer_count;        /* 1..NativeAdrenoAbiScopedMaxBuffers */
    uint32_t reserved;            /* zero (legacy full-VM import maintenance), or NativeAdrenoSubmitScopedImports | import_count */
    uint64_t queue;               /* open queue; 0 is created by open() */
    uint64_t wait_fence;          /* zero or an earlier fence of this client */
    uint64_t wait_timeout_ns;     /* used only when wait_fence is nonzero */
    NativeAdrenoAbiSubmitBuffer buffers[NativeAdrenoAbiScopedMaxBuffers];
};
struct NativeAdrenoAbiMetadata {
    uint64_t handle;              /* object identity */
    uint32_t bytes;               /* set: length; get: requested capacity */
    uint32_t reserved;            /* zero */
    char text[NativeAdrenoAbiMetadataBytes]; /* raw bytes, not NUL terminated */
};
struct NativeAdrenoAbiSubmitReply {
    uint64_t fence;               /* nonzero CP timestamp value */
};
struct NativeAdrenoAbiWaitFence {
    uint64_t fence;
    uint64_t timeout_ns;          /* 0 polls once */
};
struct NativeAdrenoAbiTimestamp {
    uint64_t ticks;               /* GPU always-on counter value */
};
struct NativeAdrenoAbiBoCpuMap {
    uint64_t handle;
};
struct NativeAdrenoAbiBoCpuMapReply {
    uint32_t token;               /* clientMemoryForType selector */
    uint32_t reserved;            /* zero */
    uint64_t bytes;               /* bytes the mapping covers */
};
struct NativeAdrenoAbiBoCpuUnmap {
    uint64_t handle;
    uint32_t token;               /* exactly the token returned by map */
    uint32_t reserved;            /* zero */
};
/* The GPU priorities the process's Metal queues asked for, in Metal's numbering (MTLGPUPriority: 0 high, 1 normal, 2 low, 3 disabled,
 * 4 normal-high, 5 real-time; the strongest of its queues): foreground while the process renders visible UI, background otherwise (its
 * GPU role, task_get_gpu_role). A new connection has normal and disabled, a new Metal queue's values. */
struct NativeAdrenoAbiPriority {
    uint32_t foreground;          /* 0..5, 3 refused */
    uint32_t background;          /* 0..5 */
};
/* A note a process leaves in the kernel's log (the board's export writes it as a row of kernel.rings.txt), for what only the process knows
 * and has no file of its own to put it in (a sandboxed extension): its slow render passes and the pipelines it made or was refused.
 * kind 1 pass, 2 pipeline; the words are the kind's record (NativeAdrenoNotePass, NativeAdrenoNotePipeline in the frontend). */
enum { NativeAdrenoNoteWords = 30, NativeAdrenoNotePass = 1, NativeAdrenoNotePipeline = 2 };
struct NativeAdrenoAbiNote {
    uint32_t kind;
    uint32_t count;               /* words used, <= NativeAdrenoNoteWords */
    uint32_t words[NativeAdrenoNoteWords];
};
struct NativeAdrenoAbiQueue {
    uint64_t queue;               /* zero for create, an open id for close */
};
struct NativeAdrenoAbiQueueReply {
    uint64_t queue;               /* nonzero id of the created queue */
};
struct NativeAdrenoAbiStatus {
    uint64_t faults;              /* monotonic; change means context lost */
    uint64_t suspends;            /* monotonic suspend/reset count */
};
/* Fixed facts of the mounted GPU that the Vulkan driver needs and cannot derive: all come from the board code, which takes
 * them from the pinned sources (a6xx catalog, UBWC config, the programmed UCHE ranges), never from a guess. */
enum {
    NativeAdrenoDeviceClientIova = 1,     /* flags: the client chooses BO addresses (BoMap iova) */
    NativeAdrenoDeviceCachedCoherent = 2  /* flags: unused until IO-coherent BO memory exists */
};
struct NativeAdrenoAbiDeviceInfo {
    uint32_t chip_id;             /* ADRENO_CHIPID, e.g. 0x43050a01 */
    uint32_t gmem_bytes;
    uint64_t gmem_base;           /* UCHE GMEM window start (GPU address) */
    uint64_t uche_trap_base;
    uint64_t va_start;            /* first GPU address the client may map */
    uint64_t va_size;
    uint32_t highest_bank_bit;
    uint32_t ubwc_swizzle;        /* bit0 level 1, bit1 level 2, bit2 level 3 */
    uint32_t macrotile_mode;      /* 0 four channel, 1 eight channel */
    uint32_t ubwc_version;        /* encoder version, 4 for UBWC 4.0 */
    uint32_t flags;
    uint32_t reserved;            /* zero */
};
enum {
    NativeAdrenoManifestFlagHasManifest   = 1u << 0,
    NativeAdrenoManifestFlagComplete      = 1u << 1,
    NativeAdrenoManifestFlagHasCpuTags    = 1u << 2,
    NativeAdrenoManifestFlagKnownMask     = 0x0000ff07u,
    NativeAdrenoManifestReasonShift       = 8,
    NativeAdrenoManifestReasonMask        = 0xffu,
    NativeAdrenoAccessFlagRead            = 1u << 30,
    NativeAdrenoAccessFlagWrite           = 1u << 31,
    NativeAdrenoAccessPageCountMask       = 0x3fffffffu
};
struct NativeAdrenoAbiSubmitAccessLegacy {
    uint64_t handle;          /* client BO handle from BoImport / BoAlloc */
    uint32_t offset_pages;    /* 4 KiB page offset into BO */
    uint32_t pages_and_flags; /* bits [29:0] page_count (>0), bit 30 READ, bit 31 WRITE */
};
struct NativeAdrenoAbiSubmitAccess {
    uint64_t handle;          /* client BO handle from BoImport / BoAlloc */
    uint32_t offset_pages;    /* 4 KiB page offset into BO */
    uint32_t pages_and_flags; /* bits [29:0] page_count (>0), bit 30 READ, bit 31 WRITE */
    uint64_t cpu_tag;         /* M4.8 P0-B1: 0 = untracked/no-skip; bit63=1 | ((cpu_gen & 0x7fffffff)<<32) | seed */
};
struct NativeAdrenoAbiSubmitManifest {
    struct NativeAdrenoAbiSubmit       base;            /* 3,104 B (exact prefix) */
    uint32_t                           manifest_flags;  /* bit0 HAS, bit1 COMPLETE, bit2 HAS_CPU_TAGS, bits[15:8] reasons */
    uint32_t                           access_count;    /* 0..NativeAdrenoAbiMaxManifestAccesses */
    uint64_t                           manifest_seq;    /* monotonic per-client sequence */
    struct NativeAdrenoAbiSubmitAccess accesses[NativeAdrenoAbiMaxManifestAccesses]; /* 40 * 24 = 960 B */
};
/* Variable-packed Method 21 (NativeAdrenoMethodSubmitManifestFlex, kIOUCVariableStructureSize):
 * 48 B fixed header immediately followed by buffer_count x 24 B NativeAdrenoAbiSubmitBuffer
 * and access_count x 24 B NativeAdrenoAbiSubmitAccess (total <= 4080 B; + 8 B tunnel hdr <= 4096 B). */
struct NativeAdrenoAbiSubmitManifestFlexHdr {
    uint32_t buffer_count;    /* 1..NativeAdrenoAbiMaxManifestFlexBuffers (32) */
    uint32_t access_count;    /* 0..NativeAdrenoAbiMaxManifestFlexAccesses (160); buffer_count + access_count <= 168 */
    uint32_t manifest_flags;  /* bit0 HAS, bit1 COMPLETE, bit2 HAS_CPU_TAGS, bits[15:8] reasons */
    uint32_t reserved;        /* zero */
    uint64_t queue;           /* open queue; 0 is created by open() */
    uint64_t wait_fence;      /* zero or an earlier fence of this client */
    uint64_t wait_timeout_ns; /* used only when wait_fence is nonzero */
    uint64_t manifest_seq;    /* monotonic per-client sequence */
};
struct NativeAdrenoAbiSurfaceGenQuery {
    uint64_t handle;          /* client BO handle from BoImport */
};
struct NativeAdrenoAbiSurfaceGenReply {
    uint64_t gen;             /* ((uint64_t)overflow_gen << 32) | entry_gen; 0 if untracked/unmapped */
};
/* The UBWC companion its producer paired with a surface (SetMetadata "UBWC"), for a consumer in another process: mapped read-only into the
 * caller, which imports it like any surface. The same companion has one mapping per connection; every map call is undone by an unmap. */
struct NativeAdrenoAbiMapCompanion {
    uint64_t surface;         /* page aligned address of the surface in the caller */
};
struct NativeAdrenoAbiMapCompanionReply {
    uint64_t address;
    uint64_t bytes;
    uint32_t pixel_offset, pixel_pitch, flag_pitch, reserved;
};
struct NativeAdrenoAbiUnmapCompanion {
    uint64_t address;
};
/* M4.9 R2-1: Single 64-byte cache-line record at offset 0 of the global 4 KiB RO status page. */
enum {
    NativeAdrenoStatusPageType   = 0x53544154u, /* 'STAT' for IOConnectMapMemory64 */
    NativeAdrenoStatusPageMagic  = 0x41445253u, /* 'ADRS' */
    NativeAdrenoStatusPageVer    = 1u,
    NativeAdrenoStatusIrqRetire  = 1u << 0,     /* GPU fence IRQ retirement active & !poisoned */
    NativeAdrenoStatusPoisoned   = 1u << 1,     /* submit poisoned or preempt_dead */
    NativeAdrenoStatusPreemption = 1u << 2      /* dual-ring preemption enabled */
};
struct NativeAdrenoSharedStatus {
    uint32_t magic;           /* +0x00: NativeAdrenoStatusPageMagic */
    uint32_t version;         /* +0x04: NativeAdrenoStatusPageVer */
    uint32_t seq;             /* +0x08: seqlock (even=stable, odd=updating) */
    uint32_t flags;           /* +0x0C: NativeAdrenoStatus* bits */
    uint32_t submitted;       /* +0x10: latest issued fence */
    uint32_t global_retired;  /* +0x14: max fence with ZERO active jobs <= global_retired */
    uint32_t ring_retired[2]; /* +0x18: per-ring max fence with ZERO active jobs on ring r */
    uint32_t fault_epoch;     /* +0x20: increments on ANY global OR per-VM fault */
    uint32_t suspends;        /* +0x24: mirrors NativeAdrenoStatus::suspends() (low 32b) */
    uint32_t recovery_epoch;  /* +0x28: mirrors NativeAdrenoSubmit::recovery_epoch_ */
    uint32_t reserved[5];     /* +0x2C..0x3F: pad to 64 B */
};
#if defined(__cplusplus)
static_assert(sizeof(NativeAdrenoAbiDeviceInfo) == 64, "ABI device info layout");
static_assert(sizeof(NativeAdrenoAbiParams) == 24, "ABI params layout");
static_assert(sizeof(NativeAdrenoAbiBoAlloc) == 16, "ABI alloc layout");
static_assert(sizeof(NativeAdrenoAbiBoMap) == 32, "ABI map layout");
static_assert(sizeof(NativeAdrenoAbiBoImport) == 16, "ABI import layout");
static_assert(sizeof(NativeAdrenoAbiSubmitAccess) == 24, "ABI manifest access layout");
static_assert(sizeof(NativeAdrenoAbiSubmitManifest) == 4080, "ABI submit manifest layout");
static_assert(sizeof(NativeAdrenoAbiSubmitManifestFlexHdr) == 48, "ABI submit manifest flex header layout");
static_assert(sizeof(NativeAdrenoAbiSubmitManifestFlexHdr) + 24 * NativeAdrenoAbiMaxManifestFlexEntries ==
              NativeAdrenoAbiMaxManifestFlexWireBytes, "ABI submit manifest flex max wire bytes");
static_assert(NativeAdrenoAbiMaxManifestFlexWireBytes + 8 <= 4096,
              "ABI submit manifest flex plus tunnel header fits XNU io_struct_inband_t");
static_assert(sizeof(NativeAdrenoAbiSurfaceGenQuery) == 8, "ABI surface gen query layout");
static_assert(sizeof(NativeAdrenoAbiSurfaceGenReply) == 8, "ABI surface gen reply layout");
static_assert(sizeof(NativeAdrenoAbiMapCompanionReply) == 32, "ABI companion map reply layout");
static_assert(sizeof(NativeAdrenoAbiSubmitBuffer) == 24, "ABI buffer layout");
static_assert(sizeof(NativeAdrenoAbiSubmit) == 32 + 24 * NativeAdrenoAbiMaxBuffers, "ABI submit layout");
static_assert(sizeof(NativeAdrenoAbiSubmitScoped) == 32 + 24 * NativeAdrenoAbiScopedMaxBuffers, "ABI scoped submit layout");
static_assert(sizeof(NativeAdrenoAbiSubmitScoped) + 8 <= 4096, "ABI scoped submit plus tunnel header fits XNU io_struct_inband_t");
static_assert(sizeof(NativeAdrenoAbiBoCpuMap) == 8, "ABI cpu map layout");
static_assert(sizeof(NativeAdrenoAbiBoCpuMapReply) == 16, "ABI cpu map reply layout");
static_assert(sizeof(NativeAdrenoAbiBoCpuUnmap) == 16, "ABI cpu unmap layout");
static_assert(sizeof(NativeAdrenoAbiQueue) == 8, "ABI queue layout");
static_assert(sizeof(NativeAdrenoAbiQueueReply) == 8, "ABI queue reply layout");
static_assert(sizeof(NativeAdrenoAbiMetadata) == 80, "ABI metadata layout");
static_assert(sizeof(NativeAdrenoAbiWaitFence) == 16, "ABI wait layout");
static_assert(sizeof(NativeAdrenoAbiTimestamp) == 8, "ABI timestamp layout");
static_assert(sizeof(NativeAdrenoAbiStatus) == 16, "ABI status layout");
static_assert(sizeof(NativeAdrenoAbiSubmitAccessLegacy) == 16, "ABI legacy manifest access layout");
static_assert(sizeof(NativeAdrenoAbiSubmitAccessLegacy) * NativeAdrenoAbiMaxManifestLegacyAccesses ==
              sizeof(NativeAdrenoAbiSubmitAccess) * NativeAdrenoAbiMaxManifestAccesses, "manifest payload parity");
static_assert(sizeof(NativeAdrenoSharedStatus) == 64, "ABI shared status line layout");
#endif
#endif

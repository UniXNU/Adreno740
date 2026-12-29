# Adreno740

Native XNU kernel GPU driver for Qualcomm Adreno 740 (SM8550).

- Supports hybrid **16 KiB CPU + 4 KiB GPU** page tables alongside optional 4 KiB CPU mode (`ArmSmmu4K`).
- Implements two-ring priority scheduling with context-switch preemption recovery (`rearm()`), Method 21 `SubmitManifestFlex`, Method 5 scoped host imports, lock-free BO import preparation, bounded hang-snapshot IB scanning, and bidirectional GPU/DPU scanout sync hooks (`NativeAdrenoScanoutSync.h`).
- Boot argument `gpu-recover` (default 7) selects how the driver handles a CP it cannot reach: bit 0 retries a ring switch that was refused before the CP was told of it, bit 1 replays on the first ring without a GPU restart when the CP stands idle and healthy, bit 2 looks again after a restart that failed.
- Pairs with [UniXNU/NativeMetal](https://github.com/UniXNU/NativeMetal) as the mainline userspace Metal frontend.

Build and interface details: [documentation](https://unixnu.com/drivers/adreno740). Component sources and dependencies: [catalog](https://unixnu.com/reference/components).

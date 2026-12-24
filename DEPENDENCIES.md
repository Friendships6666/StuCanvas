# StuCanvas Dependency Baseline

StuCanvas targets Linux x86-64 with reproducible builds under both **Clang** and **GCC** (C++23 modules).

## Non-Redistribution Policy (NVIDIA Proprietary SDKs)

This repository and its container images **do not distribute or bundle any proprietary NVIDIA SDKs** (CUDA Toolkit, OptiX SDK, NVIDIA NGX / DLSS SDK, or NVIDIA GPU drivers).

- All `third_party/` proprietary checkouts (e.g. `third_party/nvngx-sdk`, `third_party/optix-dev`) are excluded via `.gitignore`.
- When building Vortex GPU ray tracing locally, point CMake at your own installed SDKs:
  - `-DVORTEX_OPTIX_INCLUDE_DIR=/path/to/optix/include`
  - `-DVORTEX_NGX_SDK_DIR=/path/to/nvngx-sdk` (optional; if absent, DLSS is cleanly disabled)
  - `-DVORTEX_CUDA_ARCHITECTURES=120` (override for your target SM architecture, e.g. `86`, `89`, `120`)

## System Development Packages

| Layer | Requirements |
| --- | --- |
| C++23 Compilers & Linker | **Clang 23+** (with matching `clang-scan-deps`) **or GCC 16+**; CMake 4.0+, Ninja, `mold` (tested 3.0.0); `libstdc++` |
| Exact Geometry Kernels | oneTBB **2023.2.0**, OpenCASCADE **7.9.3**, CGAL **6.2.1**, Manifold **3.4.1**, Eigen **3/5** (`/usr/include/eigen3`, required for CGAL Heat Method geodesics & MCF skeletonization) |
| Core Runtime & Media | OpenVDB (tested 13.0, with NanoVDB headers), SDL3, cpptrace, Boost, xxHash (`xxhash.h`), Vulkan loader, FFmpeg (`libavformat`, `libavcodec`, `libavutil`, `libswresample`), OpenSSL |
| Skia Build & Link | Clang/GCC, GN, Ninja, Fontconfig, FreeType, Expat, zlib, libpng, ICU, HarfBuzz, libjpeg-turbo, libwebp (`webp`, `webpdemux`, `webpmux`), Noto fonts (`noto-fonts`, `noto-fonts-cjk`) |
| Rust FFI | Cargo / rustc (tested **1.100.0**, edition 2024; `rust/ffi_backend/Cargo.lock` locks all crates for offline builds) |
| Optional Local GPU Ray Tracing | Local NVIDIA CUDA Toolkit (`nvcc` 12.8+ for `sm_120`), local NVIDIA OptiX 9.1+ headers, optional local NVIDIA NGX DLSS 4.5 SDK (not distributed) |

### Arch / CachyOS Installation

```sh
sudo pacman -Syu --needed base-devel clang llvm gcc cmake ninja mold python git curl \
  pkgconf rust onetbb opencascade cgal eigen manifold openvdb boost xxhash sdl3 \
  cpptrace ffmpeg vulkan-icd-loader openssl fontconfig freetype2 expat zlib \
  libpng icu harfbuzz libjpeg-turbo libwebp noto-fonts noto-fonts-cjk
```

## Pinned Open-Source Third-Party Inputs

[`scripts/setup_third_party.sh`](scripts/setup_third_party.sh) fetches exact pinned Git commits for:

- `third_party/vortex` (Git submodule — decoupled Wavefront OpenPBR path tracer)
- `Vulkan-Headers`, `VulkanMemoryAllocator` (VMA), `stb`, `JoltPhysics`, `Box2D`, `ipc-toolkit`, `StuPlot`, `Skia`, `Dear ImGui`, Apache-2.0 `PhysX Flow` headers
- `Slang` **v2026.23** (`slangc` shader compiler)
- Locked Rust FFI crates via `cargo fetch --locked`

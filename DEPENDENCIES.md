# StuCanvas Dependency Baseline

StuCanvas exclusively targets **Linux x86-64 + NVIDIA GPU (CUDA + OptiX)** with **GCC 16+ (ISO C++26 modules + `-freflection` P2996 static reflection)**.

## Non-Redistribution Policy (NVIDIA Proprietary SDKs)

This repository, its AUR packages, and its container images **do not distribute, commit, or bundle any proprietary NVIDIA SDKs** (CUDA Toolkit, OptiX SDK, NVIDIA NGX / DLSS SDK, or NVIDIA GPU drivers).

- All `third_party/` proprietary checkouts (e.g. `third_party/nvngx-sdk`, `third_party/optix-dev`) are excluded via `.gitignore`.
- **NVIDIA OptiX SDK (9.1+) is REQUIRED** to build Vortex GPU ray tracing. Users must download it themselves from <https://developer.nvidia.com/designworks/optix/download> and supply it at configure time:
  - `-DVORTEX_OPTIX_INCLUDE_DIR=/path/to/optix/include` (or `export OPTIX_INCLUDE_DIR=/path/to/optix/include`)
  - `-DVORTEX_CUDA_ARCHITECTURES=120` (override for your target NVIDIA SM architecture, e.g. `86`, `89`, `120`)
  - `-DVORTEX_NGX_SDK_DIR=/path/to/nvngx-sdk` (optional local DLSS SDK; never redistributed)

## System Development Packages

| Layer | Requirements |
| --- | --- |
| C++26 Compiler & Linker | **GCC 16.0+** (`-std=c++26 -freflection`, P2996 static reflection); CMake 4.0+, Ninja, `mold` (tested 3.0.0); `libstdc++` |
| Mandatory NVIDIA GPU Stack | Linux x86-64 NVIDIA driver, **NVIDIA CUDA Toolkit** (`nvcc` 12.8+ / 13.5 for Blackwell `sm_120`), **user-downloaded NVIDIA OptiX 9.1+ headers** (`optix.h`) |
| Exact Geometry Kernels | oneTBB **2023.2.0**, OpenCASCADE **7.9.3**, CGAL **6.2.1**, Verdict **1.4.5** (FEA mesh quality), Manifold **3.4.1**, Eigen **3/5** (`/usr/include/eigen3`, required for CGAL Heat Method geodesics & MCF skeletonization) |
| Core Runtime & Media | OpenVDB (tested 13.0, with NanoVDB headers), SDL3, cpptrace, Boost, xxHash (`xxhash.h`), zstd (`libzstd`), Vulkan loader, FFmpeg (`libavformat`, `libavcodec`, `libavutil`, `libswresample`), OpenSSL |
| Skia Build & Link | GCC/Clang, GN, Ninja, Fontconfig, FreeType, Expat, zlib, libpng, ICU, HarfBuzz, libjpeg-turbo, libwebp (`webp`, `webpdemux`, `webpmux`), Noto fonts (`noto-fonts`, `noto-fonts-cjk`) |
| Rust FFI | Cargo / rustc (tested **1.100.0**, edition 2024; `rust/ffi_backend/Cargo.lock` locks all crates for offline builds) |
| GPU Semantic API Search (Python) | Python 3.12+ (`.venv-semantic` via `./scripts/setup_third_party.sh --setup-semantic-venv`): `torch` (`cu128` CUDA wheel) + `sentence-transformers` (`intfloat/multilingual-e5-small`) |

### Arch / CachyOS Installation

```sh
sudo pacman -Syu --needed base-devel gcc cuda cmake ninja mold python git curl \
  pkgconf rust onetbb opencascade cgal verdict eigen manifold openvdb boost xxhash zstd sdl3 \
  cpptrace ffmpeg vulkan-icd-loader openssl fontconfig freetype2 expat zlib \
  libpng icu harfbuzz libjpeg-turbo libwebp noto-fonts noto-fonts-cjk
```

## Pinned Open-Source Third-Party Inputs

[`scripts/setup_third_party.sh`](scripts/setup_third_party.sh) fetches exact pinned Git commits for:

- `third_party/vortex` (Git submodule — decoupled Wavefront OpenPBR CUDA/OptiX path tracer)
- `Vulkan-Headers`, `VulkanMemoryAllocator` (VMA), `stb`, `JoltPhysics`, `Box2D`, `ipc-toolkit`, `StuPlot`, `Skia`, `Dear ImGui`, Apache-2.0 `PhysX Flow` headers
- `Slang` **v2026.23** (`slangc` shader compiler)
- Locked Rust FFI crates via `cargo fetch --locked`

## Optional six-backend physics test (Linux x86-64)

Run the normal project bootstrap first. The [physics installer](scripts/bootstrap_multiphysics.sh) adds the following local dependencies under `third_party/physics_deps/`. It checks archive SHA-256 values and the Chrono revision. The build needs GCC 16+, Eigen, Ninja, CMake, mold, make, git, curl, binutils, xz, zlib, and an OpenMPI runtime providing `libmpi.so.40` for the Debian binaries. The Flow velocity test requires Vulkan. No system package installation is performed.

| Component | Pinned source | Tested use |
| --- | --- | --- |
| [Chrono](https://github.com/projectchrono/chrono/tree/10.0.0) | 10.0.0, 9faf13dd8f1128dd75ed233a9627027b0422c3f7 | CPU core, no demo assets or optional FSI-SPH. Local patch adds missing Thrust includes for CUDA 13.5. |
| [OpenFOAM](https://deb.debian.org/debian/pool/main/o/openfoam/) | Debian openfoam and libopenfoam 1912.200626-4 amd64 | Serial `blockMesh`, `icoFoam`, `pimpleFoam` (LES), `interFoam` (3D VOF), `buoyantBoussinesqPimpleFoam`, and `rhoCentralFoam` in isolated subprocesses. |
| [CalculiX](https://deb.debian.org/debian/pool/main/c/calculix-ccx/) | Debian `calculix-ccx` 2.23-1 + `libspooles2.2` + `libarpack2` amd64 | Nonlinear 3D structural FEA (`C3D10`, static/modal/elasto-plastic) paired with CGAL tetrahedral meshing. |
| [OpenLB](https://zenodo.org/records/17899765) | 1.9r0 | CPU SISD double precision D2Q9, embedded tinyxml2 |
| NVIDIA Flow, Jolt, IPC Toolkit | Reuse [existing pinned sources](scripts/setup_third_party.sh) | Flow Vulkan runtime and NanoVDB velocity export, Jolt soft bodies, IPC normal contact |

```sh
scripts/bootstrap_multiphysics.sh 6
cmake --preset gcc-dev -DSTUCANVAS_MULTIPHYSICS=ON -DVORTEX_OPTIX_INCLUDE_DIR=/path/to/optix/include
cmake --build build-gcc-dev --target stucanvas_multiphysics -j4
ctest --test-dir build-gcc-dev -R '^stucanvas.multiphysics$' -V
```

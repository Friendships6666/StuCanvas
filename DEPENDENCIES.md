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
| Core Runtime & Media | OpenVDB (tested 13.0, with NanoVDB headers), SDL3, cpptrace, Boost, xxHash (`xxhash.h`), zstd (`libzstd`), Vulkan loader, FFmpeg (`libavformat`, `libavcodec`, `libavutil`, `libswresample`), OpenSSL |
| Skia Build & Link | Clang/GCC, GN, Ninja, Fontconfig, FreeType, Expat, zlib, libpng, ICU, HarfBuzz, libjpeg-turbo, libwebp (`webp`, `webpdemux`, `webpmux`), Noto fonts (`noto-fonts`, `noto-fonts-cjk`) |
| Rust FFI | Cargo / rustc (tested **1.100.0**, edition 2024; `rust/ffi_backend/Cargo.lock` locks all crates for offline builds) |
| Optional Local GPU Ray Tracing | Local NVIDIA CUDA Toolkit (`nvcc` 12.8+ for `sm_120`), local NVIDIA OptiX 9.1+ headers, optional local NVIDIA NGX DLSS 4.5 SDK (not distributed) |

### Arch / CachyOS Installation

```sh
sudo pacman -Syu --needed base-devel clang llvm gcc cmake ninja mold python git curl \
  pkgconf rust onetbb opencascade cgal eigen manifold openvdb boost xxhash zstd sdl3 \
  cpptrace ffmpeg vulkan-icd-loader openssl fontconfig freetype2 expat zlib \
  libpng icu harfbuzz libjpeg-turbo libwebp noto-fonts noto-fonts-cjk
```

## Pinned Open-Source Third-Party Inputs

[`scripts/setup_third_party.sh`](scripts/setup_third_party.sh) fetches exact pinned Git commits for:

- `third_party/vortex` (Git submodule — decoupled Wavefront OpenPBR path tracer)
- `Vulkan-Headers`, `VulkanMemoryAllocator` (VMA), `stb`, `JoltPhysics`, `Box2D`, `ipc-toolkit`, `StuPlot`, `Skia`, `Dear ImGui`, Apache-2.0 `PhysX Flow` headers
- `Slang` **v2026.23** (`slangc` shader compiler)
- Locked Rust FFI crates via `cargo fetch --locked`

## Optional six-backend physics test (Linux x86-64)

Run the normal project bootstrap first. The [physics installer](scripts/bootstrap_multiphysics.sh) adds the following local dependencies under `third_party/physics_deps/`. It checks archive SHA-256 values and the Chrono revision. The build needs Clang, Eigen, Ninja, CMake, mold, make, git, curl, binutils, xz, zlib, and an OpenMPI runtime providing `libmpi.so.40` for the Debian binaries. The Flow velocity test requires Vulkan. No system package installation is performed.

| Component | Pinned source | Tested use |
| --- | --- | --- |
| [Chrono](https://github.com/projectchrono/chrono/tree/10.0.0) | 10.0.0, 9faf13dd8f1128dd75ed233a9627027b0422c3f7 | CPU core, no demo assets or optional FSI-SPH. Local patch adds missing Thrust includes for CUDA 13.5. |
| [OpenFOAM](https://deb.debian.org/debian/pool/main/o/openfoam/) | Debian openfoam and libopenfoam 1912.200626-4 amd64 | Serial `blockMesh`, `icoFoam`, `pimpleFoam` (LES), `interFoam` (3D VOF), `buoyantBoussinesqPimpleFoam`, and `rhoCentralFoam` in isolated subprocesses. |
| [CalculiX](https://deb.debian.org/debian/pool/main/c/calculix-ccx/) | Debian `calculix-ccx` 2.23-1 + `libspooles2.2` + `libarpack2` amd64 | Nonlinear 3D structural FEA (`C3D10`, static/modal/elasto-plastic) paired with CGAL tetrahedral meshing. |
| [OpenLB](https://zenodo.org/records/17899765) | 1.9r0 | CPU SISD double precision D2Q9, embedded tinyxml2 |
| NVIDIA Flow, Jolt, IPC Toolkit | Reuse [existing pinned sources](scripts/setup_third_party.sh) | Flow Vulkan runtime and NanoVDB velocity export, Jolt soft bodies, IPC normal contact |

The installer reuses an existing Flow release build or invokes its upstream build script. To reproduce with a configured development build, run from the repository root.

```sh
scripts/bootstrap_multiphysics.sh 6
cmake -S . -B build-clang-dev -DSTUCANVAS_BUILD_TESTS=ON -DSTUCANVAS_MULTIPHYSICS=ON
cmake --build build-clang-dev --target stucanvas_multiphysics -j4
ctest --test-dir build-clang-dev -R '^stucanvas.multiphysics$' -V
```

The option defaults to OFF. The extra libraries only link to isolated test executables. The Python runner creates a fresh temporary case for every run. Chrono generates the initial shear amplitude from 0.1 s of free fall. OpenFOAM advances the periodic mode for 10 ms. OpenLB continues the 8 × 16 velocity samples for another 10 ms with the same kinematic viscosity (0.02 m²/s). Both fields must stay within 2.5% relative L2 error of the exact decaying sinusoid. The peak speed drives a 3D Flow emitter. An actual velocity sample from its center drives two Jolt trials with and without IPC. The latter must cross the fixed plane and the former must maintain a 1 mm minimum gap. This checks one-way data exchange, not simultaneous two-way fluid–structure coupling.

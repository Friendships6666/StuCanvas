# StuCanvas Dependency Baseline

StuCanvas targets Linux x86-64. Use the following as a baseline; a rolling package repository is not an ABI lockfile.

| Layer | Requirements |
| --- | --- |
| C++ modules | C++23, Clang 23.1.5 plus matching `clang-scan-deps` or GCC 16.2.1; CMake 4.0+, Ninja, mold (tested 3.0.0); libstdc++ and matching compiler support tools |
| Exact CMake versions | oneTBB **2023.2.0**, OpenCASCADE **7.9.3**, CGAL **6.2.1**, Manifold **3.4.1** |
| Other system development libraries | OpenVDB (tested 13.0), SDL3, cpptrace, Boost, xxHash headers, Vulkan loader, FFmpeg including `libavformat`, `libavcodec`, `libavutil`, `libswresample`; OpenSSL |
| Skia build and link | Clang, GN, Ninja, Fontconfig, FreeType, Expat, zlib, libpng, ICU, HarfBuzz, libjpeg-turbo, libwebp and its mux/demux libraries; Noto fonts and Noto CJK recommended for predictable text rendering |
| Source bootstrap | Bash, Git, curl, tar with gzip support, Python 3, pkg-config and coreutils; Git LFS for fresh Cycles library downloads; GNU make and Packman's network access for Flow |
| Rust FFI | Cargo/rustc (tested **1.100.0**), edition 2024; `rust/ffi_backend/Cargo.lock` fixes crate resolution. Typst 0.15.1 alone requires Rust 1.92 or newer, regardless of the root crate's `rust-version` value. |

Example installation on Arch/CachyOS, assuming the configured repositories provide the required CMake versions:

```sh
sudo pacman -Syu --needed base-devel clang llvm cmake ninja mold python git curl \
  pkgconf rust onetbb opencascade cgal manifold openvdb boost xxhash sdl3 \
  cpptrace ffmpeg vulkan-icd-loader openssl fontconfig freetype2 expat zlib \
  libpng icu harfbuzz libjpeg-turbo libwebp noto-fonts noto-fonts-cjk
```

Install `git-lfs` separately to bootstrap Cycles from a clean checkout. On another distro, use equivalent development packages and expose any source-built exact dependencies via `CMAKE_PREFIX_PATH`. OpenVDB's find-module location must be discoverable by CMake; source builds targeting a non-Arch prefix can pass `-DCMAKE_MODULE_PATH=/path/to/openvdb/cmake` if necessary.

## Bundled source inputs

[`scripts/setup_third_party.sh`](scripts/setup_third_party.sh) records full Git commits for Vulkan-Headers, Vulkan Memory Allocator, stb, Jolt, Box2D, IPC Toolkit, ImGui, StuPlot, Skia, PhysX/Flow, Cycles and OptiX headers. It fetches Slang **2026.23**; the compiler is needed for the built-in shaders and for runtime custom shader compilation. The pinned Skia tree selects its own GN and nested dependencies.

## Runtime requirements

- Rendering requires Vulkan 1.4 and the capabilities used by the selected renderer. Install the host GPU's Vulkan ICD/driver; the Vulkan loader package by itself is not a driver. Window presentation needs a working SDL3 display backend.
- Vulkan hardware video encoding requires a compatible FFmpeg build and a device/driver exposing Vulkan Video encode support for the selected codec. Audio decoding and CPU PCM creation are separate from hardware video support.
- The default Cycles worker bootstrap builds CUDA/OptiX kernels. It needs a CUDA toolkit with `nvcc` supporting the requested architectures, a compatible host compiler, and the bundled OptiX headers. The default list includes `sm_120` (requires CUDA 12.8 or newer). Override it with `STUCANVAS_CUDA_ARCHS`; optionally set `STUCANVAS_CUDA_HOST_COMPILER` to an `nvcc`-supported compiler. Running this worker requires the corresponding NVIDIA driver and GPU. The build does not package host drivers or establish AMD/Intel Cycles support.
- Flow headers are needed to compile the physics backend; running Flow additionally needs the built `libnvflow.so` and `libnvflowext.so` and a compatible driver. The runtime can be omitted when not using Flow.
- The optional Ed25519 video encode script uses the `ffmpeg` CLI with `libx264`, and `espeak-ng` with the Mandarin voice. These are not requirements of the C++ backend itself.

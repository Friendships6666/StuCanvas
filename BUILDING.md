# Building StuCanvas-Reborn

StuCanvas-Reborn exclusively targets **Linux x86-64 on NVIDIA GPUs** with **GCC 16+ (ISO C++26 modules + `-freflection` P2996 static reflection)**, **CUDA Toolkit 12.8+**, and **user-supplied NVIDIA OptiX 9.1+ headers**.

## 1. Prerequisites & Open-Source Third-Party Bootstrap

Install the system packages listed in [DEPENDENCIES.md](DEPENDENCIES.md), download **NVIDIA OptiX SDK (9.1+)** yourself from <https://developer.nvidia.com/designworks/optix/download>, and run:

```sh
export OPTIX_INCLUDE_DIR=/path/to/NVIDIA-OptiX-SDK/include
./scripts/setup_third_party.sh
```

To also set up the Python 3.12 GPU semantic vector search environment (`.venv-semantic` with PyTorch `cu128` + `sentence-transformers`):

```sh
./scripts/setup_third_party.sh --setup-semantic-venv
```

> **NVIDIA SDK Policy**: No proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are distributed or pushed with this repository or its container images. NVIDIA OptiX headers are **required** at build time and must be downloaded by the user and supplied via `OPTIX_INCLUDE_DIR` or `-DVORTEX_OPTIX_INCLUDE_DIR=...`. Optionally supply `-DVORTEX_NGX_SDK_DIR=...` locally if you have the NVIDIA NGX DLSS SDK.

## 2. Build & Test (GCC 16+ C++26 Exclusive)

```sh
cmake --preset gcc-dev -DVORTEX_OPTIX_INCLUDE_DIR=/path/to/NVIDIA-OptiX-SDK/include
cmake --build --preset gcc-dev
ctest --preset gcc-dev
```

For full-LTO release builds, replace `gcc-dev` with `gcc-release`.

All `buildPresets` use `"jobs": 0` (full CPU core parallelism). Pass `-DSTUCANVAS_USE_PREBUILT_PHYSICS=OFF` on a fresh build directory to build Jolt, Box2D, and IPC Toolkit from source.

### C++26 Reflected API Index & GPU Semantic Vector DB

```sh
cmake --build build-gcc-dev --target stucanvas_api_index
cmake --build build-gcc-dev --target stucanvas_api_semantic_index
```

## 3. Offline Rust FFI Cache Check

```sh
cargo fetch --locked --offline --target x86_64-unknown-linux-gnu \
  --manifest-path rust/ffi_backend/Cargo.toml
```

## 4. Reproducible Linux NVIDIA Container SDK

Use [`scripts/build_oci_image.sh`](scripts/build_oci_image.sh) and [`docker/Containerfile`](docker/Containerfile) to build a reproducible Linux x86-64 GCC 16+ C++26 OCI image (strictly excluding any proprietary NVIDIA SDK files):

```sh
./scripts/build_oci_image.sh --compiler gcc --build-dir build-gcc-dev stucanvas-sdk:gcc
```

Pin `ARCH_BASE=docker.io/library/archlinux@sha256:...` when calling Buildah/Docker to freeze the base rootfs for byte-level reproducible container builds.

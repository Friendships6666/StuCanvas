# StuCanvas-Reborn Reproducible Linux NVIDIA Container SDK

This directory defines a reproducible **Linux x86-64 + NVIDIA GPU** OCI container SDK built exclusively with **GCC 16+ (ISO C++26 modules + `-freflection`)** and **CUDA/OptiX**.

## Non-Redistribution Policy

No proprietary NVIDIA SDKs (OptiX headers, NVIDIA NGX / DLSS SDK, or bundled CUDA libraries) are redistributed in `/opt/stucanvas`. The build script and `Containerfile` both enforce an automated check rejecting any `*nvngx*`, `optix*.h`, `*libcuda*`, or `*libcudart*` artifacts in `/opt/stucanvas` and rejecting any `NVSDK_NGX` symbol references.

## Building Reproducible Images

1. Configure and build the local host tree with GCC 16+ (non-LTO, without local NGX DLSS):
   ```sh
   cmake --preset gcc-dev \
     -DVORTEX_OPTIX_INCLUDE_DIR=/path/to/NVIDIA-OptiX-SDK/include \
     -DVORTEX_NGX_SDK_DIR=/nonexistent
   cmake --build --preset gcc-dev
   ```
2. Stage and build the OCI image (works with `buildah` or `docker`):
   ```sh
   ./scripts/build_oci_image.sh --compiler gcc stucanvas-sdk:gcc
   ```
3. For byte-reproducible release images, pin the Arch Linux base image by digest:
   ```sh
   ARCH_BASE=docker.io/library/archlinux@sha256:<digest> \
     ./scripts/build_oci_image.sh --compiler gcc stucanvas-sdk:gcc-repro
   ```

During image build, `Containerfile` automatically compiles and runs `/opt/stucanvas/share/stucanvas/sdk-smoke` (Typst `SvgX2d`, CGAL `Mesh3d::optimalBoundingBox`, `SoundHub`, `PhysicsWorld3D`) using GCC 16+ C++26 (`-freflection`).

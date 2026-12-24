# StuCanvas-Reborn Reproducible Linux Container SDK

This directory defines a reproducible Linux x86-64 OCI container SDK supporting both **Clang** and **GCC** (C++23 modules).

## Non-Redistribution Policy

No proprietary NVIDIA SDKs (CUDA Toolkit, OptiX SDK, NVIDIA NGX / DLSS SDK, or GPU drivers) are bundled or redistributed in the container image. The build script and `Containerfile` both enforce an automated check rejecting any `*nvngx*`, `*optix*`, or `*libcuda*` artifacts.

## Building Reproducible Images

1. Configure and build the local host tree with Clang or GCC (non-LTO):
   ```sh
   cmake --preset clang-dev && cmake --build --preset clang-dev
   # or
   cmake --preset gcc-dev && cmake --build --preset gcc-dev
   ```
2. Stage and build the OCI image (works with `buildah` or `docker`):
   ```sh
   ./scripts/build_oci_image.sh --compiler clang stucanvas-sdk:clang
   ./scripts/build_oci_image.sh --compiler gcc   stucanvas-sdk:gcc
   ```
3. For byte-reproducible release images, pin the Arch Linux base image by digest:
   ```sh
   ARCH_BASE=docker.io/library/archlinux@sha256:<digest> \
     ./scripts/build_oci_image.sh --compiler clang stucanvas-sdk:clang-repro
   ```

During image build, `Containerfile` automatically compiles and runs `/opt/stucanvas/share/stucanvas/sdk-smoke` (Typst `SvgX2d`, CGAL `Mesh3d::optimalBoundingBox`, `SoundHub`, `PhysicsWorld3D`) without requiring the source checkout or a GPU.

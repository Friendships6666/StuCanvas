# StuCanvas-Reborn backend build

The default build is Clang-first. GCC is a supported verification compiler.
Both builds require C++23 modules, Ninja, mold, and oneTBB.

```sh
cmake --preset clang-release
cmake --build --preset clang-release
ctest --preset clang-release
```

GCC verification:

```sh
cmake --preset gcc-release
cmake --build --preset gcc-release
ctest --preset gcc-release
```

Rust FFI is locked by `rust/ffi_backend/Cargo.lock` and is checked offline:

```sh
cargo check --locked --offline --manifest-path rust/ffi_backend/Cargo.toml
cargo build --locked --offline --release --manifest-path rust/ffi_backend/Cargo.toml
```

The build intentionally fails when `mold` or oneTBB is unavailable. The compiler,
linker, C++ standard, optimization mode, and Rust lockfile are build inputs and
must be recorded by CI together with the Linux sysroot and NVIDIA driver matrix.

# Cycles Shader Node Audit

Snapshot: 2026-12-03, post-P0/P1 expansion, Cycles `6ea3d9bcd81a24e880f3b0cb71863cc8077c3288`.
Scope: the current StuCanvas API compared with the pinned native Cycles GPU shader and scene API, not Blender's UI or file format. The 95 names in `supportedType()` plus the two texture entry points make 97 manually creatable types. The implicit output node is not one of the 97. No runtime code changed for this audit.

Implementation status: **N** = complete by source comparison (no specific node-level integration gap found). **P** = partial; a concrete feature or binding is missing. **M** = main use is not implemented end-to-end even though the node is accepted. **U** = unavailable through the public API.

Test evidence: **D** = GPU render/readback with a behavior-specific assertion for a representative case; **E** = GPU output assertion that does not isolate the named behavior adequately; **W** = GPU coverage through a worker-generated graph only; **-** = no node-specific project regression located. P1/P2 refer to the two acceptance test executables. Literal-only graphs can be evaluated by Cycles constant folding before GPU rendering; their output does not prove that the GPU ran the corresponding SVM instruction dynamically.

| Implementation | D | E | W | No regression | Total |
|---|---:|---:|---:|---:|---:|
| N: Complete by source comparison | 64 | 4 | 0 | 1 | 69 |
| P: Partial integration | 4 | 3 | 3 | 12 | 22 |
| M: Main use not implemented | 0 | 0 | 0 | 6 | 6 |
| Total | 68 | 7 | 3 | 19 | 97 |

Source completeness and exhaustive GPU acceptance are different claims. The full local rerun passed 18/18 (115.00 s), with Part 1 at 1.57 s and Part 2 at 91.12 s. Part 2 passed two isolated reruns at 1.54 s and 1.63 s; the cause of the slow run was not identified. The total includes non-rendering tests. Seventy-three distinct types are targeted by Part 1/2; `image_texture` and `aov_output` add two from the existing suite. This is not coverage of every mode, output, input boundary, or GPU backend.

| Native type | Impl. | Test | Remaining task / evidence |
|---|---|---|---|
| `sky_texture` | P | - | Worker world-graph binding exists but has no public typed graph setter. Upstream Nishita LUT generation runs on the host; this is setup/precomputation, not CPU path tracing. |
| `gradient_texture` | N | D | P1 verifies linear and spherical spatial changes. Expand mode coverage. |
| `noise_texture` | N | D | P1 verifies nonconstant FBM and changes scale/detail together. Isolate individual parameters and dimensions. |
| `gabor_texture` | N | D | P1 verifies orientation in 2D and spatial variation in 3D; keep coordinates identical to isolate 2D/3D. |
| `voronoi_texture` | N | D | P1. Verify feature outputs and representative distance metrics. |
| `white_noise_texture` | N | D | P1. Verify stability at equal coordinates and differences across dimensions. |
| `wave_texture` | N | D | P1 compares bands and rings. It does not isolate distortion or set nonzero Detail Scale in that comparison. |
| `magic_texture` | N | D | P1. Verify depth and distortion change the pattern. |
| `checker_texture` | N | D | P1. Assert alternating colors and factor at known coordinates. |
| `brick_texture` | N | D | P1. Render mortar, offset and scale cases; assert the pattern. |
| `normal` | N | D | P1. Assert vector and dot-product outputs. |
| `mapping` | N | D | P1 isolates translation, rotation and scale with an asymmetric 4x4 texture. Constant coordinates may be folded; add spatially varying inputs. |
| `rgb_to_bw` | N | D | P1. Verify luminance weights and HDR input. |
| `metallic_bsdf` | N | D | P2. Verify color, roughness, anisotropy and distribution response. |
| `glossy_bsdf` | N | D | P2. Verify reflection and roughness/distribution response. |
| `glass_bsdf` | N | E | P2 verifies target visibility through glass, but a transparent substitute could pass. Test IOR-dependent bending. |
| `refraction_bsdf` | N | D | P2. Verify refraction and IOR on a patterned target. |
| `toon_bsdf` | N | D | P2. Verify diffuse/glossy modes and silhouette transitions. |
| `sheen_bsdf` | N | D | P2. Verify grazing response and roughness. |
| `diffuse_bsdf` | N | D | P2. Verify diffuse color and roughness response. |
| `principled_bsdf` | N | D | P2 covers transmission/IOR, SSS, thin film, coat, constant Alpha and anisotropy; the native suite covers an emission map. Add dispersion and remaining modes. |
| `translucent_bsdf` | N | D | P2. Verify transmission with back lighting. |
| `transparent_bsdf` | N | D | P2. Verify survival of background geometry, colored transmission and bounce behavior. |
| `ray_portal_bsdf` | N | D | P2. Verify ray origin and direction in a two-target scene; record supported GPU backends. |
| `subsurface_scattering` | N | D | P2. Verify the standalone BSSRDF on a thin/thick target. Principled SSS checks do not cover it. |
| `emission` | N | D | P2. Red/blue, graph replacement, and Emission pass asserted. Add strength sweep, zero/HDR and exposure coverage. |
| `background_shader` | P | W | Worker can bind custom world graphs, but the public field accepts internal binary data under an XML name. Expose a typed world graph and verify camera/reflection/lighting. |
| `holdout` | N | - | Native closure and its transparent-film prerequisite are connected. Add an alpha comparison with an opaque control. Transparent Glass is a separate film feature. |
| `ambient_occlusion` | N | D | P2. Verify distance, local/global modes and ray-trace capability by GPU backend. |
| `absorption_volume` | P | - | Connect arbitrary graphs to grid volumes; verify attenuation with depth. Mesh volume output is not grid binding. |
| `scatter_volume` | P | - | Connect arbitrary graphs to grid volumes; verify phase functions, density and lighting. |
| `volume_coefficients` | P | - | Bind to user grid data; test extinction, scattering and emission independently. |
| `principled_volume` | P | W | Fixed preset is exercised; no editable graph on grid volumes. Test named channels, temperature and emission with public graph binding. |
| `principled_hair_bsdf` | M | - | No native hair geometry/material pipeline. Add strand assets and verify model/parameterization. |
| `hair_bsdf` | M | - | No native hair geometry/material pipeline. Verify reflection/transmission on strands. |
| `geometry` | P | E | P2 checks normal-output variation. No Pointiness/Random Per Island attributes are assembled; verify exact normals and the missing outputs. |
| `texture_coordinate` | P | E | P2 checks variation, not value correctness. Instance/dupli data and normalized Generated-coordinate semantics remain incomplete. |
| `uvmap` | P | E | P2 checks variation, not UV orientation. Only one standard UV stream; no named layers, independent corner input, or instance UVs. |
| `light_path` | N | D | P2 distinguishes camera and reflected rays in a user graph. Cover remaining ray kinds and bounce counters. |
| `light_falloff` | P | - | No user graph binding to lights; expose it and measure distance attenuation. |
| `object_info` | P | - | Color, Alpha, object Pass ID and Random are wired. Material Index is not; Location is camera-relative internally. Validate the random ID conversion and test cache updates. |
| `particle_info` | M | - | No Cycles particle-instance payload; add attributes or mark user feature unsupported. |
| `hair_info` | M | - | No native strand payload; supply intercept, radius and strand data. |
| `point_info` | M | - | No native Cycles point-cloud payload; supply per-point center, radius and identity data. |
| `volume_info` | P | W | Fixed preset uses flame; no arbitrary named channels or user graph binding to grids. |
| `vertex_color` | M | - | Mesh IPC contains no vertex/corner color payload; add named layers and verify interpolation. |
| `value` | N | D | P1. Verify signed scalar, HDR and linked output; wire-variant tests do not test a shader node. |
| `color` | N | D | P1. Verify linear RGB and values outside display range. |
| `add_closure` | N | D | P2. Verify summed radiance with two different closures. |
| `mix_closure` | N | D | P2. Two-color result at 0.5 asserted. Add factor endpoints and spatially connected factor. |
| `invert` | N | D | P1. Verify factor endpoints and nontrivial input numerically. |
| `mix` | N | D | P1. Verify legacy blend modes and clamps. |
| `mix_color` | N | D | P1. Current AOV uses identical endpoints; gradient only tests color dominance. Verify different endpoints, factor and blend modes. |
| `mix_float` | N | D | P1. Verify linear mixing and clamp behavior. |
| `mix_vector` | N | D | P1. Verify a uniform factor over all components. |
| `mix_vector_non_uniform` | N | D | P1. Verify distinct factors per component. |
| `combine_color` | N | D | P1. Verify RGB/HSV/HSL modes. |
| `combine_xyz` | N | D | P1. Only constant coordinates involved in texture clipping. Assert all three components independently. |
| `gamma` | N | D | P1. Verify identity, gamma sweep and boundaries. |
| `brightness_contrast` | N | D | P1. Verify nontrivial brightness and contrast response. |
| `separate_color` | N | D | P1. Verify channel ordering and color mode conversion. |
| `separate_xyz` | N | D | P1. Used in fixed background; assert X/Y/Z on a user graph. |
| `get_vector_component` | N | D | P1. Verify valid and out-of-range indices. |
| `hsv` | N | D | P1. Verify hue wrap, zero saturation and value scaling. |
| `attribute` | P | - | Attribute selector exists; no generic geometry attribute payload. Add named data, scopes, and missing-value diagnostics. |
| `camera_info` | N | D | P2. Verify view vector, distance and depth under both projections. |
| `fresnel` | N | D | P2. Verify IOR and normal-incidence/grazing response. |
| `layer_weight` | N | D | P2. Verify Facing/Fresnel versus view angle and blend. |
| `wireframe` | N | D | P2. Verify width in world and pixel modes. |
| `wavelength` | N | D | P1. Verify visible wavelengths and boundaries. |
| `blackbody` | N | D | P1. Verify warm/cool response across distinct Kelvin inputs. |
| `map_range` | N | D | P1. Verify modes, clamping and degenerate ranges. `Clamp` is supported as a constant; do not assume dynamic bool links. |
| `vector_map_range` | N | D | P1. Verify independent component ranges and clamp. |
| `clamp` | N | D | P1. Verify min/max and range modes with reversed endpoints. |
| `math` | N | E | P1 multiplication operands also pass a subtraction mutant. Isolate operations with discriminating inputs and exercise dynamic SVM. |
| `boolean_math` | N | D | P1. Verify truth tables using int32 inputs/outputs as registered by Cycles; check cross-type links separately. |
| `integer_math` | N | E | P1 compares different input pairs; both branches can be addition and still pass. Use identical inputs and known outputs for each operation. |
| `vector_math` | N | D | P1. Verify scalar/vector outputs, zero normalization and representative ops. |
| `vector_rotate` | N | D | P1. Verify rotation type, pivot and inverse. |
| `vector_transform` | N | E | P1 identity transform passes unchanged input. Use a nonidentity transform and distinguish point/vector/normal outputs. |
| `bump` | N | D | P2. Render a nonconstant height map and assert normal/light response with an explicit normal chain. |
| `rgb_curves` | N | D | P1. Sample-table path exists; verify interpolation, HDR, bounds and extrapolation. |
| `vector_curves` | N | D | P1. Verify independent components, endpoint and extrapolation. |
| `float_curve` | N | D | P1. Verify scalar interpolation and extrapolation. |
| `rgb_ramp` | N | D | P1. Large 1024-element constant data rendered; verify distinct stops, interpolation and Alpha. |
| `set_normal` | N | D | P2. Verify the downstream surface uses the changed normal. |
| `normal_map` | P | D | P2. One standard UV stream can generate tangents in Cycles. Add named layers and test tangent/object/world and OpenGL/DirectX. |
| `radial_tiling` | N | D | P1. Verify repeated sectors, normalization and seams. |
| `tangent` | P | - | Named UV/tangent data is not transported. Verify generated/radial paths before adding missing layers. |
| `bevel` | N | D | P2. Verify true curved normal response at a sharp edge and check GPU feature support. |
| `displacement` | P | - | Bump/True/Both are wired. No adaptive subdivision and no silhouette or mode-switch regression. |
| `vector_displacement` | P | - | Bump/True/Both are wired. Named tangent inputs and adaptive subdivision are missing; verify actual movement. |
| `raycast` | P | D | P2 verifies hit/miss. Dynamic hit attributes are not represented; other fixed outputs still need coverage. |
| `scene_time` | P | - | Seconds and Frame are both wired to the same scalar; independent values and targeted tests are missing. |
| `aov_output` | P | D | Named Color AOV verified. Value lacks an equivalent assertion. Only one pass/name per render, with clamped sRGB RGBA8 output, not raw signed/HDR values. Add raw and simultaneous pass output. |
| `image_texture` | P | D | Single-image binding, replacement, repeat/clip asserted. AUTO and UNASSOCIATED are mapped to CHANNEL_PACKED; this is not upstream premultiplied filtering. IGNORE does not force opacity. No UDIM or animation. |
| `environment_texture` | P | - | Worker can bind it in a world graph; public typed world binding remains absent. No animation or arbitrary colorspace; raw image loader omits upstream Alpha handling. |

## Not public or not implemented

- **U `ies_light`**: not in the allowlist, no worker IES asset binding. Use an asset ID rather than a worker file path if implemented.
- **U `osl`**: explicitly rejected. Keep CPU OSL fallback disabled. Not counted among the 97 fixed creatable names.
- `output`: implicit graph node 0; used by the tests. `mix_closure_weight` and dynamic `convert_*` are compiler helpers, not public task rows. The former is generated by the closure compiler; the latter does not imply that all upstream connection conversions are accepted by the project API.

## Render and Scene Parity

This is a feature checklist, not a percentage of the entire engine. Capabilities under a partial subsystem may be entirely missing when considered individually.

| Feature | State | Evidence / remaining gap |
|---|---|---|
| GPU SVM tracing, GPU pass extraction and display resolve | Complete for the shipped single-GPU path | No CPU rendering fallback. This does not establish hardware parity. Host builds graphs, transfers data and reads back pixels. |
| Transparent Film / Holdout | Basic switch and closure complete; film options partial | The switch reaches Cycles. Transparent Glass and its roughness threshold are absent. No dedicated alpha regression. |
| Scene Time and Object Info | Partial | Seconds and Frame share one `float`; Material Index is not set. Out-of-range `objectRandomId` can reach an unchecked float-to-unsigned conversion. |
| World graphs | Partial | Worker accepts a graph; the public field misleadingly named `worldShaderGraphXml` requires the internal binary format. A texture reference can resolve as either an ArtStore ID or a legacy slot, producing ambiguous bindings. |
| Displacement | Partial | Bump/True/Both modes reach Cycles. Adaptive subdivision and a silhouette/mode-switch GPU regression are missing. |
| Texture Alpha | Partial | AUTO/UNASSOCIATED bypass incorrect division, but this does not reproduce premultiplied filtering. The raw loader still does not force opacity for IGNORE. ASSOCIATED requires correctly premultiplied input. |
| SVM compile diagnostics | Partial | Current upstream stack-error messages can be propagated; this is log matching, not a structured compiler error API. No targeted stack-overflow and recovery test. |
| Scene geometry and attributes | Partial | Triangle meshes, transforms and one standard UV stream exist. Named general attributes, named/corner UV layers, vertex color, per-face material, hair, points and particles are not bridged. |
| Cameras and motion | Partial | Perspective and orthographic paths exist. Panoramic/stereo cameras, depth of field and motion blur are not exposed. |
| Lights, world and volumes | Partial | Fixed sun/point/spot graphs and volume presets exist. User light graphs, area lights, IES and arbitrary grid-volume graph mounting are missing. |
| Film passes and AOV | Partial | Seven pass kinds, one selected pass/name per request. No simultaneous pass output, Cryptomatte, motion vectors, or most other upstream passes. |
| Raw linear Float32/HDR readback | Not implemented | `readbackRgba32f()` converts the existing sRGB-encoded UNORM8 image into float elements. Signed/HDR data and precision lost in GPU resolve cannot be recovered. |
| Device selection and denoising | Partial | Host requests Auto and selects one GPU. No public explicit device or multi-GPU output. Denoising is OptiX-only; there is no CPU fallback. |
| CPU rendering and CPU OSL | Deliberately unsupported | Do not add a CPU fallback. OSL is not included in the fixed-name GPU node count. |

## Prioritized Tasks

- [ ] **P0: Bump IPC version.** The header and material/instance records changed but the version remained `7`. Reject mixed old/new processes during the existing version handshake.
- [ ] **P0: Fix silent wrong output.** Implement Ignore and correct filtering for straight Alpha without CPU rendering fallback. Validate random ID domain and type. Exercise SVM exhaustion and worker recovery; keep valid black materials covered.
- [ ] **P1: Expose a typed world graph.** Remove the XML-named binary field and ambiguous texture ID/slot lookup. Verify camera, lighting and reflections separately.
- [ ] **P1: Preserve linear output.** Add a true float target/readback path, assert values below zero and above one, and test numerical AOVs and simultaneous passes. Do not use RGBA8-to-float conversion as a raw rendering result.
- [ ] **P1: Finish scene data.** Add independent frame/time, material metadata, generic attributes, named UV/color layers and native point/hair/particle records. Add GPU tests for transparent film and true displacement and expose adaptive subdivision with an explicit GPU policy.
- [ ] **P1: Finish remaining graph bindings.** Add user light and grid-volume graphs, dynamic Raycast attributes, and IES assets. Replace the sky LUT host precomputation if GPU-only is extended to asset generation as well as tracing. Preserve the no-CPU-rendering policy.
- [ ] **P2: Strengthen acceptance tests.** Improve the seven weak cases in the matrix, exercise dynamic operands to avoid constant folding, and test the added P0/P1 APIs directly. Investigate the 91-second Part 2 outlier if it recurs.
- [ ] **P2: Document connection semantics and higher-level adapter limits.** Use explicit `emission` for numeric-to-closure links. Test supported mixed socket types. `BrushedMetalTexture` lowers to generic noise, `GradientTexture` ignores direction in the convenience graph, and high-level Color Ramp lowers to two samples; these are not missing native SVM node types.

## Sources

- Node registry/validation: `src/cycles_shader_graph.h`, `src/cycles_graph_data.h`, `src/cycles_graph_wire.h`, `third_party/cycles/src/scene/shader_nodes.cpp`.
- Transport/application: `src/cycles_ipc_protocol.h`, `src/stucanvas.graphics.cpp`, `src/cycles_worker_main.cpp`. Default displacement: `third_party/cycles/src/scene/shader.cpp`. Host sky LUT: `third_party/cycles/src/scene/image_sky.cpp`.
- Current evidence: `tests/cycles_node_acceptance_part1_tests.cpp`, `tests/cycles_node_acceptance_part2_tests.cpp`, `tests/cycles_native_art_tests.cpp`, `tests/backend_tests.cpp`, and `tests/cycles_graph_wire_tests.cpp`. The full run used `ctest --test-dir build-clang-cycles --output-on-failure --timeout 120`. Preview programs are not CTest acceptance cases.

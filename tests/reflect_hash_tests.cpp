#include "detail_reflect_hash.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

import stucanvas;

namespace {

using stucanvas::reflect::allFiniteReflect;
using stucanvas::reflect::Hash128;
using stucanvas::reflect::NoHash;
using stucanvas::reflect::ReflectHasher;

struct PaddedStruct {
    std::uint8_t a{0};
    // 7 bytes padding
    double b{0.0};
    std::uint8_t c{0};
    // 7 bytes padding
};

struct BasePart {
    int baseId{7};
    double weight{1.25};
};

class NonAggregateDerived : public BasePart {
public:
    NonAggregateDerived(int id, double w, std::string tag, int secret, int ignored)
        : BasePart{id, w}, tag_(std::move(tag)), secret_(secret), ignored_{ignored} {}

    void setSecret(int s) { secret_ = s; }
    void setIgnored(int ig) { ignored_.value = ig; }

private:
    std::string tag_;
    int secret_{0};
    NoHash<int> ignored_{0};
};

struct SkippedMeta {
    int counter{0};
};

} // namespace

template <>
struct stucanvas::reflect::SkipHash<SkippedMeta> : std::true_type {};

namespace {

struct WithSkippedAndContainers {
    SkippedMeta meta{};
    std::vector<double> values{};
    std::optional<std::string> label{};
    std::variant<int, double, std::string> payload{0};
    std::map<std::string, int> kv{};
    std::set<int> flags{};
    std::pair<int, double> pairVal{1, 2.5};
    std::tuple<bool, std::uint32_t, float> tupVal{true, 99U, -0.0f};
};

struct CustomCtx {
    double scale{1.0};
};

struct ScaledVal {
    double raw{0.0};
};

} // namespace

template <>
struct stucanvas::reflect::HashAdapter<ScaledVal, CustomCtx> {
    static void hash(ReflectHasher& h, const ScaledVal& v, const CustomCtx& ctx) noexcept {
        h.addDoubleQuantized(v.raw * ctx.scale);
    }
};

namespace {

template <typename T>
Hash128 hashOf(const T& v) {
    ReflectHasher h;
    h.add(v);
    return h.finish128();
}

void testPaddingInvariance() {
    alignas(PaddedStruct) unsigned char buf1[sizeof(PaddedStruct)];
    alignas(PaddedStruct) unsigned char buf2[sizeof(PaddedStruct)];
    std::memset(buf1, 0xAA, sizeof(buf1));
    std::memset(buf2, 0x55, sizeof(buf2));

    auto* p1 = new (buf1) PaddedStruct{.a = 3, .b = 42.5, .c = 9};
    auto* p2 = new (buf2) PaddedStruct{.a = 3, .b = 42.5, .c = 9};

    assert(hashOf(*p1) == hashOf(*p2));
    p2->c = 10;
    assert(hashOf(*p1) != hashOf(*p2));
}

void testPrivateInheritanceAndNoHash() {
    NonAggregateDerived a(1, 2.0, "alpha", 100, 1);
    NonAggregateDerived b(1, 2.0, "alpha", 100, 9999);
    // NoHash<int> ignored_ must NOT affect hash
    assert(hashOf(a) == hashOf(b));

    // Private member secret_ MUST affect hash
    b.setSecret(101);
    assert(hashOf(a) != hashOf(b));

    // Inherited base member MUST affect hash
    NonAggregateDerived c(2, 2.0, "alpha", 100, 1);
    assert(hashOf(a) != hashOf(c));
}

void testFloatCanonicalization() {
    assert(hashOf(-0.0) == hashOf(+0.0));
    assert(hashOf(-0.0f) == hashOf(+0.0f));
    assert(hashOf(std::numeric_limits<double>::quiet_NaN()) ==
           hashOf(-std::numeric_limits<double>::quiet_NaN()));
    assert(hashOf(1.0) != hashOf(1.0 + 1e-12));
}

void testContainersSkipAndAdapter() {
    WithSkippedAndContainers x{};
    x.meta.counter = 1;
    x.values = {1.0, -0.0, 3.5};
    x.label = "ok";
    x.payload = std::string("hello");
    x.kv = {{"a", 1}, {"b", 2}};
    x.flags = {3, 7};

    WithSkippedAndContainers y = x;
    y.meta.counter = 99999; // SkipHash<SkippedMeta>
    y.values[1] = +0.0;     // -0.0 == +0.0
    std::get<2>(y.tupVal) = +0.0f;
    assert(hashOf(x) == hashOf(y));

    y.payload = 42;
    assert(hashOf(x) != hashOf(y));

    // Context HashAdapter
    const CustomCtx ctx1{.scale = 10.0};
    const CustomCtx ctx2{.scale = 20.0};
    ReflectHasher h1, h2, h3;
    h1.add(ScaledVal{2.0}, &ctx1);
    h2.add(ScaledVal{1.0}, &ctx2);
    h3.add(ScaledVal{2.0}, &ctx2);
    assert(h1.finish128() == h2.finish128());
    assert(h1.finish128() != h3.finish128());
}

void testAllFiniteReflect() {
    WithSkippedAndContainers ok{};
    ok.values = {1.0, 2.0, 3.0};
    ok.payload = 5.5;
    assert(allFiniteReflect(ok));

    WithSkippedAndContainers bad = ok;
    bad.values.push_back(std::numeric_limits<double>::infinity());
    assert(!allFiniteReflect(bad));

    WithSkippedAndContainers badVar = ok;
    badVar.payload = std::numeric_limits<double>::quiet_NaN();
    assert(!allFiniteReflect(badVar));
}

void testStormReflectedHashes() {
    using namespace stucanvas::storm;

    // 1. Regression for real bug caught by reflection migration:
    // FluidScene3D::updateSphereEmitterAt coupleRate* fields must affect contentHashHex.
    FluidSphereEmitterDesc baseDesc{
        .position = {0.0, 0.2, 0.0},
        .radius = 0.15,
        .velocity = {0.0, 2.0, 0.0},
        .temperature = 1.5,
        .fuel = 1.0,
        .smoke = 0.8,
        .coupleRateVelocity = 2.0,
        .coupleRateTemperature = 2.0,
        .coupleRateFuel = 2.0,
        .coupleRateSmoke = 2.0,
        .enabled = true,
    };
    FluidSphereEmitterDesc modDesc = baseDesc;
    modDesc.coupleRateSmoke = 9.0;

    const auto fA = FluidScene3D{}
                        .addSphereEmitter("e", baseDesc)
                        .updateSphereEmitterAt(4U, "e", baseDesc);
    const auto fB = FluidScene3D{}
                        .addSphereEmitter("e", baseDesc)
                        .updateSphereEmitterAt(4U, "e", modDesc);
    assert(fA.contentHashHex(8U, 1.0 / 60.0) != fB.contentHashHex(8U, 1.0 / 60.0));

    // 2. PhysicsScene3D NoHash<workerThreads> and SkipHash<PhysicsCachePolicy> invariants
    const auto s1 = PhysicsScene3D{}
                        .withWorkerThreads(1U)
                        .withCache(PhysicsCachePolicy{.cacheDirectory = "/tmp/cache_a"})
                        .addBody("box", RigidBody3DDesc{.massKg = 2.0});
    const auto s2 = PhysicsScene3D{}
                        .withWorkerThreads(8U)
                        .withCache(PhysicsCachePolicy{.cacheDirectory = "/tmp/cache_b"})
                        .addBody("box", RigidBody3DDesc{.massKg = 2.0});
    assert(s1.contentHashHex(10U) == s2.contentHashHex(10U));

    const auto s3 = PhysicsScene3D{}
                        .withWorkerThreads(1U)
                        .addBody("box", RigidBody3DDesc{.massKg = 2.5});
    assert(s1.contentHashHex(10U) != s3.contentHashHex(10U));
}

void testShadowReflectedCacheInvalidation() {
    using namespace stucanvas::shadow;
    clearShadowCache();

    const CompileConfig cfg{.widthPx = 256.0, .heightPx = 128.0};

    auto makeTree = [](double skewDeg) {
        return Box(Text("Reflect Cache")
                       .style(Style{}
                                  .fontSize(Length::px(18.0))
                                  .color(Color{240, 240, 250, 255})
                                  .skew(Angle::fromDegrees(skewDeg), Angle::fromDegrees(0.0))))
            .style(Style{}
                       .width(Length::px(200.0))
                       .height(Length::px(80.0))
                       .background(Color{24, 30, 44, 255}));
    };

    const auto doc1 = compileToSvgX(makeTree(0.0), cfg);
    const auto st1 = shadowCacheStats();
    const auto doc2 = compileToSvgX(makeTree(0.0), cfg);
    const auto st2 = shadowCacheStats();
    assert(st2.subtreeHits > st1.subtreeHits);
    (void)doc1;
    (void)doc2;

    const auto doc3 = compileToSvgX(makeTree(12.5), cfg);
    const auto st3 = shadowCacheStats();
    assert(st3.subtreeMisses > st2.subtreeMisses);
    (void)doc3;
}

void testReflectedSchema() {
    struct A { std::uint32_t mass; };
    struct B { std::uint32_t speed; };
    struct C { float mass; };
    struct Grid { int id; int cells[2][2]; };
    assert(hashOf(A{}) != hashOf(B{}));
    assert(hashOf(A{}) != hashOf(C{}));
    Grid a{1, {{1, 2}, {3, 4}}}, b = a;
    b.id = 42;
    assert(stucanvas::reflect::equalExcluding<"id">(a, b));
    b.cells[1][1] = 5;
    assert(!stucanvas::reflect::equalExcluding<"id">(a, b));
}

void testPhysicsCacheIntegrity() {
    using namespace stucanvas::storm;
    namespace fs = std::filesystem;
    const auto root = fs::temp_directory_path()/("stucanvas_integrity_"+std::to_string(::getpid()));
    if (!fs::create_directory(root)) throw std::runtime_error("temporary test directory exists");
    const PhysicsCachePolicy policy{.cacheDirectory=root.string(), .autoPruneOnWrite=false};
    const auto scene = PhysicsScene3D{}.withCache(policy).addBody("body", RigidBody3DDesc{});
    const auto cold = scene.simulate(5);
    assert(!cold.fromDiskCache && scene.simulate(5).fromDiskCache);
    // Thread count is excluded from the key but must be validated even on a hit.
    bool invalidWorkers = false;
    try { (void)scene.withWorkerThreads(UINT32_MAX).simulate(5); }
    catch (const std::invalid_argument&) { invalidWorkers=true; }
    assert(invalidWorkers && scene.withWorkerThreads(1).simulate(5).fromDiskCache);
    auto damage = [](const fs::path& path) {
        std::fstream file(path, std::ios::binary | std::ios::in | std::ios::out);
        file.seekg(-1, std::ios::end);
        const int last = file.get();
        assert(last != std::char_traits<char>::eof());
        file.seekp(-1, std::ios::end);
        file.put(static_cast<char>(last ^ 1));
        assert(file.good());
    };
    damage(cold.cacheFilePath);
    assert(!scene.simulate(5).fromDiskCache && scene.simulate(5).fromDiskCache);
    auto step = [&] {
        PhysicsWorld2D world({.cacheDirectory=root.string()});
        world.addBody(RigidBody2DDesc{});
        (void)world.step(3);
        return world.cacheHits();
    };
    assert(step()==0 && step()==1);
    for (const auto& entry : fs::directory_iterator(root))
        if (entry.path().extension()==".bin") damage(entry.path());
    assert(step()==0 && step()==1);
    assert(inspectPhysicsCache(root.string()).entryCount==2);
    // A rejected command must never poison the deferred replay queue or its key.
    auto continueWorld = [&](bool reject) {
        PhysicsWorld2D world({.cacheDirectory=root.string()});
        const auto id = world.addBody(RigidBody2DDesc{});
        (void)world.step(3);
        assert(world.cacheHits()==1);
        if (reject) {
            bool rejected=false;
            try { world.setVelocity(id,{std::numeric_limits<double>::infinity(),0},0); }
            catch (const std::invalid_argument&) { rejected=true; }
            assert(rejected);
        }
        world.setVelocity(id,{1,0},0);
        const auto x=world.step(2)[0].position[0];
        assert(world.cacheHits()==(reject ? 1U : 2U));
        return x;
    };
    const auto replayed = continueWorld(true);
    assert(replayed>0 && continueWorld(false)==replayed);
    // Deferred replay + partial batch failure must not publish the failed step.
    const auto dir = root/"failed-step";
    const PhysicsWorld3DConfig cfg{.gravityMps2={0,0,0},.workerThreads=1,.cacheDirectory=dir.string()};
    auto init = [&] {
        PhysicsWorld3D w(cfg);
        w.addBody({.linearVelocity={1,0,0},.linearDamping=0});
        w.addForceField({.kind=ForceField3DKind::Drag,.strength=2e38,.gustFrequencyHz=62.5,.gustAmplitude=2});
        (void)w.step(1,0.01);
        return w;
    };
    {
        auto coldWorld=init();
        assert(coldWorld.cacheMisses()==1);
    }
    auto hot=init();
    assert(hot.cacheHits()==1);
    const auto snapshot=hot.states()[0].position;
    bool failed=false;
    try { (void)hot.step(2,0.01); } catch (const std::runtime_error&) { failed=true; }
    assert(failed && hot.stepCount()==1 && hot.states()[0].position==snapshot);
    assert(std::distance(fs::directory_iterator(dir),fs::directory_iterator{})==1);
    auto clean=init();
    assert(clean.cacheHits()==1 && clean.states()[0].position==snapshot);
    (void)clean.step(1,0.01);
    assert(clean.stepCount()==2 && clean.cacheMisses()==1);
    const auto unrelated = root/"rigid3d"/"notes.txt";
    std::ofstream(unrelated) << "preserve";
    clearPhysicsCache(root.string());
    assert(fs::exists(unrelated) && inspectPhysicsCache(root.string()).entryCount==0);
    fs::remove_all(root);
}

void testDynamicCacheInputs() {
    using namespace stucanvas::shadow;
    using namespace stucanvas::svgx;
    const CompileConfig cfg{.widthPx = 200, .heightPx = 100};
    std::string label = "first";
    const auto tree = Box(Canvas([&](const LayoutRect&, SvgXGroup& group) {
        group.children.emplace_back().id = label;
    }).width(Length::px(80)).height(Length::px(40)));
    const auto before = compileToSvgX(tree, cfg);
    label = "other";
    const auto after = compileToSvgX(tree, cfg);
    assert(before.findByIdPrefix("first").size()==1);
    assert(after.findByIdPrefix("other").size()==1 && after.findByIdPrefix("first").empty());

    namespace fs = std::filesystem;
    const auto root = fs::temp_directory_path()/("stucanvas_typst_cache_"+std::to_string(::getpid()));
    if (!fs::create_directory(root)) throw std::runtime_error("temporary test directory exists");
    const auto dep = root/"width.txt";
    const auto main = root/"layout.typ";
    const std::string src = R"(#let load = read
#set page(width: int(load("width.txt")) * 1pt, height: 60pt, margin: 0pt)
Hello)";
    std::ofstream(main) << src;
    std::ofstream(dep) << "120";
    const auto stamp = fs::last_write_time(dep);
    const SvgXRect rect{.maxX=240, .maxY=240};
    auto stringDoc = [&]{ return createSVGXFromTypstString({.typstUtf8=src, .targetCanvasRect=rect, .rootDir=root.string()}); };
    auto fileDoc = [&]{ return createSVGXFromTypstFile({.filePath=main.string(), .targetCanvasRect=rect}); };
    auto scale = [](const SvgXDocument& doc){ return std::get<SvgXGroup>(doc.root.payload).transform.sx; };
    const double a = scale(stringDoc()), b = scale(fileDoc());
    std::ofstream(dep) << "240";
    fs::last_write_time(dep,stamp);
    assert(a>0 && b>0 && std::abs(scale(stringDoc())/a-0.5)<1e-5);
    assert(std::abs(scale(fileDoc())/b-0.5)<1e-5);
    fs::remove_all(root);
}

void testCArrayAddExcludingAndArtStore() {
    // 1. C-style arrays (used inside OptixInstance / GPU POD tables) + addExcluding
    struct CArrayEntity {
        std::uint32_t id{0};
        float transform[12]{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
        std::uint32_t flags{0};
    };
    CArrayEntity e1{.id = 1, .flags = 7};
    CArrayEntity e2{.id = 999, .flags = 7};
    e1.transform[3] = -0.0f;
    e2.transform[3] = +0.0f;

    ReflectHasher ha, hb, hc;
    ha.addExcluding<"id">(e1);
    hb.addExcluding<"id">(e2);
    assert(ha.finish128() == hb.finish128());
    assert((stucanvas::reflect::equalExcluding<"id">(CArrayEntity{.id = 1, .flags = 7},
                                                     CArrayEntity{.id = 999, .flags = 7})));
    assert(!(stucanvas::reflect::equalExcluding<"id">(CArrayEntity{.id = 1, .flags = 7},
                                                      CArrayEntity{.id = 1, .flags = 8})));

    e2.transform[11] = 2.5f;
    hc.addExcluding<"id">(e2);
    assert(ha.finish128() != hc.finish128());

    // 2. ReflectStdHash functor
    stucanvas::reflect::ReflectStdHash<PaddedStruct> stdHasher{};
    assert(stdHasher(PaddedStruct{.a = 1, .b = 2.0, .c = 3}) ==
           stdHasher(PaddedStruct{.a = 1, .b = 2.0, .c = 3}));

    // 3. Real ArtStore bug-fix regression: wrapU / minFilter must affect TextureAsset contentHash
    stucanvas::art::ArtStore store;
    const std::vector<std::uint8_t> pixels = {255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255};
    const std::uint32_t texA = store.addTextureRgba8({
        .width = 2,
        .height = 2,
        .rgba = pixels,
        .wrapU = stucanvas::art::TextureWrap::Repeat,
        .minFilter = stucanvas::art::TextureFilter::Linear,
    });
    const std::uint32_t texB = store.addTextureRgba8({
        .width = 2,
        .height = 2,
        .rgba = pixels,
        .wrapU = stucanvas::art::TextureWrap::ClampToEdge,
        .minFilter = stucanvas::art::TextureFilter::Nearest,
    });
    const std::uint32_t texA2 = store.addTextureRgba8({
        .width = 2,
        .height = 2,
        .rgba = pixels,
        .wrapU = stucanvas::art::TextureWrap::Repeat,
        .minFilter = stucanvas::art::TextureFilter::Linear,
    });
    assert(texA != texB);
    assert(texA == texA2);
    assert(store.findTexture(texA)->contentHash != store.findTexture(texB)->contentHash);
}

} // namespace

int main() {
    testPaddingInvariance();
    testPrivateInheritanceAndNoHash();
    testFloatCanonicalization();
    testContainersSkipAndAdapter();
    testAllFiniteReflect();
    testStormReflectedHashes();
    testShadowReflectedCacheInvalidation();
    testReflectedSchema();
    testPhysicsCacheIntegrity();
    testDynamicCacheInputs();
    testCArrayAddExcludingAndArtStore();
    std::cout << "[PASS] stucanvas_reflect_hash_tests (C++26 P2996 <meta>)\n";
    return 0;
}

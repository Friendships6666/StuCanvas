#include <vector>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "../src/storm_fea_geometry.h"

import stucanvas;

using namespace stucanvas::storm;

namespace {
void requireInvalid(auto action) {
    try {
        action();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("expected invalid_argument");
}

void checkMpcSupport() {
    if (!calculixBackendAvailable()) return;
    using P = std::array<double, 3>;
    const P left{0, 0, 0}, right{1, 0, 0};
    const auto base = FeaScene3D{}.withHexBoxMesh(2, 1, 1, left, {1, 0.1, 0.1}, false)
        .withFixedBox(left, {0, 0.1, 0.1})
        .withForceBox({1, 0.1, 0.1}, {1, 0.1, 0.1}, {1000, 0, 0}).withCache({.enabled = false});
    const auto beam = FeaScene3D{}.withHexBoxMesh(2,1,1,left,{1,0.1,0.1},false)
        .withFixedBox(left,{0,0.1,0.1}).withCache({.enabled=false});
    const P end{1,0.1,0.1};
    VelocityField2D wind{.nx=3,.ny=1,.uxMps={2,0,100},.uyMps={0,3,0},.solidMask={0,0,1}};
    // x-normal face: y-parallel flow contributes zero. One of two fluid samples loads the face.
    const auto drag = beam.withFluidLoadFromOpenFoam(wind,right,end,2).solve();
    const auto direct = beam.withForceBox(right,end,{0.02,0,0}).solve();
    assert(direct.maxDisplacementMeters>0 && drag.displacementsMeters==direct.displacementsMeters);
    assert(beam.withFluidLoadFromOpenFoam(wind,right,right,2).contentHashHex()==beam.contentHashHex());
    wind.uyMps.clear();
    requireInvalid([&]{ (void)beam.withFluidLoadFromOpenFoam(wind,right,end); });
    const auto thermal=beam.withAnalysis(FeaAnalysisKind::ThermalMechanical).withTemperatureDelta(20);
    const auto warm=thermal.solve();
    const auto warmer=thermal.withInitialTemperature(320).solve();
    assert(std::abs(warm.maxTemperatureK-313.15)<1e-9 && warmer.maxTemperatureK==340);
    assert(warm.maxDisplacementMeters>0 && std::abs(warm.maxDisplacementMeters-warmer.maxDisplacementMeters)<1e-9);
    const auto transient = base.withAnalysis(FeaAnalysisKind::DynamicTransient)
        .withDynamicTime(5e-7,2e-6).solve();
    assert(transient.dynamicFrames.size()==4);
    assert(std::abs(transient.dynamicFrames.back().timeSeconds-2e-6)<1e-13);
    std::cout << "FEA projected load and sub-microsecond transient passed\n";
    auto solve = [&](P a, P b) {
        return base.withMpcEquation(a, a, 1, 1, b, b, 1, -1).solve();
    };
    const auto f = solve(left, right);
    const auto r = solve(right, left);
    assert(f.maxDisplacementMeters > 0 && f.nodeCount() == 12);
    assert(f.displacementsMeters == r.displacementsMeters);
    for (std::size_t i = 0; i < f.nodeCount(); ++i) {
        if (f.restPositionsXyz[3*i+1] == 0 && f.restPositionsXyz[3*i+2] == 0 &&
            f.restPositionsXyz[3*i] != 0.5)
            assert(std::abs(f.displacementsMeters[3*i]) < 1e-12);
    }
    requireInvalid([&] { (void)base.withMpcEquation(left,left,1,1,right,{1,0.1,0.1},1,-1).solve(); });
    std::cout << "MPC support and term exchange passed\n";
}

void checkMaterials() {
    if (!calculixBackendAvailable()) return;
    const auto cube=FeaScene3D{}.withHexBoxMesh(1,1,1,{0,0,0},{1,1,1},false)
        .withCache({.enabled=false});
    const auto shear=cube.withFixedBox({0,0,0},{1,0,1})
        .withAnalysis(FeaAnalysisKind::StaticNonlinear);
    auto shearTest=[&](FeaMaterialDesc m, double amount) {
        return shear.withMaterial(m).withDisplacementBox({0,1,0},{1,1,1},{amount,0,0}).solve();
    };
    auto rubber=makeFeaMaterial(FeaMaterialPreset::SiliconeRubber);
    for (auto kind : {FeaMaterialKind::HyperelasticNeoHookean,FeaMaterialKind::HyperelasticMooneyRivlin,
                      FeaMaterialKind::HyperelasticArrudaBoyce}) {
        rubber.kind=kind;
        constexpr double gamma=0.2;
        double mu=2*rubber.mooneyC10Pa;
        if (kind==FeaMaterialKind::HyperelasticMooneyRivlin) mu+=2*rubber.mooneyC01Pa;
        if (kind==FeaMaterialKind::HyperelasticArrudaBoyce) {
            const double z=(3+gamma*gamma)/std::pow(rubber.arrudaLambdaM,2);
            mu=rubber.mooneyC10Pa*(1+z*(1./5+z*(11./175+z*(19./875+z*519./67375))));
        }
        const auto r=shearTest(rubber,gamma);
        std::cout << "Shear stress " << r.stressTensorPa[3] << " expected " << mu*gamma << "\n";
        assert(std::abs(r.stressTensorPa[3]/(mu*gamma)-1)<0.001);
    }
    rubber.arrudaLambdaM=1;
    requireInvalid([&]{(void)shearTest(rubber,0.2);});
    auto steel=makeFeaMaterial(FeaMaterialPreset::SteelA36);
    const auto plastic=shearTest(steel,0.5);
    std::cout << "J2 PEEQ " << plastic.maxPlasticStrain << " stress " << plastic.maxVonMisesPa << "\n";
    assert(plastic.maxPlasticStrain>0.2);
    assert(std::abs(plastic.maxVonMisesPa/(steel.yieldStressPa+steel.hardeningModulusPa*plastic.maxPlasticStrain)-1)<0.01);
    steel.kind=FeaMaterialKind::ViscoplasticCreep;
    steel.creepA=1e-25;
    const auto pull=cube.withMaterial(steel).withSymmetryPlane(0,0).withSymmetryPlane(1,0)
        .withSymmetryPlane(2,0).withForceBox({1,0,0},{1,1,1},{1e7,0,0});
    const auto shortRun=pull.withDynamicTime(.05,1).solve();
    const auto longRun=pull.withDynamicTime(.05,2).solve();
    std::cout << "Norton strain " << shortRun.maxPlasticStrain << " / " << longRun.maxPlasticStrain << "\n";
    assert(std::abs(shortRun.maxPlasticStrain/1e-4-1)<0.002);
    assert(std::abs(longRun.maxPlasticStrain/2e-4-1)<0.002);
    assert(std::abs(longRun.maxVonMisesPa/1e7-1)<0.002);
    const auto pressure=[](FeaScene3D model, double halfWidth) {
        return model.withFixedBox({0,0,0},{0,1,1})
            .withPressureBox({1,.5-halfWidth,.5-halfWidth},{1,.5+halfWidth,.5+halfWidth},{1,0,0},1e6)
            .withCache({.enabled=false}).solve();
    };
    assert(pressure(cube,0.01).maxDisplacementMeters>0);
    const auto tet=FeaScene3D{}.withTetMesh(TetMesh3D::boxGrid(1,1,1,{0,0,0},{1,1,1}));
    assert(pressure(tet,0.5).maxDisplacementMeters>0);
    auto flipped=TetMesh3D::boxGrid(1,1,1,{0,0,0},{1,1,1});
    const auto positive=flipped.tetIndices;
    std::swap(flipped.tetIndices[2],flipped.tetIndices[3]);
    assert(pressure(FeaScene3D{}.withTetMesh(flipped),0.5).tetIndices==positive);
    auto collapsed=flipped;
    auto nonfinite=flipped;
    nonfinite.nodePositionsXyz[0]=std::numeric_limits<double>::quiet_NaN();
    requireInvalid([&]{ (void)pressure(FeaScene3D{}.withTetMesh(nonfinite),0.5); });
    collapsed.tetIndices[2]=collapsed.tetIndices[1];
    requireInvalid([&]{ (void)pressure(FeaScene3D{}.withTetMesh(collapsed),0.5); });
    TetMesh3D sliver{.nodePositionsXyz={0,0,0,1,0,0,0,1,0,0.3,0.3,1e-12},.tetIndices={0,1,2,3}};
    requireInvalid([&]{ (void)FeaScene3D{}.withTetMesh(sliver).solve(); });
    requireInvalid([]{ (void)FeaScene3D{}.withHexBoxMesh(1,1,1,{0,0,0},{1,0,1},false); });
    TetMesh3D nested{.nodePositionsXyz={0,0,0, 1,0,0, 0,1,0, 0,0,1,
                                        .1,.1,.1, .2,.1,.1, .1,.2,.1, .1,.1,.2},
                     .tetIndices={0,1,2,3, 4,5,6,7}};
    requireInvalid([&]{ (void)FeaScene3D{}.withTetMesh(nested).solve(); });
    TetMesh3D overlap{.nodePositionsXyz={0,0,0, 1,0,0, 0,1,0, 0,0,1, 0.1,0.1,0.5},
                      .tetIndices={0,1,2,3, 2,1,0,4}};
    requireInvalid([&]{ (void)FeaScene3D{}.withTetMesh(overlap).solve(); });
    overlap.nodePositionsXyz.insert(overlap.nodePositionsXyz.end(),{0,0,-1});
    overlap.tetIndices.insert(overlap.tetIndices.end(),{0,1,2,5});
    requireInvalid([&]{ (void)FeaScene3D{}.withTetMesh(overlap).solve(); });
    overlap.tetIndices.resize(4);
    requireInvalid([&]{ (void)FeaScene3D{}.withTetMesh(overlap).solve(); });
    requireInvalid([&]{ (void)tet.addPart("ignored",flipped,{}).solve(); });
    auto soft=FeaMaterialDesc{.youngsModulusPa=1e7,.poissonsRatio=0.4999};
    auto axial=[&](FeaScene3D model) {
        return model.withCache({.enabled=false}).withMaterial(soft).withQuadraticElements(false)
            .withSymmetryPlane(0,0).withSymmetryPlane(1,0).withSymmetryPlane(2,0)
            .withPressureBox({1,0,0},{1,1,1},{1,0,0},1e4).solve();
    };
    const auto hex=axial(cube), t10=axial(tet);
    assert(hex.solvedElementKind==FeaElementKind::HexC3D20R && t10.solvedElementKind==FeaElementKind::TetC3D10);
    for (auto* r : {&hex,&t10}) {
        for (std::size_t i=0;i<r->nodeCount();++i)
            if (r->restPositionsXyz[3*i]==1) assert(std::abs(r->displacementsMeters[3*i]+0.001)<2e-7);
    }
    std::cout << "CGAL winding, Verdict quality and near-incompressible patch passed\n";
    const auto parts=FeaScene3D{}.addPart("one",TetMesh3D::boxGrid(1,1,1,{0,0,0},{1,1,1}),{})
        .addPart("two",TetMesh3D::boxGrid(1,1,1,{0,1,0},{1,2,1}),{});
    const auto bad=FeaScene3D{}.addPart("one",flipped,{})
        .addPart("two",TetMesh3D::boxGrid(1,1,1,{0,.99,0},{1,2,1}),{});
    requireInvalid([&]{(void)bad.withSurfaceContact("two","one").solve();});
    auto slip=[&](double slope) {
        const auto contact=parts.withQuadraticElements(false).withFixedBox({0,0,0},{1,0,1})
            .withSurfaceContact("two","one",0.3,1e10,slope)
            .withForceBox({0,2,0},{1,2,1},{1e3,-1e5,0}).withCache({.enabled=false}).solve();
        std::cout << "Contact pressure/shear/overclosure " << contact.maxContactPressurePa << " "
                  << contact.maxContactShearPa << " " << contact.maxContactOverclosureMeters << "\n";
        assert(contact.maxContactPressurePa>0 && contact.maxContactShearPa>0);
        assert(contact.maxContactShearRatio<=0.3001);
        assert(contact.maxContactOverclosureMeters>0);
        double ux=0;
        for (std::size_t i=0;i<contact.nodeCount();++i)
            if (contact.restPositionsXyz[3*i+1]==2) ux+=contact.displacementsMeters[3*i];
        return ux/4;
    };
    const auto low=slip(1e8), high=slip(1e9);
    // Displacement control permits full Coulomb sliding without a free rigid mode
    // (ux = 3 mm exceeds elastic stick limit mu*p/k_t to exercise sliding at mu = 0.2).
    const auto sliding=parts.withQuadraticElements(false).withFixedBox({0,0,0},{1,0,1})
        .withSurfaceContact("two","one",0.2,1e10,1e9)
        .withDisplacementBox({0,2,0},{1,2,1},{0.003,-0.0001,0})
        .withCache({.enabled=false}).solve();
    const double mu=sliding.maxContactShearRatio;
    std::cout << "Sliding shear/pressure " << mu << ", tangential displacement "
              << sliding.maxContactTangentialDisplacementMeters << "\n";
    assert(std::abs(mu-0.2)<0.005);
    assert(sliding.maxContactTangentialDisplacementMeters>1e-3);
    std::cout << "Contact tangential displacement " << low << " / " << high << "\n";
    assert(low>high && high>0);
    requireInvalid([&]{(void)parts.withSurfaceContact("bad","one").solve();});
    requireInvalid([&]{(void)parts.withTieContact("one","two").withSurfaceContact("two","one").solve();});
}

void checkDynamics() {
    const auto scene=PhysicsScene3D{}.withCache({.enabled=false}).withWorkerThreads(1).addBody("a",{});
    requireInvalid([&]{ (void)scene.addBody("a",{}).simulate(1); });
    requireInvalid([&]{ (void)scene.addJoint("a","missing",{}).simulate(1); });
    requireInvalid([&]{ (void)scene.applyForceAt(0,"missing",{1,0,0}).simulate(1); });
    requireInvalid([]{ (void)PhysicsScene2D{}.addBody("a",{}).addJoint("a","missing",{}).simulate(1); });
    {
        PhysicsWorld2D w2({.enableCache=false});
        requireInvalid([&]{ (void)w2.addBody({.shape={.kind=Shape2DKind::Circle,.radius=-0.1}}); });
        requireInvalid([&]{ (void)w2.addBody({.position={std::numeric_limits<double>::quiet_NaN(),0}}); });
        const auto b = w2.addBody({.shape={.kind=Shape2DKind::Circle,.radius=0.2}});
        requireInvalid([&]{ w2.setVelocity(b, {std::numeric_limits<double>::infinity(), 0.0}, 0.0); });
    }
    {
        PhysicsWorld2D w({.gravityMps2={0,0},.enableCache=false});
        constexpr double r=0.00025, density=1000;
        const auto disk=w.addBody({.shape={.kind=Shape2DKind::Circle,.radius=r},
                                   .density=density,.linearDamping=0});
        w.applyImpulse(disk,{std::acos(-1.0)*r*r*density,0});
        assert(std::abs(w.step(1)[0].linearVelocity[0]-1)<1e-5);
        requireInvalid([&]{(void)w.addBody({.density=0});});
        requireInvalid([&]{(void)w.addBody({.shape={.kind=Shape2DKind::Segment}});});
    }
    {
        auto response=[](Joint2DKind kind, double frequency, bool excite) {
            PhysicsWorld2D w({.gravityMps2={0,0},.enableCache=false});
            const auto fixed=w.addBody({.motionType=BodyMotionType::Static,.angleRad=-0.3});
            const auto free=w.addBody({.angleRad=0.7,.linearDamping=0,.angularDamping=0});
            (void)w.addJoint(fixed,free,{.kind=kind,.axis={1e-30,0},
                .springFrequencyHz=frequency,.springDampingRatio=0.8});
            if (excite) w.setVelocity(free,{1,0},1);
            const auto start=w.states()[1];
            const auto end=w.step(30,1.0/120)[1];
            if (!excite) {
                std::cout << "Box2D weld angle before/after " << start.angleRad << " / " << end.angleRad << "\n";
                assert(std::abs(start.angleRad-0.7)<1e-6);
                assert(std::abs(start.angleRad-end.angleRad)<1e-6);
            }
            return end;
        };
        const auto hinge=response(Joint2DKind::Revolute,3,true);
        const auto slider=response(Joint2DKind::Prismatic,3,true);
        assert(std::abs(hinge.angleRad-0.7)<0.02);
        assert(std::abs(slider.position[0])<0.02);
        assert(response(Joint2DKind::Revolute,0,true).angleRad>0.9);
        assert(response(Joint2DKind::Prismatic,0,true).position[0]>0.2);
        (void)response(Joint2DKind::Weld,0,false);
        assert(response(Joint2DKind::Weld,0.5,true).position[0]>0.04);
        std::cout << "Box2D submillimeter mass, reference rotations and spring response passed\n";
    }
    {
        PhysicsWorld2D a;
        const auto fixed = a.addBody({.motionType=BodyMotionType::Static});
        requireInvalid([&]{ a.applyImpulse(fixed, {1,0}); });
        requireInvalid([&]{ a.setVelocity(fixed, {1,0}, 0); });
        PhysicsWorld3D b({.workerThreads=1});
        const auto k = b.addBody({.motionType=BodyMotionType::Kinematic});
        requireInvalid([&]{ b.applyForce(k, {1,0,0}); });
        requireInvalid([&]{ b.applyTorque(k, {1,0,0}); });
        requireInvalid([&]{ b.applyImpulse(k, {1,0,0}); });
        requireInvalid([&]{ (void)b.raycast({}, {}, 2); });
        requireInvalid([&]{ (void)b.raycast({}, {1,0,0}, -1); });
        b.setVelocity(k, {1,0,0}, {});
        assert(std::abs(b.step(1,0.01)[0].position[0]-0.01)<1e-6);
    }
    {
        const auto car = VehicleScene3D::sportsCar();
        requireInvalid([&]{ (void)car.withControlAt(0,1.01).simulate(1); });
        requireInvalid([&]{ (void)car.withControlAt(0,0,0,-0.01).simulate(1); });
        requireInvalid([&]{ (void)car.simulate(1,0); });
        const auto rig = CharacterScene3D{}.addBone({}).withCache({.enabled=false});
        requireInvalid([&]{ (void)rig.withTargetPoseAt(0,1,{0,0,0,1}).simulate(1); });
        requireInvalid([&]{ (void)rig.withHair({.strands={{0,{0,0,0,0,0,0}}}}).simulate(1); });
        requireInvalid([&]{ (void)rig.withHair({.strands={{0,{0,0,0,0,1,0,1}}}}).simulate(1); });
        requireInvalid([&]{ (void)rig.withSkinnedMesh({.bindPositionsXyz={0,0,0,1,0,0,0,1,0},
            .triangleIndices={0,1,2},.vertexWeights={{}}}).simulate(1); });
        const auto chain = rig.addBone({.parentIndex=0,.positionMeters={0,0.3,0}})
            .addBone({.parentIndex=1,.positionMeters={0,0.6,0}});
        requireInvalid([&]{ (void)chain.withTargetPoseAt(0,1,{}).simulate(1); });
        const auto pose = chain.withTargetPoseAt(0,2,{0,0,0,1e-30}).simulate(2);
        assert(pose.finalFrame().boneCount()==3);
        for (double v : pose.finalFrame().bonePositionsXyz) assert(std::isfinite(v));
    }
    {
        const auto flow = FluidScene3D{};
        requireInvalid([&]{ (void)flow.simulate(1,0.101); });
        requireInvalid([&]{ (void)flow.simulate(1,1e-5); });
        requireInvalid([&]{ (void)flow.simulate(1,0.01,513); });
        requireInvalid([&]{ (void)flow.withCellSize(0.0001).simulate(1); });
        requireInvalid([&]{ (void)flow.addSphereEmitter("s",{}).addBoxEmitter("s",{}).simulate(1); });
        requireInvalid([&]{ (void)flow.addSphereEmitter("s",{.radius=0}).simulate(1); });
        requireInvalid([&]{ (void)flow.addBoxEmitter("b",{.coupleRateSmoke=-1}).simulate(1); });
        requireInvalid([]{ (void)FluidWorld3D({.maxBlocks=1}); });
        requireInvalid([]{ (void)FluidWorld3D({.preferGpu=false}); });
        requireInvalid([]{ (void)FluidScene3D::turbulentJet({},{}); });
        assert(FluidScene3D::turbulentJet({},{0,1e-30,0}).contentHashHex(1)==
               FluidScene3D::turbulentJet({},{0,1,0}).contentHashHex(1));
    }
    requireInvalid([]{ (void)ChronoScene3D::fourBarLinkage(0.25, 3, 0.45, 0.75); });
    requireInvalid([]{ (void)ChronoScene3D::crankSliderMechanism(0.25,0.1); });
    if (chronoBackendAvailable()) {
        for (const double length : {0.65,0.8}) {
            const auto linkage = ChronoScene3D::fourBarLinkage(0.25,length,0.45,0.75,4)
                .withCache({.enabled=false}).simulate(80);
            double maxError = 0;
            for (const auto& frame : linkage.frames) {
                const auto& a = frame.bodies[0].positionMeters;
                const auto& b = frame.bodies[1].positionMeters;
                // The pins are twice the center displacement from each ground pivot.
                const double measured = std::hypot(2*(b[0]-a[0])-0.75,2*(b[1]-a[1]));
                maxError = std::max(maxError,std::abs(measured-length));
            }
            std::cout << "Chrono coupler " << length << " m, peak error " << maxError << " m" << std::endl;
            assert(maxError<1e-4);
        }
    }
    if (chronoBackendAvailable()) {
        // Signed gear transmission ratio: negative external gear spins opposite to driver; positive spins same way.
        const auto extG = ChronoScene3D::gearTrainMechanism(-2.0, 5.0).withCache({.enabled=false}).simulate(10);
        const auto intG = ChronoScene3D::gearTrainMechanism(+2.0, 5.0).withCache({.enabled=false}).simulate(10);
        const double wExt = extG.finalFrame().bodies[1].angularVelocityRadPerSec[2];
        const double wInt = intG.finalFrame().bodies[1].angularVelocityRadPerSec[2];
        assert(std::abs(wExt) > 0.5 && std::abs(wInt) > 0.5 && wExt * wInt < 0.0);
        std::cout << "Chrono signed gear ratio wExt=" << wExt << " wInt=" << wInt << "\n";
    }
    {
        // Vehicle parameter validation (NaN gravity / NaN control)
        requireInvalid([] {
            (void)VehicleScene3D::sportsCar().withGravity({0.0, std::numeric_limits<double>::quiet_NaN(), 0.0})
                .withCache({.enabled=false}).simulate(2);
        });
        requireInvalid([] {
            (void)VehicleScene3D::sportsCar().withControlAt(0, std::numeric_limits<double>::quiet_NaN(), 0, 0, 0)
                .withCache({.enabled=false}).simulate(2);
        });
    }
    {
        // FluidScene3D unknown/duplicate emitter validation
        requireInvalid([] {
            (void)FluidScene3D{}.withCache({.enabled=false})
                .addSphereEmitter("a", {})
                .addSphereEmitter("a", {})
                .simulate(1, 0.01);
        });
        requireInvalid([] {
            (void)FluidScene3D{}.withCache({.enabled=false})
                .addSphereEmitter("a", {})
                .updateSphereEmitterAt(0, "missing", {})
                .simulate(1, 0.01);
        });
    }
    {
        PhysicsWorld3D tiny({.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false});
        requireInvalid([&]{ (void)tiny.addBody({.massKg=-1}); });
        (void)tiny.addBody({.position={0.5,0,0},.linearDamping=0});
        (void)tiny.addForceField({.strength=5e-7,.radiusMeters=1,.falloffPower=0});
        assert(std::abs(tiny.step(1,0.01)[0].linearVelocity[0]-5e-9)<1e-13);
    }
    {
        const auto windResponse=[](double offset) {
            PhysicsWorld3D w({.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false});
            (void)w.addBody({.shape={.kind=Shape3DKind::ConvexHull,
                                     .meshPositions={offset,0,0, offset+1,0,0, offset,1,0, offset,0,1}},
                             .position={-offset,0,0},.linearDamping=0});
            (void)w.addForceField({.strength=2,.radiusMeters=2,.falloffPower=0});
            return w.step(1,0.01)[0].linearVelocity[0];
        };
        assert(std::abs(windResponse(0)-0.02)<1e-6);
        assert(std::abs(windResponse(10)-0.02)<1e-6);
    }
    {
        PhysicsWorld3D micro({.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false});
        (void)micro.addBody({.motionType=BodyMotionType::Static,.shape={.kind=Shape3DKind::Sphere,.radius=0.00025}});
        const auto hit = micro.raycast({0,0,0.002},{0,0,-1},0.004);
        assert(hit.hit && std::abs(hit.positionMeters[2]-0.00025)<1e-8);
    }
    {
        const double nan=std::numeric_limits<double>::quiet_NaN();
        requireInvalid([&]{ PhysicsWorld3D invalid({.gravityMps2={0,nan,0}}); });
        requireInvalid([]{ PhysicsWorld2D invalid({.subStepCount=0}); });
        PhysicsWorld3D w({.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false});
        requireInvalid([&]{ (void)w.addBody({.rotationQuat={0,0,0,0}}); });
        requireInvalid([&]{ (void)w.addBody({.position={nan,0,0}}); });
        const auto id=w.addBody({.linearDamping=0});
        requireInvalid([&]{ w.applyImpulse(id,{1e100,0,0}); });
        requireInvalid([&]{ w.applyTorque(id,{nan,0,0}); });
        requireInvalid([&]{ (void)w.addForceField({.direction={0,0,0}}); });
        (void)w.addForceField({.direction={0,1e-30,0},.strength=2});
        const auto state=w.step(1,0.1)[0];
        assert(std::abs(state.linearVelocity[1]-0.2)<1e-6 && state.linearVelocity[0]==0);
        assert(w.raycast({0,0,3},{0,0,-1e-30},5).hit);
    }
    {
        // m=2 kg, g_y=-10, gravity factor 0.5 and external force +2 N.
        // dv/dt=-4-8v. The analytic terminal velocity is -0.5 m/s.
        for (const unsigned substeps : {1U,4U}) {
            PhysicsWorld3D w({.gravityMps2={0,-10,0},.collisionSteps=substeps,.workerThreads=1,.enableCache=false});
            const auto id=w.addBody({.massKg=2,.linearDamping=0,.gravityFactor=0.5});
            (void)w.addForceField({.kind=ForceField3DKind::Drag,.strength=8});
            for (int n=1;n<=10;++n) {
                w.applyForce(id,{0,2,0});
                const auto state=w.step(1,0.2)[0];
                assert(std::abs(state.linearVelocity[1]-0.5*std::expm1(-1.6*n))<2e-6);
                assert(state.position[1]<0);
            }
        }
        std::cout << "Jolt gravity, applied force and linear drag passed at 1 and 4 substeps\n";
    }
    {
        PhysicsWorld3D w({.workerThreads=1,.enableCache=false});
        RigidBody3DDesc plane{.motionType=BodyMotionType::Static,
            .shape={.kind=Shape3DKind::TriangleMesh,.meshPositions={0,0,0, 1,0,0, 0,1,0},
                    .meshIndices={0,1,2},.meshScale={-1,1,1}}};
        (void)w.addBody(plane);
        const auto hit=w.raycast({-0.25,0.25,1},{0,0,-1},2);
        assert(hit.hit && hit.normal[2]>0.999);
        plane.shape.meshIndices.push_back(1);
        requireInvalid([&]{ (void)w.addBody(plane); });
    }
    {
        PhysicsWorld3D w({.maxBodies=1,.workerThreads=1,.enableCache=false});
        (void)w.addBody({});
        bool atCapacity=false;
        try { (void)w.addBody({}); } catch (const std::runtime_error&) { atCapacity=true; }
        assert(atCapacity && w.bodyCount()==1 && w.step(1).size()==1);
    }
    auto chainError=[](unsigned iterations) {
        PhysicsWorld3D w({.workerThreads=1,.enableCache=false});
        unsigned prev=0;
        for (unsigned i=0;i<6;++i) {
            const auto id=w.addBody({.shape={.halfExtents={0.08,0.08,0.08}},.position={0,-double(i+1),0}});
            (void)w.addJoint(prev,id,{.kind=Joint3DKind::Distance,
                .anchorAMeters={0,-double(i),0},.anchorBMeters={0,-double(i+1),0},
                .velocityIterations=iterations,.positionIterations=iterations});
            prev=id;
        }
        double peak=0;
        for (int i=0;i<120;++i) {
            const auto bodies=w.step(1,1./60);
            double y=0;
            for (const auto& b : bodies) {
                peak=std::max(peak,std::abs(y-b.position[1]-1));
                y=b.position[1];
            }
        }
        return peak;
    };
    const auto coarse=chainError(0), refined=chainError(32);
    std::cout << "Peak joint error " << coarse << " / " << refined << "\n";
    assert(refined<coarse && refined<1e-3);
    requireInvalid([&]{(void)scene.addJoint("","a",{.kind=Joint3DKind::Hinge,.axis={0,0,0}}).simulate(1);});
    requireInvalid([&]{(void)scene.addJoint("","a",{.kind=Joint3DKind::Distance,.positionIterations=256}).simulate(1);});
    if (chronoBackendAvailable()) {
        // Isolated 2 kg mass after impulse (3,-4,0) N s.
        PhysicsWorld3D w({.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false});
        auto id=w.addBody({.massKg=2,.linearDamping=0});
        w.applyImpulse(id,{3,-4,0});
        const auto jolt=w.step(60)[0].linearVelocity;
        const auto chrono=ChronoScene3D{}.withGravity({0,0,0}).withTimeStep(1./60)
            .addBody("free",{.massKg=2,.velocityMps=jolt}).withCache({.enabled=false})
            .simulate(60).finalFrame().bodies.front().velocityMps;
        assert(std::abs(chrono[0]*2-3)<1e-6 && std::abs(chrono[1]*2+4)<1e-6);
        assert(std::abs(chrono[0]*chrono[0]+chrono[1]*chrono[1]-6.25)<1e-6);
        std::cout << "Jolt to Chrono momentum and kinetic energy passed\n";
    }
    const auto mech = ChronoScene3D{}.addBody("rotor", {}).withCache({.enabled=false});
    requireInvalid([&] { (void)mech.addRotaryMotorSpeed("typo", "rotor", {}, 1).simulate(1); });
    requireInvalid([&] { (void)mech.addBody("rotor", {}).simulate(1); });
    if (chronoBackendAvailable()) {
        std::cout << "Chrono backend active\n";
        const auto run = mech.withTimeStep(5e-7).addRotaryMotorSpeed("", "rotor", {}, 2).simulate(2);
        assert(run.frames.size() == 2 && run.frames.back().timeSeconds == 1e-6);
        assert(std::abs(run.frames.back().bodies[0].angularVelocityRadPerSec[2] - 2) < 1e-5);
    }
    PhysicsWorld2D w({.gravityMps2 = {0,0}, .enableCache = false});
    const auto a = w.addBody({.motionType = BodyMotionType::Static});
    const auto b = w.addBody({.position = {1,0}});
    (void)w.addJoint(a,b,{.kind = Joint2DKind::Distance, .anchorBMeters = {1,0},
        .enableLimits = true, .limitMin = 0.6, .limitMax = 0.6, .springFrequencyHz = 0.01});
    assert(std::abs(w.step(60)[1].position[0] - 0.6) < 1e-4);
    requireInvalid([&] {
        (void)w.addBody({.shape = {.kind = Shape2DKind::Segment, .pointA = {0,0}, .pointB = {0,0}}});
    });
    PhysicsWorld3D world({.gravityMps2 = {0,0,0}, .workerThreads = 1, .enableCache = false});
    (void)world.addBody({.linearDamping = 0});
    (void)world.addForceField({.kind = ForceField3DKind::Wind, .strength = 60});
    (void)world.addForceField({.kind = ForceField3DKind::Drag, .strength = 0.00066});
    const double expected = -std::expm1(-0.00066/60) * 60/0.00066;
    assert(std::abs(world.step(1)[0].linearVelocity[0] - expected) < 1e-6);
    requireInvalid([] {
        (void)VehicleScene3D::sportsCar().withPowertrain(200, 0).withCache({.enabled=false}).simulate(1);
    });
    const auto car = VehicleScene3D::sportsCar().withPowertrain(200, 80).withCache({.enabled=false}).simulate(2);
    assert(car.finalFrame().engineRpm > 0 && car.finalFrame().engineRpm <= 80);
    requireInvalid([] {
        (void)CharacterScene3D{}.addBone({.name="bad", .parentIndex=1}).withCache({.enabled=false}).simulate(1);
    });
    std::cout << "Box2D, weak drag, low RPM and skeleton checks passed\n";
}

void checkFieldExchange() {
    constexpr unsigned n = 12, count = n*n;
    constexpr double dx = 0.01, dt = 0.001;
    const auto lb = LatticeBoltzmann2D{}.withGrid(n,n,dx).withTimeStep(dt).withCache({.enabled=false});
    const auto foam = OpenFoamScene2D{}.withGrid(n,n,dx).withTimeStep(dt).withCache({.enabled=false});
    const std::vector<double> u(count,0.12);
    requireInvalid([&]{ (void)lb.withInitialVelocity(std::vector<double>(count,3.0)).simulate(1); });
    requireInvalid([&]{ (void)foam.withInitialVelocity({0.1,0.2}).simulate(1); });
    requireInvalid([&]{ (void)foam.withTurbulence(FoamTurbulenceModel::KEpsilon).simulate(1); });
    requireInvalid([&]{ (void)lb.withTurbulence(LbmTurbulenceModel::SmagorinskyLES,-0.01).simulate(1); });
    requireInvalid([&]{ (void)lb.addCylinderObstacle(0,0,-dx).simulate(1); });
    VelocityField2D initial{.nx=n,.ny=n,.dxMeters=dx,.uxMps=u,.uyMps=std::vector<double>(count,0),
                            .pressurePa=std::vector<double>(count,0.2),.temperatureK=std::vector<double>(count,300.02)};
    const auto checkLayout=[&](const auto& scene) {
        const auto bound=scene.withInitialField(initial);
        requireInvalid([&]{ (void)bound.withGrid(8,18,dx); });
        requireInvalid([&]{ (void)bound.withInitialVelocity(u).withGrid(n,n,2*dx); });
        (void)bound.withGrid(n,n,dx);
        VelocityField2D single{.nx=n,.ny=n,.dxMeters=dx,.uxMps=u};
        requireInvalid([&]{ (void)scene.withInitialField(single).withGrid(8,18,dx); });
        (void)scene.withInitialField(single).withInitialVelocity(u).withGrid(8,18,dx);
    };
    checkLayout(lb);
    checkLayout(foam);
    const auto buoyant=foam.withSolver(FoamSolverKind::BuoyantBoussinesq)
        .withBoundaryMode(FoamBoundaryMode::ClosedBox);
    requireInvalid([&]{ (void)buoyant.withThermalWalls(650,300,300).simulate(0); });
    auto overheated=initial;
    overheated.temperatureK.back()=650;
    requireInvalid([&]{ (void)buoyant.withInitialField(overheated).simulate(0); });
    {
        VelocityField2D a{.nx=2,.ny=2,.dxMeters=0.5,.uyMps={0,1,0,1}};
        a.computeVorticity();
        assert(a.peakSpeedMps()==1 && a.vorticityPerSec==std::vector<double>(4,2));
        auto b=a;
        b.uxMps.assign(4,0);
        assert(a.relativeL2ErrorAgainst(b)==0);
        b.dxMeters=1;
        assert(std::isinf(a.relativeL2ErrorAgainst(b)));
        b.dxMeters=a.dxMeters;
        for (double v : {1e-200,1e200}) {
            a.uyMps.assign(4,v);
            b.uyMps.assign(4,-v);
            assert(std::abs(a.relativeL2ErrorAgainst(b)-2)<1e-14);
        }
        b.uyMps.assign(4,0);
        assert(std::isinf(a.relativeL2ErrorAgainst(b)) && b.relativeL2ErrorAgainst(b)==0);
    }
    if (openLbBackendAvailable()) {
        const auto tunnel=lb.withBoundaryMode(LbmBoundaryMode::WindTunnel)
            .withViscosity(0.005).withInletVelocity(0.5).simulate(12);
        assert(tunnel.at(1,5)[0]>0);
        for (unsigned y=1;y<n/2;++y) {
            const auto a=tunnel.at(1,y), b=tunnel.at(1,n-1-y);
            assert(std::abs(a[0]-b[0])<1e-10 && std::abs(a[1]+b[1])<1e-10);
        }
        auto closed=lb.withBoundaryMode(LbmBoundaryMode::LidDrivenCavity)
            .withViscosity(0.005).withInletVelocity(0.5)
            .addBoxObstacle(0,(n-1)*dx,n*dx,n*dx).simulate(12);
        assert(closed.solidMask[(n-1)*n+n/2] && closed.peakSpeedMps()<1e-10);
        const auto plume = LatticeBoltzmann2D::thermalPlume(96,128,0.01,1100,300)
            .withCache({.enabled=false}).simulate(500);
        std::cout << "Plume peak speed " << plume.peakSpeedMps() << " m/s\n";
        assert(plume.peakSpeedMps()>0.2 && plume.peakTemperatureK()>900);
        const auto blast = LatticeBoltzmann2D::blastWave2D(112,112,0.01,9,2400)
            .addBoxObstacle(0.70,0.30,0.82,0.72).withCache({.enabled=false}).simulate(160);
        std::cout << "Blast peak speed " << blast.peakSpeedMps() << " m/s\n";
        assert(blast.peakTemperatureK()>600 && blast.peakSpeedMps()>0.5);
        const auto flow = lb.withInitialVelocity(u).simulate(1);
        assert(std::abs(flow.at(0,0)[0]-0.12)<1e-10);
        auto seeded = lb.withInitialField(initial).withThermalBuoyancy(300,0,0.003,10);
        const auto result = seeded.simulate(1);
        assert(std::abs(result.temperatureK[0]-300.02)<1e-10);
        assert(std::abs(result.pressurePa[0]-0.2)<1e-10);
        assert(std::abs(result.uyMps[0]-0.003*10*0.02*dt)<1e-11);
        auto masked=initial;
        masked.solidMask.assign(count,0);
        masked.solidMask[33]=1;
        const auto obstacle = seeded.withInitialField(masked);
        assert(obstacle.contentHashHex(0)!=seeded.contentHashHex(0));
        const auto solid = obstacle.simulate(0);
        assert(solid.solidMask[33] && solid.uxMps[33]==0);
        const auto source = lb.withThermalBuoyancy(300,0,0,0).addHeatSource(0,0,0.008,500).simulate(1);
        for (auto idx : {0U,n-1,count-n,count-1}) assert(source.temperatureK[idx]==500);
        assert(source.temperatureK[n+1]==300);
        const auto hot = lb.withThermalBuoyancy(300,0.03,0,0)
            .addHeatSource(0,0,0.008,450).addHeatSource(0,0,0.008,500).simulate(1);
        for (auto idx : {0U,n-1,count-n,count-1}) assert(hot.temperatureK[idx]==500);
        // Two explicit diffusion substeps with alpha*dt_sub/dx² = 0.15.
        assert(std::abs(hot.temperatureK[1]-346.5)<1e-8);
        auto shear=u;
        for (unsigned i=0; i<count; ++i) shear[i]=0.001*double(i/n);
        const auto curl = lb.withInitialVelocity(shear).simulate(0);
        assert(std::abs(curl.vorticityPerSec[0]-0.5)<1e-10);
        const auto channel=lb.withPeriodicity(true,false).simulate(1);
        assert(channel.solidMask[0] && !channel.solidMask[n] && channel.solidMask.back());
        std::cout << "OpenLB field handoff, seam curl, partial periodic walls and weak buoyancy passed\n";
    }
    if (openFoamBackendAvailable()) {
        if (openLbBackendAvailable()) {
            const auto lbField = lb.withInitialVelocity(u).simulate(0);
            const auto transferred = foam.withInitialField(lbField).simulate(0);
            assert(transferred.temperatureK == lbField.temperatureK);
            assert(transferred.relativeL2ErrorAgainst(lbField) < 1e-10);
            auto pattern=initial;
            for (unsigned i=0;i<count;++i) {
                pattern.uxMps[i]=0.05+0.003*(i/n);
                pattern.uyMps[i]=-0.02+0.001*(i%n);
                pattern.temperatureK[i]=300+0.1*i;
                pattern.pressurePa[i]=0.1*std::sin(double(i));
            }
            const auto a=lb.withInitialField(pattern).simulate(0);
            const auto b=foam.withInitialField(a).withSolver(FoamSolverKind::SonicBlast)
                .withBoundaryMode(FoamBoundaryMode::ClosedBox).simulate(0);
            const auto c=lb.withInitialField(b).simulate(0);
            assert(b.pressureDatumPa==0 && c.pressureDatumPa==100000);
            std::array<double,4> delta{};
            for (unsigned i=0;i<count;++i) {
                assert(std::abs(b.pressurePa[i]-100000-pattern.pressurePa[i])<1e-8);
                assert(std::abs(c.pressurePa[i]-pattern.pressurePa[i])<1e-8);
                delta[0]+=c.uxMps[i]-pattern.uxMps[i];
                delta[1]+=c.uyMps[i]-pattern.uyMps[i];
                delta[2]+=c.uxMps[i]*c.uxMps[i]+c.uyMps[i]*c.uyMps[i]-
                          pattern.uxMps[i]*pattern.uxMps[i]-pattern.uyMps[i]*pattern.uyMps[i];
                delta[3]+=c.temperatureK[i]-pattern.temperatureK[i];
            }
            for (double err : delta) assert(std::abs(err)<1e-9);
            std::cout << "OpenLB / sonic absolute pressure and reference-density field round trip passed\n";
        }
        auto mix=foam.withSolver(FoamSolverKind::PimpleFoam)
                     .withBoundaryMode(FoamBoundaryMode::LidDrivenCavity)
                     .withViscosity(0.0001).withLidVelocity(1.5);
        const auto laminar=mix.simulate(12);
        const auto ras=mix.withTurbulence(FoamTurbulenceModel::KEpsilon).simulate(12);
        const double delta=ras.relativeL2ErrorAgainst(laminar);
        assert(std::isfinite(delta) && delta>1e-6 && ras.peakSpeedMps()>0);
        std::cout << "OpenFOAM k-epsilon relative velocity difference " << delta << '\n';
        const auto uniform=foam.withInitialVelocity(u).simulate(1);
        assert(uniform.pressurePa.size()==count && std::abs(uniform.uxMps[0]-0.12)<1e-10);
        auto gas=initial;
        gas.pressurePa.assign(count,100000);
        gas.temperatureK.assign(count,315);
        const auto sonic = foam.withTimeStep(1e-6).withInitialField(gas)
            .withSolver(FoamSolverKind::SonicBlast).withBoundaryMode(FoamBoundaryMode::ClosedBox)
            .withViscosity(1.5e-5).simulate(1);
        assert(sonic.temperatureK.size()==count && std::abs(sonic.temperatureK[count/2+n/2]-315)<0.01);
        assert(std::abs(sonic.uxMps[count/2+n/2]-0.12)<1e-5);
        const auto heated=foam.withInitialField(initial).withSolver(FoamSolverKind::BuoyantBoussinesq)
            .withBoundaryMode(FoamBoundaryMode::ClosedBox).withViscosity(1e-5)
            .withThermalWalls(300,300,300).simulate(1);
        assert(std::abs(heated.temperatureK[count/2+n/2]-300.02)<1e-4);
        std::cout << "OpenFOAM uniform fields and thermal handoff passed\n";
    }
}

void checkTransport() {
    requireInvalid([] { (void)LatticeBoltzmann2D::karmanVortexStreet(140,56,0.01,1.2,1000); });
    assert(LiquidScene3D{}.contentHashHex(1) == LiquidScene3D{}.withThermal().contentHashHex(1));
    requireInvalid([] { (void)LiquidScene3D{}.withThermal(300, -1, 0); });
    requireInvalid([] { (void)LiquidScene3D{}.withVelocityBoundary({.face=LiquidBoundaryFace::MaxY, .velocityMps={0,-1,0}}); });
    if (openLbBackendAvailable()) {
        // Free diffusion conserves the initial heat. A thermostatted source
        // would add energy as its neighbours warm up.
        VelocityField2D pulse{};
        pulse.nx = pulse.ny = 16;
        pulse.dxMeters = 0.01;
        pulse.temperatureK.assign(256,300);
        pulse.temperatureK[8*16] = 500;
        const auto field = LatticeBoltzmann2D{}.withInitialField(pulse).withTimeStep(0.001)
            .withPeriodicity(true,true).withThermalBuoyancy(300,0.0015,0,0)
            .withCache({.enabled=false}).simulate(1);
        const auto& t = field.temperatureK;
        assert(t.size() == 256 && t[8*16+15] > 300);
        assert(std::abs(t[8*16+15] - t[8*16+1]) < 1e-8);
        double excess = 0;
        for (double v : t) { assert(v >= 300 && v <= 500); excess += v - 300; }
        assert(std::abs(excess - 200) < 1e-6);
        std::cout << "OpenLB periodic diffusion passed\n";
    }
    if (openFoamBackendAvailable()) {
        const auto seed = LiquidScene3D{}.withDomainBounds({0,0,0},{1,1,1}).withParticleSpacing(0.125)
            .withGravity({0,0,0}).withTimeStep(0.001).addLiquidBox({0,0,0},{1,0.5,1})
            .withCache({.enabled=false});
        const auto tank=seed.withDensityViscosity(1000,0.001,0);
        assert(tank.addBlastImpulse(1,{0,0,0},0.2,0,0).contentHashHex(5)==tank.contentHashHex(5));
        const auto volume=[](const LiquidTrajectory3D& trajectory) {
            const auto& frame=trajectory.finalFrame();
            double sum=0;
            for (float a : frame.alphaWaterGrid) sum+=a;
            return sum/(frame.gridNx*frame.gridNy*frame.gridNz);
        };
        const auto lid=tank.addLiquidBox({0,0.5,0},{1,1,1}).withVelocityBoundary(
            {.face=LiquidBoundaryFace::MaxY,.velocityMps={0.1,0,0},.alphaWater=0}).simulate(3);
        assert(std::abs(volume(lid)-1)<1e-7 && lid.finalFrame().peakSpeedMps()>0);
        const auto flux=[&](double speed,double fraction){
            return volume(tank.withVelocityBoundary({.face=LiquidBoundaryFace::MinY,
                .velocityMps={0,speed,0},.alphaWater=fraction}).simulate(4,4));
        };
        const double fill=flux(0.1,1), drain=flux(-0.1,0);
        std::cout << "VOF inlet and outlet volumes " << fill << " / " << drain << std::endl;
        assert(std::abs(fill-0.5004)<2e-6 && std::abs(drain-0.4996)<2e-6);
        const auto partial=tank.withVelocityBoundary({.face=LiquidBoundaryFace::MinY,
            .velocityMps={0,0.1,0},.spanMinU=0.25,.spanMaxU=0.75}).simulate(4,4);
        assert(std::abs(volume(partial)-0.5002)<2e-6);
        const auto offStride=tank.addBlastImpulse(1,{0.5,0.25,0.5},0.2,0.1,0)
            .addBlastImpulse(3,{0.5,0.25,0.5},0.2,0.1,0).simulate(9,5);
        assert(offStride.frames.size()==2 && offStride.frames[0].stepIndex==5 && offStride.finalFrame().stepIndex==9);
        const auto blast = seed.addBlastImpulse(2,{0.4,0.25,0.5},0.2,0.5,20)
            .addBlastImpulse(3,{0.6,0.25,0.5},0.2,0.5,10).simulate(5,2);
        assert(blast.frames.size() == 3 && blast.frames[0].stepIndex == 2 && blast.frames[1].stepIndex == 4);
        assert(blast.frames[0].maxTemperatureK() < 293.16 && blast.frames[1].maxTemperatureK() > 300);
        assert(blast.finalFrame().stepIndex == 5 && blast.finalFrame().peakSpeedMps() > 0.001);
        const auto a = seed.withTurbulence(1,1).simulate(1);
        const auto b = seed.withTurbulence(2,1).simulate(1);
        const auto c = seed.withTurbulence(1,2).simulate(1);
        assert(a.finalFrame().peakSpeedMps() > 0);
        const double ratio = b.finalFrame().peakSpeedMps() / a.finalFrame().peakSpeedMps();
        assert(ratio > 1.9 && ratio < 2.1);
        assert(a.finalFrame().velocitiesXyz != c.finalFrame().velocitiesXyz);
        std::cout << "OpenFOAM turbulence seed speed ratio " << ratio << '\n';
        const auto liquid = LiquidScene3D{}.withTurbulence(1, 1).withDomainBounds({0,0,0},{1,1,1}).withParticleSpacing(0.125)
            .withGravity({0,0,0}).withTimeStep(0.001).withThermal(300,0.001,0.002)
            .addLiquidBox({0,0,0},{1,0.5,1},350).withCache({.enabled=false}).simulate(5,3);
        assert(liquid.frames.size()==2 && liquid.frames[0].stepIndex==3 && liquid.finalFrame().stepIndex==5);
        const auto& frame = liquid.finalFrame();
        assert(!frame.temperaturesK.empty() && frame.temperaturesK.size()==frame.densitiesKgPerM3.size());
        assert(std::abs(frame.densitiesKgPerM3[0] - 1000*(1 - 0.002*(frame.temperaturesK[0]-300))) < 0.1);
        std::cout << "OpenFOAM thermal density and tail sample passed\n";

        // Spherical blast symmetry: a centered blast in zero gravity must not inject
        // a spurious net upward (+Y) momentum or exceed peakSpeedMps.
        const auto symBlast = LiquidScene3D{}
            .withDomainBounds({0,0,0},{1,1,1}).withParticleSpacing(0.125)
            .withGravity({0,0,0}).withTimeStep(0.001)
            .addLiquidBox({0,0,0},{1,1,1})
            .addBlastImpulse(0,{0.5,0.5,0.5},0.25,1.0,0.0)
            .withCache({.enabled=false})
            .simulate(1,1);
        const auto& sf = symBlast.finalFrame();
        assert(sf.particleCount() > 0);
        double sumVy = 0.0;
        for (std::size_t i = 0; i < sf.particleCount(); ++i) sumVy += sf.velocitiesXyz[3*i + 1];
        const double meanVy = sumVy / static_cast<double>(sf.particleCount());
        assert(std::abs(meanVy) < 0.05 && sf.peakSpeedMps() <= 1.05);
        std::cout << "Liquid spherical blast symmetry passed (meanVy=" << meanVy
                  << ", peakSpeed=" << sf.peakSpeedMps() << ")\n";
    }
    requireInvalid([]{ (void)checkStepCollisionFreeIPC({}, {}, {}, 0); });
    requireInvalid([]{
        const std::array<double,6> v{0,0,0,1,0,0};
        const std::array<std::uint32_t,3> tri{0,1,2};
        (void)checkStepCollisionFreeIPC(v,v,tri,0);
    });
    requireInvalid([]{ (void)LiquidScene3D::damBreak(1e-6).simulate(1); });
    requireInvalid([]{ (void)LiquidScene3D{}.withDomainBounds({0,0,0},{1,1,1}).withParticleSpacing(0.2).simulate(1); });
    requireInvalid([]{ (void)LiquidScene3D{}.withMaterialPreset(static_cast<LiquidMaterialPreset>(255)); });
    requireInvalid([]{ (void)makeFeaMaterial(static_cast<FeaMaterialPreset>(255)); });
    requireInvalid([]{ (void)FeaScene3D{}.withAnalysis(static_cast<FeaAnalysisKind>(255)); });
    requireInvalid([]{ (void)FeaScene3D{}.withModalCount(0); });
    requireInvalid([]{ (void)FeaScene3D{}.withShellGridMesh(UINT32_MAX,1,{0,0},{1,1},0,0.01); });
    requireInvalid([]{ (void)FeaScene3D{}.withShellGridMesh(1,1,{0,0},{1,1},0,0.01).withQuadraticElements(false); });
    // FEA input validation & S8R 4-corner CGAL centroid selection
    requireInvalid([] { (void)FeaScene3D{}.withCentrifugalLoad({0,0,0},{0,0,0},10.0); });
    requireInvalid([] { (void)FeaScene3D{}.withPretensionBox({0,0,0},{1,1,1},{0,0,0},100.0); });
    if (calculixBackendAvailable()) {
        // 1x1 S8R shell on [0,1]x[0,1]: true quad centroid is (0.5,0.5,0).
        // A tight box around (0.5,0.5,0) must match the face (previously missed due to 3-corner centroid).
        const auto shellRes = FeaScene3D{}
            .withShellGridMesh(1, 1, {0,0}, {1,1}, 0.0, 0.02)
            .withMaterialPreset(FeaMaterialPreset::SteelA36)
            .withFixedBox({-0.01,-0.01,-0.01},{0.01,1.01,0.01})
            .withPressureBox({0.45,0.45,-0.05},{0.55,0.55,0.05},{0,0,1},1e4)
            .withCache({.enabled=false})
            .solve();
        assert(shellRes.maxDisplacementMeters > 1e-6);
        std::cout << "FEA S8R CGAL quad centroid selection passed (maxDisp="
                  << shellRes.maxDisplacementMeters << " m)\n";
    }
}
}

static void checkIntegrationAndFailure() {
    using stucanvas::detail::validSolidJacobian;
    {
        // Opposite alternating corners of a cube. Neither tet contains a vertex of the other.
        double xyz[]={0,0,0, 1,1,0, 1,0,1, 0,1,1, 1,1,1, 0,0,1, 0,1,0, 1,0,0};
        std::uint32_t ids[]={0,1,2,3,4,5,6,7};
        const auto check=[&]{ stucanvas::detail::checkInternalOverlap({xyz,ids,2},"crossing"); };
        requireInvalid(check);
        for (int i=12;i<24;++i) xyz[i]+=1.0/3;
        check(); // coincident supporting planes, no interior overlap
        for (int i=12;i<24;++i) xyz[i]-=1e-6;
        requireInvalid(check);
    }
 double t[10][3]={{0,0,0},{1,0,0},{0,1,0},{0,0,1},{.5,0,0},{.5,.5,0},{0,.5,0},{0,0,.5},{.5,0,.5},{0,.5,.5}};
 double h[20][3]={{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1},{.5,0,0},{1,.5,0},{.5,1,0},{0,.5,0},{.5,0,1},{1,.5,1},{.5,1,1},{0,.5,1},{0,0,.5},{1,0,.5},{1,1,.5},{0,1,.5}};
    assert(validSolidJacobian(t,10) && validSolidJacobian(h,20));
    t[4][0] = 0.1;
    h[8][0] = 0.1;
    assert(validSolidJacobian(t,4) && validSolidJacobian(h,8));
    assert(!validSolidJacobian(t,10) && !validSolidJacobian(h,20));

    {
        PhysicsWorld2D w({.enableCache=false});
        const auto fixed=w.addBody({.motionType=BodyMotionType::Static});
        const auto kinematic=w.addBody({.motionType=BodyMotionType::Kinematic});
        const auto body=w.addBody({.position={1,0}});
        requireInvalid([&]{ (void)w.addJoint(fixed,kinematic,{}); });
        requireInvalid([&]{ (void)w.addJoint(fixed,body,{.kind=Joint2DKind::Distance,.anchorBMeters={0.001,0}}); });
        requireInvalid([&]{ (void)w.addJoint(fixed,body,{.kind=Joint2DKind::Distance,.anchorBMeters={1,0},
                                .enableLimits=true,.limitMin=0.001,.limitMax=1}); });
        requireInvalid([&]{ (void)w.addJoint(fixed,body,{.enableLimits=true,.limitMin=1,.limitMax=1+1e-12}); });
        assert(w.addJoint(fixed,body,{.kind=Joint2DKind::Distance,.anchorBMeters={1,0}})==1);
    }
    {
        PhysicsWorld3D w({.workerThreads=1,.enableCache=false});
        const auto fixed=w.addBody({.motionType=BodyMotionType::Static});
        const auto body=w.addBody({.position={1,0,0}});
        requireInvalid([&]{ (void)w.addJoint(0,fixed,{}); });
        requireInvalid([&]{ (void)w.addJoint(0,body,{.enableMotor=true,.motorTargetVelocity=1e100}); });
        requireInvalid([&]{ (void)w.addJoint(0,body,{.kind=Joint3DKind::Distance,.springFrequencyHz=1e-100}); });
        requireInvalid([&]{ (void)w.addJoint(0,body,{.kind=Joint3DKind::Slider,.enableLimits=true,.limitMax=1e100}); });
        assert(w.addJoint(0,body,{})==1);
    }
    // A 25 Hz gust at 100 Hz has exactly four distinct samples per cycle.
    // Inspect the final impulse separately from the float velocity accumulation.
    const PhysicsWorld3DConfig cfg{.gravityMps2={0,0,0},.workerThreads=1,.enableCache=false};
    PhysicsWorld3D w(cfg);
    const auto id=w.addBody({.linearDamping=0});
    (void)w.addForceField({.strength=0.01,.gustFrequencyHz=25,.gustAmplitude=1});
    (void)w.step(10000,0.01);
    w.setVelocity(id,{0,0,0},{});
    const auto v=w.step(1,0.01)[0].linearVelocity[0];
    assert(std::abs(v-1e-4)<1e-9 && w.stepCount()==10001);
    std::cout << "Jolt 10001-step gust impulse " << v << " m/s" << std::endl;

    PhysicsWorld3D fail(cfg);
    const auto b=fail.addBody({.linearVelocity={1,0,0},.linearDamping=0});
    requireInvalid([&]{ (void)fail.step(1,1e-45); });
    (void)fail.step(1,0.01);
    const auto before=fail.states()[0].position;
    // At t=.01 the drag is clamped to zero, at t=.02 the rate overflows after one internal step.
    (void)fail.addForceField({.kind=ForceField3DKind::Drag,.strength=2e38,.gustFrequencyHz=62.5,.gustAmplitude=2});
    auto requireFailure=[](auto action) {
        try { action(); } catch (const std::runtime_error&) { return; }
        throw std::runtime_error("expected failed solver to reject operation");
    };
    requireFailure([&]{(void)fail.step(2,0.01);});
    assert(fail.stepCount()==1 && fail.states()[0].position==before);
    requireFailure([&]{ (void)fail.step(1,0.01); });
    requireFailure([&]{ fail.setVelocity(b,{0,0,0},{}); });
    requireFailure([&]{ (void)fail.raycast({}, {1,0,0}); });
    requireFailure([&]{ (void)fail.addBody({}); });
    assert(fail.stepCount()==1 && fail.states()[0].position==before);
}

int main() {
    checkIntegrationAndFailure();
    checkMpcSupport();
    checkMaterials();
    checkDynamics();
    checkFieldExchange();
    checkTransport();
}

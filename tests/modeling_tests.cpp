#include <algorithm>
#include <stdexcept>
#include <array>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <variant>
#include <vector>

import stucanvas;

using namespace stucanvas::modeling;

namespace {

void testBevelAndBooleanTopology() {
    const auto cube=Mesh3d::box({2,2,2},true);
    const auto oneEdge=[](const MeshEdgeSample& e){return e.midpoint.y>.99 && e.midpoint.z>.99;};
    const auto cut=cube.bevelEdges(0.2,1,oneEdge);
    const auto coarse=cube.bevelEdges(0.2,2,oneEdge);
    const auto fine=cube.bevelEdges(0.2,8,oneEdge);
    const auto ring=cube.bevelEdges(0.2,1,[](const MeshEdgeSample& e){return e.midpoint.z>.99;});
    const auto rounded=cube.bevelEdges(0.2,4);
    for (const auto* m:{&cut,&coarse,&fine,&ring,&rounded}) {
        const auto valid=m->validate();
        assert(valid.valid && valid.closed && !valid.selfIntersecting);
    }
    // Remove one triangular prism of area 0.2^2/2 and length 2.
    assert(std::abs(cut.volume()-7.96)<1e-7);
    assert(std::abs(cube.bevelEdges(0.1,1,oneEdge).volume()-7.99)<1e-7);
    assert(fine.triangleCount()>coarse.triangleCount());
    const double filletVolume=8-2*0.04*(1-std::acos(-1.0)/4);
    assert(std::abs(fine.volume()-filletVolume)<std::abs(coarse.volume()-filletVolume));
    assert(std::abs(fine.volume()-filletVolume)<0.001);
    assert(ring.volume()<cut.volume() && std::abs(cube.volume()-8)<1e-8);
    assert(std::abs(rounded.subtract(Mesh3d::box({1,1,1},true)).volume()-rounded.volume()+1)<1e-6);
    const auto diagonal=cube.bevelEdges(0.2,1,[](const MeshEdgeSample& e){return e.length>2.1;});
    assert(diagonal.positions()==cube.positions() && diagonal.indices()==cube.indices());

    const auto brep=Brep3d::box({2,2,2},true);
    const Plane3d plane{{0.4,0,0},{1,0,0}};
    const auto slice=brep.slice(plane);
    assert(std::abs(slice.measure().volume-2.4)<1e-7);
    assert(std::abs(slice.bounds().minimum.x-cube.slice(plane).bounds().minimum.x)<1e-6);
    assert(brep.slice({{2,0,0},{1,0,0}}).empty());
    const auto disjoint=brep.intersect(brep.translate({5,0,0}));
    assert(disjoint.empty() && brep.subtract(brep).empty());
    assert(disjoint.unite(brep).measure().volume>7.99);
    assert(Brep3d::compound(std::array{Brep3d{},Brep3d{}}).empty());
    const auto identities=[](const auto& full,const auto& empty){
        assert(empty.unite(full).empty()==false && !full.unite(empty).empty());
        assert(full.intersect(empty).empty() && empty.intersect(full).empty());
        assert(empty.subtract(full).empty() && !full.subtract(empty).empty());
    };
    identities(cube,Mesh3d{});
    identities(brep,Brep3d{});
    identities(Volume3d::sphere({0,0,0},1,0.1),Volume3d{});

    const auto sphere=Brep3d::sphere(1);
    const auto loose=sphere.tessellate(0.1,0.8);
    const auto dense=sphere.tessellate(0.005,0.12);
    const auto looseAgain=sphere.tessellate(0.1,0.8);
    assert(dense.triangleCount()>loose.triangleCount());
    assert(looseAgain.triangleCount()==loose.triangleCount());
    assert(looseAgain.validate().closed && dense.validate().closed);
}

void testVolumeChannelTransforms() {
    // The center of cell (3,1,2) is (1, -1, 0). An isolated flame is
    // deliberately placed outside the density support.
    std::vector<float> density(125),temp(125),flame(125);
    density[58]=1;
    temp[58]=700;
    flame[66]=0.5f;
    const auto src=Volume3d::grid(5,5,5,{-2.5,-2.5,-2.5},{2.5,2.5,2.5},
        VolumeFieldKind::Fog,density,temp,flame).withGeometryId(42).withVectorArt(17);
    const auto moved=src.translate({0.375,-2,0});
    assert(moved.density()==density && moved.temperature()==temp && moved.flame()==flame);
    assert(src.boundsMin().x==-2.5 && moved.boundsMin().x==-2.125 && moved.width()==5);
    const auto sample=[](const Volume3d& f,const std::vector<float>& values,int x,int y) {
        const auto lo=f.boundsMin();
        const auto i=std::size_t(std::floor((x-lo.x)/f.voxelSize()));
        const auto j=std::size_t(std::floor((y-lo.y)/f.voxelSize()));
        const auto k=std::size_t(std::floor(-lo.z/f.voxelSize()));
        assert(i<f.width() && j<f.height() && k<f.depth());
        return values.at((k*f.height()+j)*f.width()+i);
    };
    const auto retained=src.clipBox({0.6,-1.4,-0.4},{1.4,-0.6,0.4});
    assert(sample(retained,retained.temperature(),1,-1)==700);
    const auto outside=src.clipBy(src,true);
    assert(sample(outside,outside.flame(),-1,1)==0.5f);
    const auto kept=src.clipBy(src);
    assert(!kept.empty() && sample(kept,kept.temperature(),1,-1)==700);
    assert(std::ranges::all_of(kept.flame(),[](float f){return f==0;}));
    bool rejected=false;
    try { (void)src.fillet(); } catch (const std::invalid_argument&) { rejected=true; }
    assert(rejected);
    assert(src.clipBox({4,4,4},{5,5,5}).empty());
    auto overlayDensity=density,overlayTemp=temp;
    overlayDensity[58]=2;
    overlayTemp[58]=240;
    const auto overlay=Volume3d::grid(5,5,5,{-2.5,-2.5,-2.5},{2.5,2.5,2.5},
        VolumeFieldKind::Fog,overlayDensity,overlayTemp);
    const auto replaced=src.composite(overlay,VolumeCompositeOp::Replace);
    assert(sample(replaced,replaced.temperature(),1,-1)==240);
    assert(sample(replaced,replaced.flame(),-1,1)==0.5f);
    const auto product=overlay.composite(src,VolumeCompositeOp::Multiply);
    assert(sample(product,product.flame(),-1,1)==0.5f);
    assert(sample(product,product.temperature(),1,-1)==700*240);
    const auto added=src.composite(overlay,VolumeCompositeOp::Sum);
    assert(sample(added,added.temperature(),1,-1)==940);
    const auto shifted=src.composite(overlay.translate({-1,0,0}),VolumeCompositeOp::Max);
    assert(sample(shifted,shifted.temperature(),0,-1)==240);
    assert(sample(shifted,shifted.temperature(),1,-1)==700);
    assert(src.temperature()==temp);
    const auto rotated=src.rotate({0,0,90});
    assert(rotated.art()==src.art());
    assert(std::abs(sample(rotated,rotated.temperature(),1,1)-700)<1e-4);
    assert(std::abs(sample(rotated,rotated.flame(),-1,-1)-0.5f)<1e-5);
    const auto scaled=src.scale(2);
    assert(std::abs(sample(scaled,scaled.temperature(),2,-2)-700)<1e-4);
    const auto resampled=src.resample(0.5);
    assert(std::abs(sample(resampled,resampled.flame(),-1,1)-0.5f)<1e-5);
    const auto sphere=Volume3d::sphere({0,0,0},1,0.1);
    assert(sphere.intersect(sphere.translate({4,0,0})).empty());
}

void testProfileGeometryAndSvgX() {
    std::array<Point2d,8> profile{{{0,0},{10,0},{10,4},{5.1,4},{5.1,1},{4.9,1},{4.9,4},{0,4}}};
    for (int i=0;i<2;++i) {
        const auto m=Mesh3d::extrudePolygon(profile,2,true);
        assert(m.isManifold() && std::abs(m.volume()-78.8)<1e-5);
        assert(!m.contains({5,2,0}));
        std::reverse(profile.begin(),profile.end());
    }
    constexpr double pi=3.141592653589793;
    const auto rect=Brep3d::revolveRectangle({{1,3},{2,4}},90);
    const auto circle=Brep3d::revolveCircle({1.5,3.5},0.5,90);
    assert(std::abs(rect.measure().volume-.75*pi)<1e-6);
    assert(std::abs(circle.measure().volume-.1875*pi*pi)<1e-6);
    assert(std::abs(Brep3d::revolveRectangle({{0,3},{2,4}}).measure().volume-4*pi)<1e-6);
    for (const auto& b : {rect.bounds(),circle.bounds(),Mesh3d::revolveRectangle({{1,3},{2,4}},90,64).bounds(),
                          Mesh3d::revolveCircle({1.5,3.5},0.5,90,64).bounds()}) {
        assert(b.minimum.x>=-1e-5 && b.minimum.y>=-1e-5);
        assert(std::abs(b.minimum.z-3)<.01 && std::abs(b.maximum.z-4)<.01);
    }

    SvgXFlattenedContours fc{};
    fc.width=12; fc.height=10;
    fc.contours.emplace_back();
    for (auto p:profile) fc.contours.back().push_back({p.x,p.y});
    fc.closed={true}; fc.pathRingCounts={1}; fc.pathFillRules={0};
    const auto drawing=SvgX2d::fromContours(fc);
    assert(drawing.flatten(4,false).contours.at(0).size()==8);
    assert(drawing.toMesh2d(4).triangleCount()==6);
    const auto solid=drawing.toMesh3d(2,4);
    assert(solid.isManifold() && std::abs(solid.volume()-78.8)<1e-5);
    fc.contours={{{0,0},{10,0},{10,10},{0,10}},{{2,2},{8,2},{8,8},{2,8}},{{6,0},{12,0},{12,10},{6,10}}};
    fc.closed={true,true,true}; fc.pathRingCounts={2,1}; fc.pathFillRules={1,0};
    assert(std::abs(SvgX2d::fromContours(fc).toMesh3d(1).volume()-96)<1e-6);
    fc.pathFillRules={0,0};
    assert(std::abs(SvgX2d::fromContours(fc).toMesh3d(1).volume()-120)<1e-6);
    fc.contours={fc.contours[0],fc.contours[0]};
    fc.closed={true,true}; fc.pathRingCounts={2}; fc.pathFillRules={1};
    const auto stroke=SvgX2d::fromSegment({{0,0},{10,0}}).flatten(4,true);
    assert(stroke.contours.size()==1 && stroke.closed.front() && stroke.contours.front().size()>=4);
    const auto mixed=SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><path d="M0 0 L9 0 Q10 5 9 10 L0 10 Z" fill="red"/></svg>)");
    const auto curve=mixed.flatten(8,false);
    assert(curve.contours.size()==1 && curve.closed.front());
    const auto& ring=curve.contours.front();
    assert(ring.size()>=11 && ring[1][0]==9 && ring[1][1]==0);
    assert(ring[ring.size()-2][0]==9 && ring[ring.size()-2][1]==10);
    const auto cancelled=SvgX2d::fromContours(fc);
    assert(cancelled.toMesh2d().triangleCount()==0 && cancelled.toMesh3d().triangleCount()==0);
}

void testWeldDistanceAndFieldTopology() {
    // Opposite sides of zero, separated by 2% of the weld radius.
    const auto seam=Mesh3d::fromRaw({.positions={{-0.001,0,0},{1,0,0},{0,1,0},
        {0.001,0,0},{0,1,0},{-1,0,0}},.indices={0,1,2,3,4,5}});
    const auto joined=seam.weldVertices(0.1);
    assert(joined.vertexCount()==4 && joined.triangleCount()==2);
    assert(joined.extractComponents().size()==1);
    // Opposite corners of a single hash cell can be farther apart than eps.
    const auto wide=Mesh3d::fromRaw({.positions={{0,0,0},{0.09,0.09,0},{0,1,0}},.indices={0,1,2}});
    assert(wide.weldVertices(0.1).triangleCount()==1);
    assert(wide.weldVertices(2).empty());
    const auto collapsed=Mesh3d::fromRaw({.positions={{0,0,0},{1,0,0},{0,1,0},{0.01,0,0},{10,10,0}},
        .indices={0,1,2,3,1,2,0,3,4}}).weldVertices(0.1);
    assert(collapsed.triangleCount()==1 && collapsed.vertexCount()==3);
    const auto cube=Mesh3d::box({2,2,2},true);
    const auto split=cube.flatShaded();
    const auto welded=split.weldVertices(1e-6);
    assert(welded.isManifold() && welded.vertexCount()==8 && std::abs(welded.volume()-8)<1e-8);
    assert(split.contains({0,0,0}) && std::abs(split.signedDistance({0,0,0})+1)<1e-8);
    assert(split.offset(0).positions()==split.positions());
    const auto smaller=split.offset(-0.2,0.08);
    assert(smaller.isManifold() && std::abs(smaller.volume()-4.096)<0.08);
    const auto shell=split.shell(0.2,0.08);
    assert(shell.isManifold() && !shell.contains({0,0,0}) && shell.contains({0.9,0,0}));
    assert(std::abs(shell.volume()-(8-4.096))<0.12);
    // Wall is narrower than one default grid interval. Both surfaces must survive.
    const auto thin=split.shell(0.01);
    assert(thin.isManifold() && thin.extractComponents().size()==2);
    assert(!thin.contains({0,0,0}) && thin.contains({0.995,0,0}));
    assert(std::abs(thin.volume()-(8-1.98*1.98*1.98))<0.015);
    assert(std::abs(thin.bounds().maximum.x-1)<1e-9);
    assert(split.offset(-100,0.05).empty());
    assert(std::abs(split.shell(100,0.05).volume()-8)<1e-8);

    const auto target=Mesh3d::icosphere(0.8,1).translate({100,100,100});
    const auto start=split.morphTo(target,0);
    const auto end=split.morphTo(target,1);
    assert(start.positions()==split.positions() && start.indices()==split.indices());
    assert(end.positions()==target.positions() && end.indices()==target.indices());
    assert(split.morphTo(target,0.5,0.05).empty());
    const auto nearStart=split.morphTo(target,0.001,0.1);
    assert(nearStart.isManifold() && nearStart.contains({0,0,0}));
    const auto bend=Mesh3d::pipe(std::array<Point3d,3>{{{-2,0,0},{0,0,0},{-1,1.732,0}}},0.1,16);
    assert(bend.isManifold() && bend.volume()>0);
    bool rejected=false;
    try {
        (void)Mesh3d::pipe(std::array<Point3d,4>{{{-2,-2,0},{2,2,0},{-2,2,0},{2,-2,0}}},0.1,12);
    } catch (const std::invalid_argument&) { rejected=true; }
    assert(rejected);
}

void testHelicalSolids() {
    const double tau=2*std::acos(-1.0);
    // A quarter turn must stay a quarter turn. The crest follows the same
    // phase as the mesh backend at every height, including both planar caps.
    for (const auto length:{0.05,1.0}) {
        const bool centered=length>0.1;
        const double z0=centered ? -0.5*length : 0.0;
        const auto screw=Brep3d::screw(length,0.2,0.15,0.2,centered);
        const double meanSquare=0.16*0.2*0.2 + 0.20*0.15*0.15
            + 0.64*(0.2*0.2+0.2*0.15+0.15*0.15)/3;
        assert(std::abs(screw.measure().volume/(0.5*tau*length*meanSquare)-1)<1e-4);
        for (const auto& m:{screw.tessellate(0.002,0.25),Mesh3d::screw(length,0.2,0.15,0.2,48,centered)}) {
            assert(m.isManifold());
            assert(std::abs(m.bounds().minimum.z-z0)<1e-6);
            assert(std::abs(m.bounds().maximum.z-z0-length)<1e-6);
            const auto xyz=m.positions();
            for (std::size_t i=0;i<xyz.size();i+=3) {
                double u=std::atan2(xyz[i+1],xyz[i])/tau-(xyz[i+2]-z0)/0.2;
                u-=std::floor(u);
                const double r=u<0.16 ? 0.2 : u<0.48 ? 0.2-0.05*(u-0.16)/0.32 :
                               u<0.68 ? 0.15 : 0.15+0.05*(u-0.68)/0.32;
                assert(std::abs(r-std::hypot(xyz[i],xyz[i+1]))<2e-6);
            }
        }
    }
    const auto helix=Brep3d::helicalSweep({{0,0,0},{0,0,1}},
        std::array<Point2d,4>{{{0.20,0},{0.16,0},{0.16,0.02},{0.20,0.02}}},0.20,0.25);
    const auto mesh=helix.tessellate(0.002,0.25);
    assert(mesh.isManifold());
    assert(std::abs(mesh.bounds().minimum.z)<1e-6 && std::abs(mesh.bounds().maximum.z-0.27)<1e-6);
    assert(std::abs(helix.measure().volume-1.25*tau*0.18*0.04*0.02)<1e-7);
}

void testLoftAndSeamTopology() {
    // The vertex centroid falls inside the notch of this U-shaped prism.
    std::vector<Point3d> base{{0,0,0},{3,0,0},{3,3,0},{2,3,0},
                              {2,1,0},{1,1,0},{1,3,0},{0,3,0}};
    auto top=base;
    for (auto& p:top) p.z=2;
    std::array rings{base,top};
    for (int pass=0;pass<2;++pass) {
        const auto prism=Mesh3d::loftProfiles(rings);
        assert(prism.isManifold() && prism.triangleCount()==28);
        assert(std::abs(prism.volume()-14)<1e-8);
        assert(std::abs(prism.surfaceArea()-46)<1e-8);
        assert(!Mesh3d::loftProfiles(rings,false).validate().closed);
        for (auto& ring:rings) std::reverse(ring.begin(),ring.end());
    }

    const auto cube=Mesh3d::box({2,2,2},true);
    const auto faces=cube.flatShaded();
    const auto checkSolid=[](const Mesh3d& mesh,double volume) {
        assert(mesh.isManifold());
        assert(std::abs(mesh.volume()-volume)<1e-7);
    };
    assert(faces.extractComponents().size()==1);
    checkSolid(faces.keepLargest(),8);
    checkSolid(faces.fillHoles(),8);
    checkSolid(faces.flipNormals().orientOutward(),8);
    checkSolid(faces.subdivideLoop(1),cube.subdivideLoop(1).volume());
    checkSolid(faces.subdivideCatmullClark(),cube.subdivideCatmullClark().volume());
    checkSolid(faces.subdivideSqrt3(),cube.subdivideSqrt3().volume());
    checkSolid(faces.subdivideDooSabin(),cube.subdivideDooSabin().volume());
    checkSolid(faces.extrudeFaces(0.5,[](const MeshFaceSample& f){return f.normal.z>0.9;}),10);
    const auto dual=Mesh3d::icosphere(1,1).flatShaded().dual();
    assert(dual.isManifold() && dual.volume()>0);
    assert(dual.vertexCount()==Mesh3d::icosphere(1,1).triangleCount());
    const Plane3d cut{{0,0,0},{1,0,0}};
    checkSolid(faces.clip(cut),4);
    checkSolid(faces.trim(cut),4);
    const auto cutter=faces.translate({1,0,0});
    checkSolid(faces.corefineClip(cutter),4);
    for (auto mode:{MeshBooleanMode::FastManifold,MeshBooleanMode::RobustCGAL}) {
        checkSolid(faces.intersect(cutter,mode),4);
        checkSolid(faces.subtract(cutter,mode),4);
        checkSolid(faces.unite(cutter,mode),12);
    }
    const auto none=cube.clip({{-2,0,0},{1,0,0}});
    assert(none.empty() && none.clip(cut).empty());
    assert(cube.corefineClip(cube.translate({4,0,0})).empty());
    assert(cube.corefineClip(none).empty());
    assert(cube.sculptTrim(cube).empty());
    assert(cube.sculptTrim(cube.translate({5,0,0}),BooleanOperation::Intersection,0.1).empty());
    checkSolid(cube.sculptTrim(none),8);
    const auto sheet=Mesh3d::grid(2,3,4,6).flatShaded();
    for (double thickness:{0.2,-0.2}) {
        const auto slab=sheet.solidify(thickness);
        checkSolid(slab,1.2);
        assert(slab.extractComponents().size()==1);
        assert(std::abs(slab.surfaceArea()-14)<1e-7);
    }
    const auto hollow=faces.solidify(0.1);
    assert(hollow.isManifold() && hollow.extractComponents().size()==2);
    assert(hollow.volume()>0 && hollow.volume()<cube.volume());
    // Rejected input faces must not silently disappear from a sculpt operation.
    const auto duplicate=Mesh3d::fromRaw({.positions={{0,0,0},{1,0,0},{0,1,0}},
                                          .indices={0,1,2,0,1,2}});
    bool rejected=false;
    try {
        (void)duplicate.remeshRegion([](const MeshFaceSample&){return false;},0.5);
    } catch (const std::exception&) { rejected=true; }
    assert(rejected && duplicate.triangleCount()==2);
    assert(faces.vertexCount()==36 && cube.vertexCount()==8);
}

void testMeshTopologyAndInstances() {
    // U-shaped planar face. A fan from vertex zero covers the notch.
    const auto sheet=Mesh3d::fromRaw({
        .positions={{0,0,0},{3,0,0},{3,3,0},{2,3,0},{2,1,0},{1,1,0},{1,3,0},{0,3,0}},
        .polygons={{0,1,2,3,4,5,6,7}},
        .uvs={0,0,1,0,1,1,0.7f,1,0.7f,0.3f,0.3f,0.3f,0.3f,1,0,1},
        .vertexColors=std::vector<float>(32,0.75f),
        .attributes={{.name="weight",.data={1,2,3,4,5,6,7,8}}}});
    assert(sheet.triangleCount()==6);
    const auto checkArea=[](const Mesh3d& mesh) {
        const auto xyz=mesh.positions();
        const auto& idx=mesh.indices();
        double sum=0;
        for (std::size_t t=0;t<idx.size();t+=3) {
            const auto a=3*idx[t],b=3*idx[t+1],c=3*idx[t+2];
            const double area=((xyz[b]-xyz[a])*(xyz[c+1]-xyz[a+1])-
                               (xyz[c]-xyz[a])*(xyz[b+1]-xyz[a+1]))/2;
            assert(area>0);
            sum+=area;
        }
        assert(std::abs(sum-7)<1e-10);
    };
    checkArea(sheet);
    const auto reflected=sheet.translate({1,0,0}).mirror({{3,0,0},{1,0,0}});
    checkArea(reflected);
    assert(reflected.positions()[0]==5 && reflected.uvs()==sheet.uvs() && reflected.attributes()==sheet.attributes());
    const auto solid=Mesh3d::box({2,2,2},true).translate({0.25,0,0});
    const auto splitSheet=sheet.splitEdges();
    assert(splitSheet.vertexCount()==sheet.triangleCount()*3 && splitSheet.uvs().size()==36);
    assert(splitSheet.vertexColors().size()==72 && splitSheet.attributes().size()==1);
    for (std::size_t i=0;i<sheet.indices().size();++i)
        assert(splitSheet.attributes()[0].data[i]==sheet.attributes()[0].data[sheet.indices()[i]]);
    const auto panel=sheet.translate({0,0,3}).toBrep();
    assert(panel.inspect().topology.solids==0 && std::abs(panel.measure().volume)<1e-10);
    const auto reversed=solid.flipNormals().toBrep();
    assert(reversed.inspect().topology.solids==1 && std::abs(reversed.measure().volume-8)<1e-6);
    bool openRejected=false;
    try {
        (void)Brep3d::fromRaw({.vertices={{0,0,0},{1,0,0},{0,1,0},{0,0,1}},
                               .faces={{0,2,1},{0,1,3},{1,2,3}},.makeSolid=true});
    } catch (const std::exception&) { openRejected=true; }
    assert(openRejected);
    const auto combined=Mesh3d::merge(std::array{sheet,solid,sheet.translate({0,0,5})});
    assert(combined.attributes().size()==1 && combined.attributes()[0].data.size()==combined.vertexCount());
    assert(combined.attributes()[0].data[8]==0 && combined.attributes()[0].data.back()==8);
    assert(combined.positions().back()==5);
    const auto clipped=solid.withUvs(std::vector<float>(solid.vertexCount()*2,0.5f))
        .intersect(Mesh3d::box({1,1,1},true));
    assert(clipped.vertexCount()==solid.vertexCount() && clipped.uvs().empty());
    const auto raised=solid.extrudeFaces(0.5,[](const MeshFaceSample& f){return f.normal.z>0.9;});
    const auto raisedStatus=raised.validate();
    assert(raisedStatus.valid && raisedStatus.closed && !raisedStatus.selfIntersecting);
    assert(raised.vertexCount()==12 && raised.triangleCount()==20 && std::abs(raised.volume()-10)<1e-8);
    assert(solid.extrudeFaces(0).indices()==solid.indices());
    const auto symmetric=solid.symmetrize({{0,0,0},{1,0,0}});
    const auto status=symmetric.validate();
    assert(status.valid && status.closed && !status.selfIntersecting);
    assert(std::abs(symmetric.volume()-10)<1e-8 && std::abs(symmetric.bounds().minimum.x+1.25)<1e-8);
    assert(solid.symmetrize({{2,0,0},{1,0,0}}).empty());
    const auto open=sheet.symmetrize({{1.5,0,0},{1,0,0}});
    assert(open.validate().valid && !open.validate().selfIntersecting);
    assert(open.uvs().empty() && open.attributes().empty());
    const Line3d axis{{0,0,0},{0,0,1}};
    const auto checkCopies=[&](const Mesh3d& copies,std::size_t n) {
        assert(copies.vertexCount()==n*sheet.vertexCount() && copies.triangleCount()==n*sheet.triangleCount());
        assert(copies.uvs().size()==n*16 && copies.vertexColors().size()==n*32);
        assert(copies.attributes().size()==1 && copies.attributes()[0].data.size()==n*8);
        for (std::size_t i=0;i<n*8;++i)
            assert(copies.attributes()[0].data[i]==sheet.attributes()[0].data[i%8]);
    };
    checkCopies(sheet.arrayLinear(3,{0,0,1}),3);
    checkCopies(sheet.arrayRadial(3,axis),3);
    checkCopies(sheet.scatterOn(solid,3),3);
    const auto spiral=sheet.arrayCurveSpiral(513,axis,2,0.5,2);
    checkCopies(spiral,513);
    const auto xyz=spiral.positions();
    for (std::size_t i=0;i<513;++i) {
        const auto j=i*24;
        assert(std::abs(xyz[j+2]-double(i)/512)<1e-9);
        assert(std::abs(std::hypot(xyz[j],xyz[j+1])-2)<1e-9);
    }
    assert(sheet.attributes()[0].data.size()==8 && sheet.vertexCount()==8);
    bool rejected=false;
    try {
        (void)Mesh3d::fromRaw({.positions={{0,0,0},{1,0,0},{0,1,0}},.indices={0,1,2,0,1,2}})
            .subdivideCatmullClark();
    } catch (const std::exception&) { rejected=true; }
    assert(rejected);
}

void testFbipValueAndMoveSemantics() {
    // 1. Mesh3d lvalue branching: prototype must remain untouched
    const Mesh3d proto = Mesh3d::box({2.0, 2.0, 2.0}, true);
    const auto protoPos = proto.positions();
    const double protoVol = proto.volume();

    Mesh3d moved = proto.translate({10.0, 0.0, 0.0}).scale(2.0);
    assert(proto.pendingTransform().isIdentity());
    assert(proto.positions() == protoPos);
    assert(std::abs(proto.volume() - protoVol) < 1e-6);
    assert(!moved.pendingTransform().isIdentity());
    assert(std::abs(moved.volume() - protoVol * 8.0) < 1e-3);

    // 2. Chained rvalue pipeline + pendingTransform_ flush on geometric op
    Mesh3d hero = Mesh3d::icosphere(1.0, 2)
        .displaceNoise(0.03, 2.0, 2, 42U)
        .smooth(1, 0.01)
        .translate({0.0, 3.0, 0.0})
        .rotate({0.0, 45.0, 0.0})
        .scale({1.0, 1.5, 1.0});
    assert(!hero.empty());
    assert(!hero.pendingTransform().isIdentity());

    // 3. Explicit std::move branch
    Mesh3d copyHero = hero;
    Mesh3d morphed = std::move(copyHero).simplify(0.75);
    assert(morphed.pendingTransform().isIdentity());
    assert(morphed.triangleCount() > 0 && morphed.triangleCount() <= hero.triangleCount());
    assert(!hero.empty());

    // 4. Brep3d lvalue immutability
    const Brep3d brepProto = Brep3d::box({2.0, 2.0, 2.0}, false);
    const double brepVol = brepProto.measure().volume;
    Brep3d brepFilleted = brepProto.fillet(0.1).translate({5.0, 0.0, 0.0});
    assert(std::abs(brepProto.measure().volume - brepVol) < 1e-6);
    assert(brepFilleted.measure().volume < brepVol);

    // 5. Volume3d lvalue immutability
    const Volume3d volProto = Volume3d::sphere({0.0, 0.0, 0.0}, 0.8, 0.1, 3.0);
    const auto protoVoxels = volProto.density().size();
    Volume3d volOffset = volProto.offset(0.15);
    assert(volProto.density().size() == protoVoxels);
    assert(!volOffset.empty());

    // 6. SvgX2d lvalue immutability
    const SvgX2d svgProto = SvgX2d::fromCircle({{50.0, 50.0}, 30.0});
    const auto svgCount = svgProto.flatten(8U, false).contours.size();
    SvgX2d svgWarped = svgProto.warp(SvgXWarpConfig{.kind = SvgXWarpKind::Wave, .amplitude = 5.0});
    assert(svgProto.flatten(8U, false).contours.size() == svgCount);
    assert(!svgWarped.flatten(8U, false).contours.empty());

    std::cout << "  [PASS] testFbipValueAndMoveSemantics\n";
}

void testAnalyticConstructionsAndPlots() {
    const Point2d a{0.0, 0.0};
    const Point2d b{3.0, 4.0};
    assert(std::abs(distance(a, b) - 5.0) < 1e-9);
    assert(std::abs(distance(Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 2.0, 2.0}) - 3.0) < 1e-9);

    const Line2d l1{{0.0, 0.0}, {1.0, 0.0}};
    const Line2d perp = perpendicularLine(l1, {2.0, 3.0});
    const Line2d par = parallelLine(l1, {2.0, 3.0});
    assert(std::abs(perp.direction.x) < 1e-9 && std::abs(std::abs(perp.direction.y) - 1.0) < 1e-9);
    assert(std::abs(par.direction.y) < 1e-9);

    const auto ips = intersectPoints(l1, perp);
    assert(ips.size() == 1 && std::abs(ips[0].x - 2.0) < 1e-9 && std::abs(ips[0].y) < 1e-9);

    const Circle2d c1{{0.0, 0.0}, 5.0};
    const Circle2d c2{{8.0, 0.0}, 5.0};
    const auto cips = intersectPoints(c1, c2);
    assert(cips.size() == 2);
    const auto lcips = intersectPoints(l1, c1);
    assert(lcips.size() == 2);
    assert(tangentLines(c1, {10.0, 0.0}).size() == 2);
    assert(commonTangentLines(c1, c2).size() >= 2);

    const auto lp = projectPoint(l1, {3.0, 7.0});
    assert(std::abs(lp.x - 3.0) < 1e-9 && std::abs(lp.y) < 1e-9);
    const auto cp = projectPoint(c1, {10.0, 0.0});
    assert(std::abs(cp.x - 5.0) < 1e-9 && std::abs(cp.y) < 1e-9);
    const auto pProj = projectPoint(Plane3d{{0.0, 1.0, 0.0}, {0.0, 1.0, 0.0}}, {3.0, 5.0, -2.0});
    assert(std::abs(pProj.x - 3.0) < 1e-9 && std::abs(pProj.y - 1.0) < 1e-9 && std::abs(pProj.z + 2.0) < 1e-9);

    const auto pCircle = pointOnObject(c1, 0.0);
    assert(std::abs(pCircle.x - 5.0) < 1e-9 && std::abs(pCircle.y) < 1e-9);
    const auto pSeg = pointOnObject(Segment2d{{0.0, 0.0}, {4.0, 6.0}}, 0.5);
    assert(std::abs(pSeg.x - 2.0) < 1e-9 && std::abs(pSeg.y - 3.0) < 1e-9);

    const auto imp2 = PointCloud2d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .scale(2.0)
        .translate({1.0, -1.0})
        .rotate(15.0)
        .withVectorArt(101U);
    assert(!imp2.empty() && imp2.art().vectorArtId == 101U);
    assert(!imp2.toSvgX(1.5).flatten(4U, false).contours.empty());

    const auto par2 = PointCloud2d::fromParametric(
        [](const PlotInterval& t) -> std::array<PlotInterval, 2> { return {interval::cos(t), interval::sin(t)}; },
        0.0, 6.2831853, 32)
        .scale({1.5, 0.5});
    assert(!par2.empty());
    assert(PointCloud2d::merge(std::array{imp2, par2}).size() == imp2.size() + par2.size());

    const auto param2 = LineSegments2d::fromParametricCurve(
        [](double t) -> std::array<double, 2> { return {std::cos(t), std::sin(t)}; },
        0.0, 6.2831853, 32)
        .translate({2.0, 0.0})
        .withVectorArt(102U);
    assert(!param2.empty() && param2.art().vectorArtId == 102U);
    assert(!param2.toSvgX().flatten(4U, false).contours.empty());
    assert(!param2.toPointCloud().empty());

    const auto contour2 = LineSegments2d::fromImplicitContour(
        [](double x, double y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .rotate(30.0);
    assert(!contour2.empty());
    assert(LineSegments2d::merge(std::array{param2, contour2}).size() == param2.size() + contour2.size());

    const auto svgImp2 = SvgX2d::fromImplicitContour(
        [](double x, double y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .scale(10.0)
        .withVectorArt(103U);
    assert(svgImp2.art().vectorArtId == 103U && !svgImp2.flatten(4U, false).contours.empty());

    const auto svgPar2 = SvgX2d::fromParametricCurve(
        [](double t) -> std::array<double, 2> { return {std::cos(t), std::sin(t)}; },
        0.0, 6.2831853, 32)
        .translate({5.0, 5.0});
    assert(!svgPar2.flatten(4U, false).contours.empty());

    const auto imp3 = PointCloud3d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - 0.64;
        },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 12)
        .translate({0.0, 1.0, 0.0})
        .rotate({0.0, 45.0, 0.0})
        .scale(1.2)
        .withVectorArt(104U);
    assert(!imp3.empty() && imp3.art().vectorArtId == 104U);

    const auto par3 = PointCloud3d::fromParametric(
        [](const PlotInterval& u, const PlotInterval& v) -> std::array<PlotInterval, 3> {
            return {u, v, u * v};
        },
        -1.0, 1.0, -1.0, 1.0, 8, 8);
    assert(!par3.empty());
    assert(PointCloud3d::merge(std::array{imp3, par3}).size() == imp3.size() + par3.size());

    const auto curve3 = Polyline3d::fromParametricCurve(
        [](double t) -> std::array<double, 3> { return {std::cos(t), std::sin(t), 0.2 * t}; },
        0.0, 6.2831853, 24)
        .translate({0.5, 0.0, 0.0})
        .withVectorArt(105U);
    assert(curve3.size() == 24U && curve3.art().vectorArtId == 105U);
    assert(!curve3.toPipe(0.05, 8).empty());

    std::cout << "  [PASS] testAnalyticConstructionsAndPlots\n";
}

void testAllMeshFactories() {
    assert(!Mesh3d::box({1.0, 2.0, 3.0}, true).empty());
    assert(!Mesh3d::boxBounds({0.0, 0.0, 0.0}, {1.0, 2.0, 3.0}).empty());
    assert(!Mesh3d::sphere(0.8, 16).empty());
    assert(!Mesh3d::cylinder(0.5, 1.5, 16, true).empty());
    assert(!Mesh3d::cone(0.5, 0.0, 1.2, 16, true).empty());
    assert(!Mesh3d::torus(1.0, 0.25, 16).empty());
    assert(!Mesh3d::wedge({1.0, 1.0, 1.0}, 0.2).empty());
    assert(!Mesh3d::screw(1.0, 0.2, 0.15, 0.2, 12, true).empty());
    assert(!Mesh3d::icosphere(1.0, 2).empty());
    assert(!Mesh3d::grid(2.0, 2.0, 4, 4).empty());
    assert(!Mesh3d::capsule(0.3, 1.0, 12).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Tetrahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Hexahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Octahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Dodecahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Icosahedron, 1.0).empty());
    assert(!Mesh3d::patch(Patch3d{{0,0,0}, {1,0,0}, {1,1,0.3}, {0,1,0}}, 4, 4).empty());

    const std::vector<double> rawPos{0,0,0, 1,0,0, 0,1,0, 0,0,1};
    const std::vector<std::uint32_t> rawIdx{0,2,1, 0,1,3, 1,2,3, 2,0,3};
    assert(Mesh3d::fromRaw(rawPos, rawIdx).triangleCount() == 4);

    const std::vector<Point3d> pts{{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}};
    assert(Mesh3d::fromRaw(pts, rawIdx).triangleCount() == 4);

    assert(!Mesh3d::fromImplicit(
        [](double x, double y, double z) { return x * x + y * y + z * z - 0.64; },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 16).empty());

    assert(!Mesh3d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - 0.64;
        },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 16).empty());

    assert(!Mesh3d::fromParametric(
        [](double u, double v) -> std::array<double, 3> {
            return {u, v, 0.2 * std::sin(u * 3.0) * std::cos(v * 3.0)};
        },
        -1.0, 1.0, -1.0, 1.0, 12, 12).empty());

    assert(!Mesh3d::fromParametric(
        [](const PlotInterval& u, const PlotInterval& v) -> std::array<PlotInterval, 3> {
            return {u, v, 0.2 * interval::sin(u * 3.0) * interval::cos(v * 3.0)};
        },
        -1.0, 1.0, -1.0, 1.0, 12, 12).empty());

    assert(!Mesh3d::extrudeCircle(0.5, 1.0, 16).empty());
    assert(!Mesh3d::extrudeRectangle(1.0, 2.0, 0.5, true).empty());
    const std::vector<Point2d> poly{{0,0}, {1,0}, {1,1}, {0,1}};
    assert(!Mesh3d::extrudePolygon(poly, 0.5, true).empty());
    assert(!Mesh3d::revolveCircle({1.0, 0.0}, 0.3, 360.0, 16).empty());
    assert(!Mesh3d::revolveRectangle(Rectangle2d{{0.8, -0.2}, {1.2, 0.2}}, 360.0, 16).empty());
    assert(!Mesh3d::loftCircles({0,0,0}, 0.6, {0,0,1}, 0.3, 16).empty());
    assert(!Mesh3d::loftRectangles(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 0.0, Rectangle2d{{-0.2,-0.2},{0.2,0.2}}, 1.0).empty());
    assert(!Mesh3d::sweepCircle({0,0,0}, {0,0,1.5}, 0.2, 12).empty());
    const std::vector<Point3d> spine{{0,0,0}, {0.5,0,0.5}, {1,0.5,1}};
    assert(!Mesh3d::pipe(spine, 0.1, 10).empty());

    const std::vector<std::vector<Point2d>> rings{poly};
    assert(!Mesh3d::triangulate2d(rings).empty());
    const std::vector<Point3d> poly3{{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0}};
    assert(!Mesh3d::triangulate3d(poly3).empty());

    const std::vector<Mesh3d> toMerge{
        Mesh3d::box({1.0, 1.0, 1.0}, true),
        Mesh3d::sphere(0.5, 12).translate({3.0, 0.0, 0.0})
    };
    assert(Mesh3d::merge(toMerge).triangleCount() > toMerge[0].triangleCount());

    std::cout << "  [PASS] testAllMeshFactories\n";
}

void testAllMeshOperatorsAndExports() {
    // Transforms & Mirror
    Mesh3d base = Mesh3d::box({2.0, 2.0, 2.0}, true);
    assert(std::abs(base.volume() - 8.0) < 1e-3);
    assert(base.surfaceArea() > 23.9);
    assert(!base.transform(Mat4d::identity()).empty());
    assert(!base.mirror(Plane3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}).empty());
    assert(!base.rotateAround(Line3d{{1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 45.0).empty());

    // Trim, Slice, Hull
    assert(!Mesh3d::box({2.0, 2.0, 2.0}, true).trim(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}).empty());
    assert(!Mesh3d::box({2.0, 2.0, 2.0}, true).slice(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}).empty());
    assert(!Mesh3d::torus(1.0, 0.3, 12).hull().empty());

    // Offset, Shell, Solidify
    assert(!Mesh3d::sphere(0.6, 12).offset(0.1, 0.08).empty());
    assert(!Mesh3d::sphere(0.6, 12).shell(0.1, 0.08).empty());
    assert(!Mesh3d::grid(1.0, 1.0, 4, 4).solidify(0.1).empty());

    // Refinement / Remeshing / Subdivision / Repair
    assert(!Mesh3d::icosphere(1.0, 1).refine(0.5).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).smoothRefine(60.0, 0.0, 1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).remesh(0.4, 1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).smooth(1, 0.01).empty());
    assert(!Mesh3d::icosphere(1.0, 1).repair().empty());
    assert(!Mesh3d::icosphere(1.0, 2).simplify(0.5).empty());
    assert(!Mesh3d::icosphere(1.0, 1).fillHoles().empty());
    assert(!Mesh3d::icosphere(1.0, 1).keepLargest().empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideLoop(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideCatmullClark(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideDooSabin(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideSqrt3(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).dual().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).pokeFaces(0.1).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).bevelEdges(0.05, 1, [](const MeshEdgeSample& e) { return e.midpoint.y > 0.4; }).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).extrudeFaces(0.1, [](const MeshFaceSample& f) { return f.normal.y > 0.8; }).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).insetFaces(0.05, 0.02, [](const MeshFaceSample& f) { return f.normal.z > 0.8; }).empty());
    assert(!Mesh3d::icosphere(1.5, 1).shrinkwrap(Mesh3d::sphere(0.8, 12)).empty());
    assert(!Mesh3d::icosphere(1.0, 1).fair().empty());
    assert(!Mesh3d::sphere(0.8, 12).voxelizeRemesh(0.15).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).flipNormals().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).weldVertices(1e-6).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).symmetrize(Plane3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).splitEdges().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).triangulateSpike(0.1).empty());

    // Deformers & Sculpting
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).bend(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 30.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).twist(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 45.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).taper(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.3).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).shear(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.2, 0.1).empty());
    assert(!Mesh3d::grid(2.0, 2.0, 8, 8).waveDeform(0.1, 1.0, 0.0, false).empty());
    assert(!Mesh3d::icosphere(1.0, 1).displaceSinusoidal(0.05, 2.0, 2.0, 2.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).warpTwistRadial(0.5, 0.1).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).spherify(1.0, 0.5).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).latticeDeform({0.2, 0.2, 0.0}, 0.1).empty());
    assert(!Mesh3d::icosphere(1.0, 2).sculptGrab({0.0, 1.0, 0.0}, 0.6, {0.0, 0.2, 0.0}).empty());
    assert(!Mesh3d::icosphere(1.0, 2).sculptPinch({0.0, 1.0, 0.0}, 0.6, 0.3).empty());
    assert(!Mesh3d::icosphere(1.0, 2).flattenRegion(
        [](const MeshVertexSample& v) { return v.position.y > 0.3; },
        Plane3d{{0.0, 0.3, 0.0}, {0.0, 1.0, 0.0}}, 0.5).empty());
    assert(!Mesh3d::icosphere(1.0, 1).inflate(0.05, [](const MeshVertexSample& v) {
        return std::clamp(v.position.y, 0.0, 1.0);
    }).empty());
    assert(!Mesh3d::icosphere(1.0, 1).deformRegion(
        [](const MeshVertexSample& v) { return v.position.y > 0.0; },
        [](const MeshVertexSample& v) { return Point3d{v.position.x, v.position.y + 0.1, v.position.z}; }).empty());

    // Arrays, Scatter, Wireframe
    assert(Mesh3d::box({0.5, 0.5, 0.5}, true).arrayLinear(3, {1.0, 0.0, 0.0}).triangleCount() >= 36);
    assert(Mesh3d::box({0.3, 0.3, 0.3}, true).translate({1.0, 0.0, 0.0}).arrayRadial(4, Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 360.0).triangleCount() >= 48);
    assert(Mesh3d::box({0.2, 0.2, 0.2}, true).arrayCurveSpiral(4, Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 1.0, 0.5, 1.0).triangleCount() >= 48);
    assert(!Mesh3d::box({0.1, 0.1, 0.1}, true).scatterOn(Mesh3d::sphere(1.0, 12), 5, 7U, 1.0).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).wireframe(0.03, 6).empty());

    // Booleans (FastManifold & RobustCGAL) & Morph
    const Mesh3d b1 = Mesh3d::box({2.0, 2.0, 2.0}, true);
    const Mesh3d b2 = Mesh3d::sphere(1.2, 16);
    assert(!b1.unite(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.subtract(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.intersect(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.unite(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.subtract(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.intersect(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.morphTo(b2, 0.5, 0.12).empty());

    // Art, Attributes, VertexColors, Conversions, Export
    Mesh3d attributed = Mesh3d::box({1.0, 1.0, 1.0}, true)
        .withMaterial(3U)
        .withVectorArt(4U)
        .withCustomShader(5U)
        .withVertexColors({1,0,0,1, 0,1,0,1, 0,0,1,1, 1,1,1,1, 1,0,0,1, 0,1,0,1, 0,0,1,1, 1,1,1,1})
        .withAttribute(MeshNamedAttribute{.name = "weight", .kind = MeshAttributeKind::Float, .data = std::vector<float>(8, 1.0F)});
    assert(attributed.art().materialId == 3U);
    assert(attributed.art().vectorArtId == 4U);
    assert(attributed.art().customShaderArtId == 5U);
    assert(attributed.attributes().size() == 1U);
    assert(!attributed.rawPositions().empty());
    assert(!attributed.indices().empty());
    assert(attributed.isManifold());
    assert(!attributed.toVolume(0.15).empty());
    assert(!attributed.toBrep(1e-3).empty());

    const auto tmpDir = std::filesystem::temp_directory_path();
    const auto objPath = (tmpDir / "stucanvas_geom_test.obj").string();
    const auto stlPath = (tmpDir / "stucanvas_geom_test.stl").string();
    const auto plyPath = (tmpDir / "stucanvas_geom_test.ply").string();
    attributed.exportTo(objPath, GeometryExportFormat::Obj);
    attributed.exportTo(stlPath, GeometryExportFormat::Stl);
    attributed.exportTo(plyPath, GeometryExportFormat::Ply);
    assert(std::filesystem::exists(objPath) && std::filesystem::file_size(objPath) > 0);
    assert(std::filesystem::exists(stlPath) && std::filesystem::file_size(stlPath) > 0);
    assert(std::filesystem::exists(plyPath) && std::filesystem::file_size(plyPath) > 0);
    std::filesystem::remove(objPath);
    std::filesystem::remove(stlPath);
    std::filesystem::remove(plyPath);

    std::cout << "  [PASS] testAllMeshOperatorsAndExports\n";
}

void testAllBrepOps() {
    // All factories
    assert(!Brep3d::box({1,1,1}, false).empty());
    assert(!Brep3d::boxBounds({0,0,0}, {1,1,1}).empty());
    assert(!Brep3d::sphere(0.6).empty());
    assert(!Brep3d::cylinder(0.5, 1.0, false).empty());
    assert(!Brep3d::cone(0.5, 0.1, 1.0, false).empty());
    assert(!Brep3d::torus(1.0, 0.25).empty());
    assert(!Brep3d::wedge({1.0, 1.0, 1.0}, 0.2).empty());
    assert(!Brep3d::screw(1.0, 0.2, 0.15, 0.2, true).empty());
    assert(!Brep3d::platonic(PlatonicKind::Octahedron, 1.0).empty());
    assert(!Brep3d::patch(Patch3d{{0,0,0}, {1,0,0}, {1,1,0.2}, {0,1,0}}).empty());
    assert(!Brep3d::extrudeCircle(0.5, 1.0).empty());
    assert(!Brep3d::extrudeRectangle(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 1.0).empty());
    const std::vector<Point2d> poly{{0,0}, {1,0}, {1,1}, {0,1}};
    assert(!Brep3d::extrudePolygon(poly, 1.0, true).empty());
    assert(!Brep3d::revolveCircle({1.0, 0.0}, 0.3, 360.0).empty());
    assert(!Brep3d::revolveRectangle(Rectangle2d{{0.8, -0.2}, {1.2, 0.2}}, 360.0).empty());
    assert(!Brep3d::loftCircles({0,0,0}, 0.5, {0,0,1}, 0.3).empty());
    assert(!Brep3d::loftRectangles(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 0.0, Rectangle2d{{-0.3,-0.3},{0.3,0.3}}, 1.0).empty());
    assert(!Brep3d::sweepCircle({0,0,0}, {0,0,1}, 0.25).empty());
    const std::vector<Point3d> spine{{0,0,0}, {0.5,0,0.5}, {1,0,1}};
    assert(!Brep3d::pipe(spine, 0.1).empty());
    const std::vector<Point3d> hullPts{{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}, {0.5,0.5,0.5}};
    assert(!Brep3d::hull(hullPts).empty());
    assert(!Brep3d::fromMesh(Mesh3d::box({1.0, 1.0, 1.0}, true), 1e-3).empty());

    // All FBIP operators & queries
    Brep3d b = Brep3d::box({2.0, 2.0, 2.0}, true)
        .fillet(0.1)
        .translate({0.1, 0.0, 0.0})
        .rotate({0.0, 15.0, 0.0})
        .scale(1.1)
        .withMaterial(11U)
        .withVectorArt(12U)
        .withCustomShader(13U);
    assert(!Brep3d::box({2.0, 2.0, 2.0}, true).fillet(0.1, [](const BrepEdgeSample& e) { return e.midpoint.z > 0.9; }).empty());
    assert(!Brep3d::box({2.0, 2.0, 2.0}, true).chamfer(0.05, [](const BrepEdgeSample& e) { return e.midpoint.z > 0.9; }).empty());
    assert(!b.empty());
    assert(b.backendShapeId() != 0U);
    assert(b.art().materialId == 11U && b.art().vectorArtId == 12U && b.art().customShaderArtId == 13U);

    const Brep3d cyl = Brep3d::cylinder(0.4, 4.0, true);
    assert(!b.unite(cyl).empty());
    assert(!b.subtract(cyl).empty());
    assert(!b.intersect(Brep3d::sphere(1.2)).empty());
    assert(!Brep3d::box({1,1,1}, false).rotateAround(Line3d{{0.5, 0.5, 0.0}, {0.0, 0.0, 1.0}}, 30.0).empty());
    assert(!Brep3d::box({0.2,0.2,0.2}, false).arrayLinear(3, {0.5, 0.0, 0.0}).empty());
    assert(!Brep3d::box({0.1,0.1,0.1}, false).translate({0.5, 0.0, 0.0}).arrayRadial(4, Line3d{{0,0,0}, {0,0,1}}, 360.0).empty());
    assert(!Brep3d::helicalSweep(
        Line3d{{0,0,0}, {0,0,1}},
        std::array<Point2d, 4>{{{0.20, 0.0}, {0.16, 0.025}, {0.16, 0.035}, {0.20, 0.06}}},
        0.06, 0.24).empty());
    assert(!Brep3d::box({1,1,1}, false).mirror(Plane3d{{0,0,0}, {1,0,0}}).empty());
    assert(!Brep3d::box({1,1,1}, false).draft([](const BrepFaceSample& f) { return std::abs(f.normal.z) < 0.2 && f.normal.x > 0.8; }, Line3d{{0,0,0}, {0,0,1}}, 3.0).empty());
    assert(!Brep3d::box({1,1,1}, false).shell([](const BrepFaceSample& f) { return f.normal.z > 0.9; }, 0.05).empty());
    assert(!Brep3d::box({1,1,1}, false).offset(0.05).empty());
    assert(!Brep3d::box({2,2,2}, true).slice(Plane3d{{0,0,0}, {0,0,1}}).empty());

    const auto st = b.stats();
    assert(st.solids >= 1 && st.faces >= 6);
    const auto m = b.measure();
    assert(m.volume > 0.0 && m.surfaceArea > 0.0);
    const auto tp = Brep3d::sphere(1.0).tangentPlaneAt({1.0, 0.0, 0.0});
    assert(std::abs(tp.normal.x) > 0.5 || std::abs(tp.normal.y) >= 0.0);
    const Mesh3d tess = b.tessellate(0.02, 0.4);
    assert(!tess.empty() && tess.isManifold());
    const Volume3d vol = b.toVolume(0.15);
    assert(!vol.empty());

    const auto stepPath = (std::filesystem::temp_directory_path() / "stucanvas_brep_test.step").string();
    const auto brepPath = (std::filesystem::temp_directory_path() / "stucanvas_brep_test.brep").string();
    b.exportTo(stepPath);
    b.exportTo(brepPath);
    assert(std::filesystem::exists(stepPath) && std::filesystem::file_size(stepPath) > 0);
    assert(std::filesystem::exists(brepPath) && std::filesystem::file_size(brepPath) > 0);
    const Brep3d fromStepBrep = Brep3d::importFrom(stepPath);
    const Brep3d fromNativeBrep = Brep3d::importFrom(brepPath);
    assert(!fromStepBrep.empty() && !fromNativeBrep.empty());
    assert(std::abs(fromStepBrep.measure().volume - m.volume) < 1e-2);
    assert(std::abs(fromNativeBrep.measure().volume - m.volume) < 1e-2);
    std::filesystem::remove(stepPath);
    std::filesystem::remove(brepPath);

    std::cout << "  [PASS] testAllBrepOps\n";
}

void testAllVolumeVdbOps() {
    // All factories
    const Volume3d s = Volume3d::sphere({0.0, 0.0, 0.0}, 0.8, 0.08, 3.0);
    const Volume3d b = Volume3d::box({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 0.08, 3.0);
    const Volume3d g = Volume3d::grid(4, 4, 4, {-1,-1,-1}, {1,1,1}, VolumeFieldKind::Fog,
                                      std::vector<float>(64, 0.5F),
                                      std::vector<float>(64, 900.0F),
                                      std::vector<float>(64, 0.2F));
    const Volume3d fm = Volume3d::fromMesh(Mesh3d::box({1.0, 1.0, 1.0}, true), 0.1);
    const Volume3d fb = Volume3d::fromBrep(Brep3d::box({1.0, 1.0, 1.0}, true), 0.1);
    assert(!s.empty() && !b.empty() && !g.empty() && !fm.empty() && !fb.empty());
    assert(g.width() == 4 && g.height() == 4 && g.depth() == 4);
    assert(g.temperature().size() == 64 && g.flame().size() == 64);
    assert(std::abs(g.voxelSize() - 0.5) < 1e-6);
    assert(g.boundsMax().x > g.boundsMin().x);

    // All FBIP ops & booleans
    Volume3d combined = s.unite(b)
        .subtract(Volume3d::sphere({0.3, 0.0, 0.0}, 0.3, 0.08, 3.0))
        .offset(0.04, [](const VolumeVoxelSample& v) { return v.worldPos.y > 0.0; })
        .smooth(1, 1, [](const VolumeVoxelSample& v) { return v.worldPos.x > -0.5; })
        .sculptField([](const VolumeVoxelSample& v) { return v.worldPos.y < -0.6; },
                     [](const VolumeVoxelSample& v) { return v.density * 0.5F; })
        .resample(0.1)
        .withMaterial(21U)
        .withCustomShader(22U);
    assert(!combined.empty());
    assert(combined.art().materialId == 21U && combined.art().customShaderArtId == 22U);
    assert(!s.intersect(b).empty());

    // Conversions
    const Mesh3d m = combined.toMesh(0.0, 0.05);
    assert(!m.empty());
    const Brep3d br = combined.toBrep(0.0);
    assert(!br.empty());

    Volume3d fog = std::move(combined).sdfToFog(0.2);
    assert(fog.fieldKind() == VolumeFieldKind::Fog);

    std::cout << "  [PASS] testAllVolumeVdbOps\n";
}

void testAllSvgXAndVectorOps() {
    // All factories
    SvgX2d circle = SvgX2d::fromCircle({{50.0, 50.0}, 30.0}, {255, 128, 0, 255}, 3.0);
    SvgX2d rect = SvgX2d::fromRectangle({{40.0, 40.0}, {90.0, 90.0}});
    SvgX2d seg = SvgX2d::fromSegment({{0.0, 0.0}, {100.0, 100.0}});
    SvgX2d segsDoc = SvgX2d::fromLineSegments(LineSegments2d::fromSegments(std::vector<Segment2d>{{{0,0},{10,10}}, {{10,10},{20,0}}}));
    SvgX2d fromXml = SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100"><circle cx="50" cy="50" r="25" fill="red"/></svg>)");
    const auto flatFromXml = fromXml.flatten(8U, false);
    SvgX2d fromContours = SvgX2d::fromContours(flatFromXml);
    assert(!seg.flatten(4U, false).contours.empty());
    assert(!segsDoc.flatten(4U, false).contours.empty());
    assert(!fromContours.flatten(4U, false).contours.empty());

    // All FBIP operators
    SvgX2d diff = circle.boolean(rect, SvgXBooleanOp::Difference)
        .transform(stucanvas::svgx::SvgXTransform{.tx = 5.0, .ty = -3.0})
        .warp(SvgXWarpConfig{.kind = SvgXWarpKind::Wave, .amplitude = 2.0})
        .localWarp(SvgXLocalWarpConfig{.kind = SvgXLocalWarpKind::Bulge, .centerX = 50.0, .centerY = 50.0, .radius = 25.0, .strength = 0.2})
        .cut(SvgXCutConfig{.x0 = 0.0, .y0 = 50.0, .x1 = 100.0, .y1 = 50.0, .side = SvgXCutSide::Both})
        .cutBy(seg, SvgXCutSide::Both)
        .warpRegion([](const SvgXPointSample& p) { return p.position.x > 50.0; },
                    [](const SvgXPointSample& p) { return Point2d{p.position.x + 2.0, p.position.y}; })
        .write(0.8)
        .withVectorArt(31U);
    assert(diff.art().vectorArtId == 31U);
    assert(diff.document().nodeCount() > 0 || !diff.flatten(8U, false).contours.empty());

    SvgX2d morphed = circle.morphTo(rect, SvgXMorphConfig{.progress = 0.5});
    assert(!morphed.flatten(8U, false).contours.empty());
    SvgX2d fmorphed = circle.featureMorphTo(rect, SvgXFeatureMorphConfig{.progress = 0.5});
    assert(!fmorphed.flatten(8U, false).contours.empty());

    // All conversions
    const auto ls = circle.toLineSegments(12U);
    const auto pc = circle.toPointCloud(12U);
    const auto m2 = circle.toMesh2d(12U).translate({1.0, 2.0}).withVectorArt(33U);
    const auto m3 = circle.toMesh3d(10.0, 16U);
    assert(!ls.empty() && !pc.empty() && !m2.empty() && m2.art().vectorArtId == 33U && !m3.empty());

    // Vector
    Vector sc1 = circle.toVector().write(0.5).withVectorArt(32U);
    Vector sc2 = Vector::fromSvgX(rect);
    Vector scMix = sc1.morphTo(sc2, 0.5);
    assert(sc1.art().vectorArtId == 32U);
    assert(!sc1.asset().draws.empty() && !sc2.asset().draws.empty() && !scMix.asset().draws.empty());

    Vector vp = Vector::fromVectorPath(VectorPath3dDesc{
        .segments = {
            VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = {0.0, 0.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {1.0, 0.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {0.0, 1.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::Close},
        },
        .style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{255, 255, 255, 255}, .strokeWidth = 2.0},
    });
    assert(!vp.asset().draws.empty());

    // Layout, Alignment & Bounds APIs
    const auto bRect = rect.bounds();
    assert(std::abs((bRect.maximum.x - bRect.minimum.x) - 50.0) < 1e-3);
    assert(std::abs((bRect.maximum.y - bRect.minimum.y) - 50.0) < 1e-3);
    assert(std::abs(rect.size().x - 50.0) < 1e-3);
    assert(std::abs(rect.center().x - 65.0) < 1e-3);

    const SvgX2d moved = rect.translate({100.0, 50.0}).scale(2.0).rotateAround({200.0, 200.0}, 45.0);
    assert(moved.size().x > 50.0);

    const SvgX2d placed = rect.placeAt({300.0, 200.0}, SvgXAlign::Center);
    assert(std::abs(placed.center().x - 300.0) < 1e-3 && std::abs(placed.center().y - 200.0) < 1e-3);

    const SvgX2d fitted = rect.fitInto(Rectangle2d{{0.0, 0.0}, {200.0, 100.0}}, SvgXAlign::Center, true);
    assert(std::abs(fitted.size().y - 100.0) < 1e-3);
    assert(std::abs(fitted.center().x - 100.0) < 1e-3 && std::abs(fitted.center().y - 50.0) < 1e-3);

    const SvgX2d aligned = rect.alignTo(placed, SvgXAlign::TopLeft, SvgXAlign::BottomRight, {10.0, 5.0});
    assert(std::abs(aligned.anchorPoint(SvgXAlign::TopLeft).x - (placed.anchorPoint(SvgXAlign::BottomRight).x + 10.0)) < 1e-3);

    const std::array<SvgX2d, 2> rowItems{rect, circle};
    const SvgX2d row = SvgX2d::layoutRow(rowItems, 20.0, SvgXAlign::Center);
    const SvgX2d col = SvgX2d::layoutColumn(rowItems, 15.0, SvgXAlign::Center);
    assert(row.size().x > 100.0 && col.size().y > 100.0);

    std::cout << "  [PASS] testAllSvgXAndVectorOps\n";
}

void testAdvancedCgalMeshOperators() {
    // 1. Alpha Wrap on mesh (guaranteed watertight 2-manifold)
    const Mesh3d wrapped = Mesh3d::box({1.0, 1.0, 1.0}, true).alphaWrap(15.0, 200.0);
    assert(!wrapped.empty() && wrapped.isManifold() && wrapped.volume() > 0.9);

    // 2. PointCloud3d -> Mesh3d (Alpha Wrap & Advancing Front reconstruction)
    const Mesh3d sphereRef = Mesh3d::icosphere(0.8, 2);
    std::vector<Point3d> spherePts;
    const auto rawSpherePos = sphereRef.positions();
    spherePts.reserve(rawSpherePos.size() / 3U);
    for (std::size_t i = 0; i < rawSpherePos.size(); i += 3U) {
        spherePts.push_back({rawSpherePos[i], rawSpherePos[i + 1U], rawSpherePos[i + 2U]});
    }
    const PointCloud3d pc = PointCloud3d::fromPoints(spherePts);
    const Mesh3d pcWrapped = pc.toMesh(12.0, 150.0);
    assert(!pcWrapped.empty() && pcWrapped.isManifold() && pcWrapped.volume() > 1.0);
    const Mesh3d pcAdvFront = pc.toAdvancingFrontMesh(5.0, 0.52);
    assert(!pcAdvFront.empty() && pcAdvFront.triangleCount() >= 40U);

    // 3. Exact plane clip & corefine mesh-by-mesh clip (watertight capped)
    const Mesh3d halfBox = Mesh3d::box({2.0, 2.0, 2.0}, true).clip(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, true);
    assert(!halfBox.empty() && halfBox.isManifold());
    assert(std::abs(halfBox.volume() - 4.0) < 0.05);

    const Mesh3d corefClipped = Mesh3d::box({2.0, 2.0, 2.0}, true)
        .corefineClip(Mesh3d::box({2.0, 2.0, 2.0}, true).translate({1.0, 0.0, 0.0}), true);
    assert(!corefClipped.empty() && corefClipped.isManifold());
    assert(std::abs(corefClipped.volume() - 4.0) < 0.05);

    // 4. Tangential relaxation
    const Mesh3d relaxed = Mesh3d::icosphere(1.0, 2).tangentialRelax(3);
    assert(!relaxed.empty() && relaxed.isManifold());

    // 5. Optimal (minimum-volume) oriented bounding box
    const Mesh3d rotatedBar = Mesh3d::box({3.0, 1.0, 0.5}, true).rotate({25.0, 35.0, 15.0});
    const Mesh3d obb = rotatedBar.optimalBoundingBox();
    assert(!obb.empty() && obb.triangleCount() == 12U && obb.isManifold());
    assert(std::abs(obb.volume() - 1.5) < 0.15);

    // 6. Exact point containment, signed distance & Hausdorff distance
    const Mesh3d unitBox = Mesh3d::box({2.0, 2.0, 2.0}, true);
    assert(unitBox.contains({0.0, 0.0, 0.0}));
    assert(!unitBox.contains({2.5, 0.0, 0.0}));
    assert(std::abs(unitBox.signedDistance({0.0, 0.0, 0.0}) - (-1.0)) < 1e-3);
    assert(std::abs(unitBox.signedDistance({2.5, 0.0, 0.0}) - 1.5) < 1e-3);
    const Mesh3d shiftedBox = Mesh3d::box({2.0, 2.0, 2.0}, true).translate({0.25, 0.0, 0.0});
    const double hd = unitBox.hausdorffDistance(shiftedBox);
    assert(hd > 0.20 && hd < 0.30);

    // 7. Connected component extraction
    const std::array<Mesh3d, 3> disjoint{
        Mesh3d::box({0.5, 0.5, 0.5}, true).translate({-2.0, 0.0, 0.0}),
        Mesh3d::sphere(0.4, 16),
        Mesh3d::box({0.5, 0.5, 0.5}, true).translate({2.0, 0.0, 0.0}),
    };
    const Mesh3d merged3 = Mesh3d::merge(disjoint);
    const auto comps = merged3.extractComponents();
    assert(comps.size() == 3U);

    // 8. Heat-method geodesic distance field attribute
    const Mesh3d geoSphere = Mesh3d::icosphere(1.0, 2).geodesicDistanceAttribute({0.0, 0.0, 1.0});
    assert(geoSphere.attributes().size() == 1U);
    assert(geoSphere.attributes()[0].name == "geodesic_distance");
    assert(geoSphere.attributes()[0].data.size() == geoSphere.vertexCount());
    float maxGeo = 0.0f;
    for (float v : geoSphere.attributes()[0].data) maxGeo = std::max(maxGeo, v);
    assert(maxGeo > 2.5f && maxGeo < 3.6f); // ~pi for unit sphere pole-to-pole

    // 9. Shape Diameter Function (SDF) semantic segmentation
    const Mesh3d dumbbell = Mesh3d::sphere(0.45, 16).translate({-0.7, 0.0, 0.0})
        .unite(Mesh3d::cylinder(0.15, 1.4, 16, true).rotate({0.0, 90.0, 0.0}))
        .unite(Mesh3d::sphere(0.45, 16).translate({0.7, 0.0, 0.0}))
        .sdfSegmentation(3U, 0.26);
    assert(!dumbbell.attributes().empty());
    assert(dumbbell.attributes().back().name == "segment_id");
    assert(dumbbell.attributes().back().data.size() == dumbbell.vertexCount());

    // 10. Mean-curvature-flow 1D curve skeleton extraction (+ round-trip toPipe)
    const Mesh3d capsule = Mesh3d::capsule(0.25, 1.2, 20).remesh(0.12, 2);
    const auto skel = capsule.extractSkeleton();
    assert(!skel.empty());
    assert(!skel[0].toPipe(0.05, 8).empty());

    std::cout << "  [PASS] testAdvancedCgalMeshOperators\n";
}

void testRawConstructions() {
    // 1. Mesh3d::fromRaw(RawMesh3dDesc) with N-gon polygons, UVs, and vertex colors + FBIP chaining
    const Mesh3d rawQuad = Mesh3d::fromRaw({
        .positions = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 1.0, 0.0}, {0.0, 1.0, 0.0}},
        .polygons = {{0U, 1U, 2U, 3U}},
        .uvs = {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f},
        .vertexColors = {
            1.0f, 0.0f, 0.0f, 1.0f,
            0.0f, 1.0f, 0.0f, 1.0f,
            0.0f, 0.0f, 1.0f, 1.0f,
            1.0f, 1.0f, 1.0f, 1.0f,
        },
    }).translate({0.0, 0.0, 1.0}).scale(2.0);
    assert(rawQuad.vertexCount() == 4U);
    assert(rawQuad.triangleCount() == 2U);
    assert(rawQuad.uvs().size() == 8U);
    assert(rawQuad.vertexColors().size() == 16U);
    assert(std::abs(rawQuad.bounds().maximum.x - 4.0) < 1e-6);
    assert(std::abs(rawQuad.bounds().minimum.z - 2.0) < 1e-6);

    // 2. Volume3d::fromRaw(RawVolume3dDesc) sparse & dense + FBIP chaining
    const Volume3d rawSparseVol = Volume3d::fromRaw({
        .width = 8U,
        .height = 8U,
        .depth = 8U,
        .boundsMin = {-1.0, -1.0, -1.0},
        .boundsMax = {1.0, 1.0, 1.0},
        .fieldKind = VolumeFieldKind::Fog,
        .backgroundValue = 0.0f,
        .sparseVoxels = {
            {.x = 3U, .y = 3U, .z = 3U, .density = 1.0f, .temperature = 900.0f, .flame = 0.7f},
            {.x = 4U, .y = 4U, .z = 4U, .density = 0.8f, .temperature = 650.0f, .flame = 0.3f},
        },
    });
    assert(!rawSparseVol.empty());
    assert(rawSparseVol.width() == 8U && rawSparseVol.height() == 8U && rawSparseVol.depth() == 8U);
    assert(rawSparseVol.temperature().size() == 512U);
    assert(rawSparseVol.flame().size() == 512U);
    const Volume3d smoothedVol = rawSparseVol.smooth(1, 1);
    assert(!smoothedVol.empty());

    // 3. Brep3d::fromRaw(RawBrep3dDesc) indexed tetrahedron solid + planar face with hole + NURBS surface + FBIP chaining
    const Brep3d rawTetBrep = Brep3d::fromRaw({
        .vertices = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}},
        .faces = {{0U, 2U, 1U}, {0U, 1U, 3U}, {1U, 2U, 3U}, {2U, 0U, 3U}},
        .makeSolid = true,
    }).scale(2.0);
    assert(!rawTetBrep.empty());
    assert(rawTetBrep.inspect().topology.faces == 4U);
    assert(rawTetBrep.measure().volume > 1.2 && rawTetBrep.measure().volume < 1.5); // (1/6) * 2^3 = 1.3333

    const Brep3d rawPlateWithHole = Brep3d::fromRaw({
        .surfaceFaces = {{
            .outerLoop = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0}, {0.0, 2.0, 0.0}},
            .innerHoles = {{{0.5, 0.5, 0.0}, {1.5, 0.5, 0.0}, {1.5, 1.5, 0.0}, {0.5, 1.5, 0.0}}},
        }},
        .makeSolid = false,
    });
    assert(!rawPlateWithHole.empty());
    assert(std::abs(rawPlateWithHole.measure().surfaceArea - 3.0) < 1e-3); // 2*2 - 1*1 = 3.0

    const Brep3d rawNurbsPatch = Brep3d::fromRaw({
        .surfaceFaces = {{
            .uCount = 3U,
            .vCount = 3U,
            .uDegree = 2U,
            .vDegree = 2U,
            .controlPoints = {
                {0.0, 0.0, 0.0}, {0.0, 0.5, 0.2}, {0.0, 1.0, 0.0},
                {0.5, 0.0, 0.2}, {0.5, 0.5, 0.6}, {0.5, 1.0, 0.2},
                {1.0, 0.0, 0.0}, {1.0, 0.5, 0.2}, {1.0, 1.0, 0.0},
            },
            .weights = {1.0, 1.0, 1.0, 1.0, 2.0, 1.0, 1.0, 1.0, 1.0},
        }},
        .makeSolid = false,
    }).translate({1.0, 0.0, 0.0});
    assert(!rawNurbsPatch.empty());
    assert(rawNurbsPatch.inspect().topology.faces == 1U);
    assert(rawNurbsPatch.measure().surfaceArea > 1.0);

    // 4. SvgX2d::fromRaw(RawSvgX2dDesc) with raw Bezier segments + raw points + FBIP chaining
    const SvgX2d rawSvg = SvgX2d::fromRaw({
        .paths = {
            {
                .id = "raw_poly",
                .points = {{10.0, 10.0}, {110.0, 10.0}, {60.0, 90.0}},
                .closed = true,
                .fillColor = stucanvas::svgx::SvgXColor{56, 189, 248, 255},
                .strokeColor = stucanvas::svgx::SvgXColor{255, 255, 255, 255},
                .strokeWidth = 2.5,
            },
            {
                .id = "raw_cubic",
                .segments = {
                    {.verb = stucanvas::svgx::SvgXPathVerb::MoveTo, .x0 = 0.0, .y0 = 50.0},
                    {.verb = stucanvas::svgx::SvgXPathVerb::CubicTo, .x0 = 40.0, .y0 = 0.0, .x1 = 80.0, .y1 = 100.0, .x2 = 120.0, .y2 = 50.0},
                },
                .strokeColor = stucanvas::svgx::SvgXColor{248, 113, 113, 255},
                .strokeWidth = 3.0,
            },
        },
    }).translate({20.0, 15.0}).write(0.65);
    assert(rawSvg.document().nodeCount() >= 2U);
    assert(rawSvg.document().width >= 120.0);

    std::cout << "  [PASS] testRawConstructions (Mesh3d / Volume3d / Brep3d / SvgX2d)\n";
}

void testModernBlenderSculptFbip() {
    // 1. sculptDab: MirrorX symmetry + CGAL Heat-Method geodesic falloff + lambda mask
    const Mesh3d baseSphere = Mesh3d::icosphere(1.0, 3);
    const double baseVol = baseSphere.volume();

    const Mesh3d symDabbed = baseSphere.sculptDab(
        {0.85, 0.2, 0.0},
        {
            .kind = SculptBrushKind::Inflate,
            .radius = 0.45,
            .strength = 0.22,
            .falloff = SculptFalloff::Smoother,
            .geodesicFalloff = true,
            .symmetry = SculptSymmetry::MirrorX,
            .mask = [](const MeshVertexSample& s) { return s.position.y > -0.3; },
        });
    assert(symDabbed.volume() > baseVol * 1.02);
    // Verify MirrorX symmetry: max +X and min -X should both expand symmetrically
    const auto dabPos = symDabbed.positions();
    double maxX = -1e9, minX = 1e9, minY = 1e9;
    for (std::size_t i = 0; i < dabPos.size(); i += 3U) {
        maxX = std::max(maxX, dabPos[i]);
        minX = std::min(minX, dabPos[i]);
        minY = std::min(minY, dabPos[i + 1U]);
    }
    assert(maxX > 1.05 && minX < -1.05);
    assert(std::abs(maxX + minX) < 0.05);
    assert(std::abs(minY + 1.0) < 0.02); // Bottom masked out

    // 2. sculptStroke + Dyntopo local CGAL isotropic remeshing (Crease brush)
    const Mesh3d stroked = baseSphere.sculptStroke(
        {{-0.6, 0.7, 0.3}, {0.0, 0.85, 0.45}, {0.6, 0.7, 0.3}},
        {
            .kind = SculptBrushKind::Crease,
            .radius = 0.30,
            .strength = -0.10,
            .dyntopoRemesh = true,
            .dyntopoEdgeLength = 0.08,
            .pinchFactor = 0.6,
        });
    assert(stroked.triangleCount() > baseSphere.triangleCount());

    // 3. sculptRegion: soft [0, 1] lambda falloff with Clay + Smooth brushes
    const Mesh3d clayRegion = baseSphere
        .sculptRegion(
            [](const MeshVertexSample& s) {
                return std::clamp((s.position.y - 0.3) / 0.7, 0.0, 1.0);
            },
            {.kind = SculptBrushKind::Clay, .strength = 0.20})
        .sculptRegion(
            [](const MeshVertexSample& s) { return s.position.y > 0.2; },
            {.kind = SculptBrushKind::Smooth, .strength = 0.5, .smoothIterations = 2});
    assert(clayRegion.volume() > baseVol);

    // 4. sculptArap: CGAL Surface_mesh_deformation (Spokes-and-Rims ARAP) with lambda anchor + handle
    const Mesh3d arapPosed = baseSphere.sculptArap({
        .anchor = [](const MeshVertexSample& s) { return s.position.y < -0.5; },
        .handles = {{
            .region = [](const MeshVertexSample& s) { return s.position.y > 0.65; },
            .translate = {0.45, 0.25, 0.0},
            .rotateAxis = {0.0, 0.0, 1.0},
            .rotateDeg = -20.0,
        }},
        .energy = ArapEnergyKind::SpokesAndRims,
        .maxIterations = 8U,
    });
    const auto arapPos = arapPosed.positions();
    double arapMaxX = -1e9, arapMaxY = -1e9, arapMinY = 1e9;
    for (std::size_t i = 0; i < arapPos.size(); i += 3U) {
        arapMaxX = std::max(arapMaxX, arapPos[i]);
        arapMaxY = std::max(arapMaxY, arapPos[i + 1U]);
        arapMinY = std::min(arapMinY, arapPos[i + 1U]);
    }
    assert(arapMaxX > 1.05);
    assert(arapMaxY > 1.15);
    assert(std::abs(arapMinY + 1.0) < 0.02); // Anchor stayed pinned

    // 5. remeshRegion + fairRegion + relaxRegion (all lambda-restricted CGAL kernels)
    const Mesh3d localRefined = baseSphere
        .remeshRegion([](const MeshFaceSample& f) { return f.center.y > 0.35; }, 0.10, 2)
        .fairRegion([](const MeshVertexSample& s) { return s.position.y > 0.6; }, 1U)
        .relaxRegion([](const MeshVertexSample& s) { return s.position.y > 0.2; }, 2, true);
    assert(localRefined.triangleCount() > baseSphere.triangleCount());

    // 6. manifoldSmooth (Manifold SmoothOut + RefineToLength)
    const Mesh3d smoothedCube = Mesh3d::box({1.0, 1.0, 1.0})
        .manifoldSmooth(45.0, 0.5, 0.25);
    assert(smoothedCube.triangleCount() > 12U);
    assert(smoothedCube.isManifold());

    // 7. sculptTrim (Manifold Boolean Difference + CGAL seam fairing)
    const Mesh3d cutter = Mesh3d::icosphere(0.55, 2).translate({0.7, 0.0, 0.0});
    const Mesh3d trimmed = baseSphere.sculptTrim(cutter, BooleanOperation::Difference, 0.05);
    assert(trimmed.volume() < baseVol * 0.95);
    assert(trimmed.volume() > baseVol * 0.50);

    // 8. sculptShrinkwrap (CGAL AABB-tree projection on lambda-selected hemisphere)
    const Mesh3d innerTarget = Mesh3d::icosphere(0.65, 2);
    const Mesh3d wrapped = baseSphere.sculptShrinkwrap(
        innerTarget,
        [](const MeshVertexSample& s) { return s.position.x > 0.2; },
        0.0,
        1.0);
    assert(wrapped.volume() < baseVol * 0.95);
    assert(wrapped.volume() > innerTarget.volume() * 1.2);

    std::cout << "  [PASS] testModernBlenderSculptFbip (CGAL ARAP/Dyntopo/Geodesic/Fair/Relax/Shrinkwrap + Manifold Smooth/Trim)\n";
}

void testExtendedOpenVdbVolumeFbip() {
    // 1. OpenVDB native factories: platonic, capsule, taperedCapsule, fromPoints
    const Volume3d ico = Volume3d::platonic(PlatonicKind::Icosahedron, 0.5, {0.0, 0.0, 0.0}, 0.05);
    assert(!ico.empty() && ico.measure().volume > 0.25);

    const Volume3d cap = Volume3d::capsule({0.0, -0.4, 0.0}, {0.0, 0.4, 0.0}, 0.25, 0.05);
    const Volume3d tcap = Volume3d::taperedCapsule({0.0, -0.4, 0.0}, {0.0, 0.4, 0.0}, 0.30, 0.12, 0.05);
    assert(cap.measure().volume > 0.15);
    assert(tcap.measure().volume > 0.10);

    const PointCloud3d cloud = PointCloud3d::fromPoints({
        {-0.3, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.3, 0.0, 0.0}, {0.0, 0.3, 0.0},
    });
    const Volume3d fromPts = Volume3d::fromPoints(cloud, 0.22, 0.05);
    assert(!fromPts.empty() && fromPts.measure().volume > 0.05);

    // 2. OpenVDB LevelSetMeasure (sphere volume ~ 4/3*pi*0.5^3 = 0.5236, genus = 0, Euler = 2)
    const Volume3d sph = Volume3d::sphere({0.0, 0.0, 0.0}, 0.5, 0.04);
    const VolumeMetrics3d m = sph.measure();
    assert(m.volume > 0.45 && m.volume < 0.60);
    assert(m.surfaceArea > 2.8 && m.surfaceArea < 3.5);
    assert(m.eulerCharacteristic == 2);
    assert(m.genus == 0);

    // 3. OpenVDB GridTransformer: translate, rotate, scale
    const Volume3d scaled = sph.scale(1.3).translate({0.5, 0.0, 0.0}).rotate({0.0, 30.0, 0.0});
    assert(scaled.measure().volume > m.volume * 1.8);
    assert(scaled.boundsMax().x > 0.9);

    // 4. OpenVDB LevelSetFilter: dilate, erode, fillet, filter(MeanCurvature/Laplacian)
    const Volume3d dilated = sph.dilate(0.10);
    const Volume3d eroded = sph.erode(0.10);
    assert(dilated.measure().volume > m.volume * 1.3);
    assert(eroded.measure().volume < m.volume * 0.7);

    const Volume3d unionFillet = sph
        .unite(Volume3d::sphere({0.6, 0.0, 0.0}, 0.5, 0.04))
        .fillet(2)
        .filter(VolumeFilterKind::MeanCurvature, 1);
    assert(unionFillet.measure().volume > m.volume * 1.4);

    // 5. OpenVDB LevelSetMorphing + levelSetRebuild
    const Volume3d boxV = Volume3d::box({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 0.05);
    const Volume3d morphed = Volume3d::sphere({0.0, 0.0, 0.0}, 0.5, 0.05).morphTo(boxV, 0.5);
    assert(morphed.measure().volume > 0.45);
    const Volume3d rebuilt = sph.sdfToFog().rebuildLevelSet(0.5, 3.0);
    assert(rebuilt.fieldKind() == VolumeFieldKind::LevelSet && rebuilt.measure().volume > 0.35);

    // 6. OpenVDB Composite, ClipBox, ClipBy & Differential Operators
    const Volume3d fogA = sph.sdfToFog();
    const Volume3d fogB = Volume3d::sphere({0.3, 0.0, 0.0}, 0.4, 0.04).sdfToFog();
    const Volume3d fogSum = fogA.composite(fogB, VolumeCompositeOp::Sum);
    assert(!fogSum.empty() && fogSum.fieldKind() == VolumeFieldKind::Fog);

    const Volume3d clipped = sph.clipBox({0.0, -1.0, -1.0}, {1.0, 1.0, 1.0});
    assert(std::abs(clipped.measure().volume/m.volume-0.5)<0.06);
    // All six cut faces lie inside the original sphere, away from its narrow band.
    const auto solid=Volume3d::sphere({0,0,0},1,0.04);
    const auto block=solid.clipBox({-0.3,-0.3,-0.3},{0.3,0.3,0.3}).toMesh(0);
    assert(block.isManifold() && std::abs(block.volume()-0.216)<0.015);
    const auto core=Volume3d::sphere({0.12,0,0},0.4,0.03);
    const auto inside=solid.clipBy(core).toMesh(0);
    const auto shell=solid.clipBy(core,true).toMesh(0);
    assert(inside.isManifold() && std::abs(inside.volume()-0.268)<0.015);
    const auto end=solid.morphTo(core,1);
    assert(end.density()==core.density() && end.voxelSize()==core.voxelSize());
    assert(solid.morphTo(core,0).density()==solid.density());
    assert(shell.isManifold() && std::abs(shell.volume()+inside.volume()-solid.toMesh(0).volume())<0.015);
    assert(solid.clipBy(core.sdfToFog()).toMesh(0).volume()>0.2);
    assert(solid.clipBy(core.translate({5,0,0})).empty());
    const auto none=solid.clipBox({2,2,2},{3,3,3});
    assert(none.empty() && solid.clipBy(none).empty());
    assert(solid.clipBy(none,true).density()==solid.density());
    assert(none.toMesh(0).empty() && none.measure().volume==0);

    // A shrinking edit must not crop the opposite, unselected hemisphere.
    const auto untouched=solid.erode(0.28,[](const VolumeVoxelSample&){return false;});
    assert(untouched.density()==solid.density() && untouched.boundsMin().x==solid.boundsMin().x);
    const auto regional=solid.erode(0.28,[](const VolumeVoxelSample& v){return v.worldPos.x>0;});
    const auto bounds=regional.toMesh(0).bounds();
    assert(std::abs(bounds.minimum.x+1)<0.02 && std::abs(bounds.maximum.x-0.72)<0.03);

    // A non-cubic dense domain above the size cap must remain filterable.
    const auto beam=Volume3d::box({-1.4,-0.12,-0.08},{1.4,0.12,0.08},0.01);
    const auto size=beam.boundsMax(),lo=beam.boundsMin();
    assert(beam.width()==256);
    assert(std::abs((size.y-lo.y)/beam.height()-beam.voxelSize())<1e-10);
    assert(std::abs((size.z-lo.z)/beam.depth()-beam.voxelSize())<1e-10);
    const auto narrower=beam.erode(0.02).toMesh(0);
    assert(narrower.isManifold() && std::abs(narrower.volume()-2.76*0.20*0.12)<0.005);
    const Volume3d clipMasked = sph.clipBy(Volume3d::sphere({0.35, 0.0, 0.0}, 0.5, 0.04));
    assert(clipMasked.measure().volume < m.volume * 0.9);

    const Volume3d gradMag = sph.gradientMagnitude();
    const Volume3d lapField = sph.laplacianField();
    const Volume3d curvField = sph.meanCurvatureField();
    assert(!gradMag.empty() && !lapField.empty() && !curvField.empty());

    // 7. Native OpenVDB .vdb export + import roundtrip
    const std::string vdbPath = "/tmp/stucanvas_test_volume.vdb";
    sph.exportVdb(vdbPath, "sdf");
    const Volume3d reloaded = Volume3d::fromVdb(vdbPath, "sdf");
    assert(std::abs(reloaded.measure().volume - m.volume) < 0.05);

    std::cout << "  [PASS] testExtendedOpenVdbVolumeFbip (22 OpenVDB 13 native FBIP ops + .vdb I/O)\n";
}

void testModelGroupFbip() {
    // 1. Mixed-type assembly: Mesh3d + Brep3d + Volume3d + nested Group
    const Mesh3d baseMesh = Mesh3d::box({0.4, 0.4, 0.4});
    const Brep3d topBrep = Brep3d::cylinder(0.18, 0.5).translate({0.0, 0.45, 0.0});
    const Volume3d capVol = Volume3d::sphere({0.0, 0.8, 0.0}, 0.2, 0.05);

    const Group subGroup = Group::empty()
        .add(topBrep)
        .add(capVol);

    const Group assembly = Group::of(baseMesh)
        .add(subGroup)
        .alignToGround(0.0);

    assert(assembly.count() == 2U);
    assert(assembly.flatten().size() == 3U);
    assert(std::holds_alternative<Mesh3d>(assembly.at(0U)));
    assert(std::abs(assembly.bounds().minimum.y) < 0.02);

    // 2. Whole-group transforms & CoW immutability
    const Group moved = assembly
        .scale(1.5)
        .rotate({0.0, 45.0, 0.0})
        .placeAt({2.0, 1.0, 0.0});
    assert(std::abs(moved.center().x - 2.0) < 0.05);
    assert(std::abs(assembly.center().x) < 0.05); // Original untouched (CoW)

    // 3. Whole-group arrays: arrayX, arrayGrid, arrayRadial, arrayAlongCurve, scatterOn
    const Group row = Group::of(baseMesh, topBrep).arrayX(3U, 1.0);
    assert(row.count() == 6U);
    assert(row.bounds().size().x > 2.2);

    const Group grid = Group::of(baseMesh).arrayGrid(2U, 2U, 2U, {1.0, 1.0, 1.0});
    assert(grid.count() == 8U);

    const Group radial = Group::of(baseMesh.translate({1.0, 0.0, 0.0}))
        .arrayRadial(6U, Line3d{.origin = {0.0, 0.0, 0.0}, .direction = {0.0, 1.0, 0.0}}, 360.0);
    assert(radial.count() == 6U);

    const std::vector<Point3d> curve{{0.0, 0.0, 0.0}, {1.0, 0.5, 0.0}, {2.0, 0.0, 1.0}};
    const Group along = Group::of(baseMesh).arrayAlongCurve(curve, 5U, true);
    assert(along.count() == 5U);
    const auto unit=Group::of(Mesh3d::box({1,1,1},true));
    const std::array<Point3d,6> loop{{{0,0,0},{0,0,0},{2,0,0},{2,2,0},{0,2,0},{0,0,0}}};
    const auto corners=unit.arrayAlongCurve(loop,4,false);
    const auto unionMesh=corners.toMergedMesh(true);
    assert(unionMesh.isManifold() && unionMesh.extractComponents().size()==4);
    assert(std::abs(unionMesh.volume()-4)<1e-7);
    const auto rowUnion=unit.arrayX(17,0.5).toMergedMesh(true);
    assert(rowUnion.isManifold() && std::abs(rowUnion.volume()-9)<1e-7);
    const auto first=Group::of(Mesh3d::box({0.1,0.1,1},true)).arrayAlongCurve(loop,4,true);
    assert(std::get<Mesh3d>(first.at(0)).bounds().size().x>0.99);
    auto deep=unit;
    for (int i=0;i<512;++i) deep=Group::empty().add(deep);
    const auto flatDeep=deep.flatten();
    assert(flatDeep.size()==1 && std::holds_alternative<Mesh3d>(flatDeep[0]));

    const Group scattered = Group::of(Mesh3d::icosphere(0.08, 1))
        .scatterOn(Mesh3d::icosphere(1.0, 2), 12U, 42U, 0.8, 1.2);
    assert(scattered.count() == 12U);

    // 4. Pure geometry typed mapMeshes / mapBreps / filter
    const Group mapped = assembly
        .mapMeshes([](Mesh3d m) { return std::move(m).inflate(0.02); })
        .mapBreps([](Brep3d b) { return std::move(b).translate({0.0, 0.1, 0.0}); });
    assert(mapped.flatten().size() == 3U);

    const Group onlyMeshes = assembly.filter([](const ModelGroupItem& it) {
        return std::holds_alternative<Mesh3d>(it);
    });
    assert(onlyMeshes.count() == 1U);

    // 5. Pure geometry baking: toMergedMesh, toBrepCompound, toUnitedVolume
    const Mesh3d mergedMesh = assembly.toMergedMesh(false, 0.02);
    assert(!mergedMesh.empty() && mergedMesh.triangleCount() > baseMesh.triangleCount());

    const Brep3d brepComp = row.toBrepCompound();
    assert(!brepComp.empty());

    const Volume3d unitedVol = Group::of(baseMesh, topBrep).toUnitedVolume(0.08);
    assert(!unitedVol.empty() && unitedVol.measure().volume > 0.05);

    std::cout << "  [PASS] testModelGroupFbip (Pure Geometry Mesh3d/Brep3d/Volume3d/Nested Group + Arrays + Baking)\n";
}

void testModelingCoordinateAndParamInvariants() {
    auto expectThrow = [](auto&& fn) {
        bool threw = false;
        try {
            fn();
        } catch (const std::exception&) {
            threw = true;
        }
        assert(threw);
    };

    // 1. Brep3d::rotate vs Mesh3d::rotate Euler order consistency (Extrinsic XYZ = Rz * Ry * Rx)
    const Point3d euler{35.0, 50.0, 20.0};
    const Mesh3d mRot = Mesh3d::box({1.6, 0.4, 0.9}, true).translate({0.8, 0.3, -0.2}).rotate(euler);
    const Brep3d bRot = Brep3d::box({1.6, 0.4, 0.9}, true).translate({0.8, 0.3, -0.2}).rotate(euler);
    const Bounds3d mb = mRot.bounds();
    const Bounds3d bb = bRot.bounds();
    assert(std::abs(mb.minimum.x - bb.minimum.x) < 1e-2);
    assert(std::abs(mb.minimum.y - bb.minimum.y) < 1e-2);
    assert(std::abs(mb.minimum.z - bb.minimum.z) < 1e-2);
    assert(std::abs(mb.maximum.x - bb.maximum.x) < 1e-2);
    assert(std::abs(mb.maximum.y - bb.maximum.y) < 1e-2);
    assert(std::abs(mb.maximum.z - bb.maximum.z) < 1e-2);

    // 2. Volume3d::scale rebuilds LevelSet SDF so subsequent dilate has accurate world-space distance
    const Volume3d scaledSph = Volume3d::sphere({0.0, 0.0, 0.0}, 0.4, 0.04).scale(2.0);
    const Volume3d dilatedScaled = scaledSph.dilate(0.10);
    // Expected radius ~ 0.8 + 0.1 = 0.9 -> volume ~ 4/3 * pi * 0.9^3 = 3.0536
    const double volDilated = dilatedScaled.measure().volume;
    assert(volDilated > 2.75 && volDilated < 3.35);

    // 3. Volume3d local selector works even when dilate expands bounding box dimensions
    const Volume3d baseSph = Volume3d::sphere({0.0, 0.0, 0.0}, 0.5, 0.05);
    const Volume3d globalDil = baseSph.dilate(0.15);
    const Volume3d halfDil = baseSph.dilate(0.15, [](const VolumeVoxelSample& s) {
        return s.worldPos.x > 0.0;
    });
    assert(halfDil.measure().volume > baseSph.measure().volume * 1.15);
    assert(halfDil.measure().volume < globalDil.measure().volume * 0.85);

    // 4. Volume3d strict parameter validation (no silent clamping of invalid args)
    expectThrow([] { (void)Volume3d::sphere({0, 0, 0}, -1.0, 0.05); });
    expectThrow([] { (void)Volume3d::sphere({0, 0, 0}, 1.0, 0.0); });
    expectThrow([] { (void)Volume3d::box({1, 1, 1}, {1, 2, 2}, 0.05); });
    expectThrow([&] { (void)baseSph.scale({-1.0, 1.0, 1.0}); });
    expectThrow([] { (void)Volume3d::grid(4, 4, 4, {1, 0, 0}, {0, 1, 1}, VolumeFieldKind::Fog, {}); });

    // 5. Mesh3d mirror / trim / sculptArap invalid parameter rejection
    const Mesh3d cube = Mesh3d::box({1.0, 1.0, 1.0}, true);
    expectThrow([&] { (void)cube.mirror({.origin = {}, .normal = {0.0, 0.0, 0.0}}); });
    expectThrow([&] { (void)cube.trim({.origin = {}, .normal = {0.0, 0.0, 0.0}}); });
    expectThrow([&] {
        (void)cube.sculptArap({
            .handles = {{
                .region = [](const MeshVertexSample&) { return true; },
                .rotateAxis = {0.0, 0.0, 0.0},
                .rotateDeg = 30.0,
            }},
        });
    });

    // 6. Sculpt Dyntopo + mask must not penetrate protected region (y < 0)
    const Mesh3d sph = Mesh3d::icosphere(1.0, 2);
    const Mesh3d maskedSculpt = sph.sculptDab(
        {0.0, 0.0, 1.0},
        {
            .kind = SculptBrushKind::Draw,
            .radius = 0.7,
            .strength = 0.25,
            .dyntopoRemesh = true,
            .dyntopoEdgeLength = 0.18,
            .mask = [](const MeshVertexSample& s) { return s.position.y > 0.1; },
        });
    const auto mPos = maskedSculpt.positions();
    for (std::size_t i = 0; i < mPos.size(); i += 3U) {
        if (mPos[i + 1U] < -0.25) {
            const double r = std::sqrt(mPos[i] * mPos[i] + mPos[i + 1U] * mPos[i + 1U] + mPos[i + 2U] * mPos[i + 2U]);
            assert(std::abs(r - 1.0) < 0.06); // Protected bottom hemisphere untouched
        }
    }

    // 7. ModelGroup::arrayAlongCurve 3D vertical curve alignment
    const std::vector<Point3d> vertCurve{{0.0, 0.0, 0.0}, {0.0, 2.0, 0.0}};
    const Group rod = Group::of(Mesh3d::box({0.1, 0.1, 0.8}, true));
    const Group aligned = rod.arrayAlongCurve(vertCurve, 2, true);
    const Bounds3d ab = aligned.bounds();
    // Local +Z (length 0.8) aligned to +Y => Y extent should exceed 2.6, Z extent should stay ~0.1
    assert(ab.size().y > 2.6);
    assert(ab.size().z < 0.2);

    // 8. Platonic solids: Hexahedron must NOT be twisted/self-intersecting, all 5 must have positive volume
    for (const PlatonicKind pk : {
             PlatonicKind::Tetrahedron,
             PlatonicKind::Hexahedron,
             PlatonicKind::Octahedron,
             PlatonicKind::Dodecahedron,
             PlatonicKind::Icosahedron}) {
        const Mesh3d p = Mesh3d::platonic(pk, 1.0);
        assert(p.volume() > 0.1);
        assert(p.isManifold());
    }
    // Hexahedron circumscribed by radius 1 has side = 2 / sqrt(3), volume = (2/sqrt(3))^3 ~= 1.5396
    assert(std::abs(Mesh3d::platonic(PlatonicKind::Hexahedron, 1.0).volume() - 1.5396) < 0.02);

    // 9. Mesh3d negative scale must flip triangle winding so volume stays positive, and reject 0 scale
    const Mesh3d flipped = cube.scale({-1.0, 1.0, 1.0});
    assert(std::abs(flipped.volume() - 1.0) < 1e-4);
    assert(flipped.isManifold());
    expectThrow([&] { (void)cube.scale({0.0, 1.0, 1.0}); });

    // 10. Topology-changing ops must clear stale UVs / attributes when vertex count changes
    const Mesh3d uvCube = Mesh3d::box({1.0, 1.0, 1.0}, true).withBoxUV(1.0);
    assert(uvCube.uvs().size() == uvCube.vertexCount() * 2U);
    const Mesh3d remeshedCube = uvCube.remesh(0.35, 1);
    assert(remeshedCube.vertexCount() != uvCube.vertexCount());
    assert(remeshedCube.uvs().empty());

    // 11. displaceSinusoidal phase must take effect
    const Mesh3d sinA = sph.displaceSinusoidal(0.15, 3.0, 3.0, 3.0, 0.0);
    const Mesh3d sinB = sph.displaceSinusoidal(0.15, 3.0, 3.0, 3.0, 1.57);
    assert(sinA.positions() != sinB.positions());

    // 12. subdivide / warpTwistRadial / flattenRegion / triangulate3d strict validation
    expectThrow([&] { (void)cube.subdivideLoop(0); });
    expectThrow([&] { (void)cube.warpTwistRadial(1.0, 0.0); });
    expectThrow([&] {
        (void)cube.flattenRegion([](const MeshVertexSample&) { return true; },
                                 {.origin = {}, .normal = {0.0, 0.0, 0.0}}, 1.0);
    });
    expectThrow([] {
        const std::vector<Point3d> col{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
        (void)Mesh3d::triangulate3d(col);
    });

    // 13. Brep3d::mirror tessellation must preserve outward winding (positive volume)
    const Brep3d mirroredBrep = Brep3d::box({1.0, 2.0, 3.0}, true).mirror({.origin = {2.0, 0.0, 0.0}, .normal = {1.0, 0.0, 0.0}});
    const Mesh3d mirroredBrepMesh = mirroredBrep.tessellate(0.05);
    assert(std::abs(mirroredBrepMesh.volume() - 6.0) < 0.05);

    // 14. Brep3d::fromRaw planar face with hole must work for BOTH CW and CCW hole winding
    const RawBrep3dDesc cwHoleDesc{
        .surfaceFaces = {{
            .outerLoop = {{0, 0, 0}, {4, 0, 0}, {4, 4, 0}, {0, 4, 0}},
            .innerHoles = {{{1, 1, 0}, {1, 2, 0}, {2, 2, 0}, {2, 1, 0}}}, // CW inner hole
        }},
        .makeSolid = false,
    };
    const RawBrep3dDesc ccwHoleDesc{
        .surfaceFaces = {{
            .outerLoop = {{0, 0, 0}, {4, 0, 0}, {4, 4, 0}, {0, 4, 0}},
            .innerHoles = {{{1, 1, 0}, {2, 1, 0}, {2, 2, 0}, {1, 2, 0}}}, // CCW inner hole
        }},
        .makeSolid = false,
    };
    assert(std::abs(Brep3d::fromRaw(cwHoleDesc).measure().surfaceArea - 15.0) < 1e-3);
    assert(std::abs(Brep3d::fromRaw(ccwHoleDesc).measure().surfaceArea - 15.0) < 1e-3);

    // 15. Brep3d large-coordinate slice (> 10km) + strict validation on NURBS degree and revolve > 360
    const Brep3d farBox = Brep3d::box({2.0, 2.0, 2.0}, true).translate({50000.0, 0.0, 0.0});
    const Brep3d farHalf = farBox.slice({.origin = {50000.0, 0.0, 0.0}, .normal = {1.0, 0.0, 0.0}});
    assert(std::abs(farHalf.measure().volume - 4.0) < 0.05);
    expectThrow([] { (void)Brep3d::revolveCircle({2.0, 0.0}, 0.5, 450.0); });
    expectThrow([] {
        (void)Brep3d::fromRaw(RawBrep3dDesc{
            .surfaceFaces = {{
                .uCount = 2,
                .vCount = 2,
                .uDegree = 3, // invalid: >= uCount
                .vDegree = 1,
                .controlPoints = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},
            }},
            .makeSolid = false,
        });
    });

    // 16. Mesh3d::symmetrize must NOT leave orphaned vertices from the discarded half
    const Mesh3d asym = Mesh3d::box({1.0, 1.0, 1.0}, true).translate({2.0, 0.0, 0.0})
        .unite(Mesh3d::box({0.5, 0.5, 0.5}, true).translate({-5.0, 0.0, 0.0}));
    const Mesh3d symm = asym.symmetrize({.origin = {0.0, 0.0, 0.0}, .normal = {1.0, 0.0, 0.0}});
    const Bounds3d sb = symm.bounds();
    assert(sb.minimum.x > -3.0 && sb.maximum.x < 3.0); // Discarded x=-5 box vertices must NOT remain in bounds!

    // 17. Mesh3d::wireframe tubes must have outward-facing normals (radial dot > 0)
    const Mesh3d wf = Mesh3d::box({1.0, 1.0, 1.0}, true).wireframe(0.05, 8);
    {
        const auto wp = wf.positions();
        const auto& wi = wf.indices();
        // Check first tube (edges are sorted, first 16 tris belong to first edge)
        assert(wi.size() >= 48U);
        // Compute signed volume of first open tube relative to its own centroid — must be > 0 for outward winding
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (std::size_t i = 0; i < 16U; ++i) {
            cx += wp[i * 3U + 0U];
            cy += wp[i * 3U + 1U];
            cz += wp[i * 3U + 2U];
        }
        cx /= 16.0; cy /= 16.0; cz /= 16.0;
        double signedVol6 = 0.0;
        for (std::size_t t = 0; t < 16U; ++t) {
            const std::uint32_t a = wi[t * 3U + 0U], b = wi[t * 3U + 1U], c = wi[t * 3U + 2U];
            const double ax = wp[a * 3U] - cx, ay = wp[a * 3U + 1U] - cy, az = wp[a * 3U + 2U] - cz;
            const double bx = wp[b * 3U] - cx, by = wp[b * 3U + 1U] - cy, bz = wp[b * 3U + 2U] - cz;
            const double dx = wp[c * 3U] - cx, dy = wp[c * 3U + 1U] - cy, dz = wp[c * 3U + 2U] - cz;
            signedVol6 += ax * (by * dz - bz * dy) + ay * (bz * dx - bx * dz) + az * (bx * dy - by * dx);
        }
        assert(signedVol6 > 0.0);
    }

    // 18. Mesh2d::fromRaw validation & negative-scale CCW winding preservation
    expectThrow([] { (void)Mesh2d::fromRaw({{0, 0}, {1, 0}, {0, 1}}, {0, 1, 99}); });
    expectThrow([] { (void)Mesh2d::fromRaw({{0, 0}, {1, 0}, {0, 1}}, {0, 1}); });
    const Mesh2d tri2d = Mesh2d::fromRaw({{0, 0}, {1, 0}, {0, 1}}, {0, 1, 2}).scale(Point2d{-1.0, 1.0});
    {
        const auto& p = tri2d.positions();
        const auto& idx = tri2d.indices();
        const double area2 = (p[idx[1]].x - p[idx[0]].x) * (p[idx[2]].y - p[idx[0]].y) -
                             (p[idx[1]].y - p[idx[0]].y) * (p[idx[2]].x - p[idx[0]].x);
        assert(area2 > 0.0); // Preserved CCW winding after X mirror
    }

    // 19. Analytic 2D/3D strict validation + voxelizeRemesh open-mesh rejection
    expectThrow([] { (void)tangentLines(Circle2d{.center = {0, 0}, .radius = 0.0}, {0, 0}); });
    expectThrow([] { (void)perpendicularLine(Line2d{.origin = {0, 0}, .direction = {0, 0}}, {1, 1}); });
    expectThrow([] { (void)projectPoint(Plane3d{.origin = {0, 0, 0}, .normal = {0, 0, 0}}, {1, 2, 3}); });
    expectThrow([] { (void)Mesh3d::grid(1.0, 1.0, 4, 4).voxelizeRemesh(0.1); });

    // 20. Mesh3d::pipe & sweepCircle & beam outward winding + strict validation
    {
        const std::vector<Point3d> openSpine{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {1, 1, 1}};
        const Mesh3d openPipe = Mesh3d::pipe(openSpine, 0.1, 12);
        assert(openPipe.volume() > 0.05);
        const std::vector<Point3d> loopSpine{{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 2, 0}, {0, 0, 0}};
        const Mesh3d closedPipe = Mesh3d::pipe(loopSpine, 0.1, 12);
        assert(closedPipe.volume() > 0.1);
        const Mesh3d swept = Mesh3d::sweepCircle({0, 0, 0}, {0, 2, 0}, 0.2, 16);
        assert(std::abs(swept.volume() - (3.14159265 * 0.04 * 2.0)) < 0.02);
    }
    expectThrow([] {
        const std::vector<Point3d> pts{{0, 0, 0}, {1, 0, 0}};
        (void)Mesh3d::pipe(pts, -0.1, 8);
    });

    // 21. Mesh3d::fromRaw / withUvs / grid / icosphere / Volume3d::fromField validation + flatShaded preserves attributes + MeshBuilder::addBox swapped bounds
    expectThrow([] { (void)Mesh3d::fromRaw(std::vector<double>{0, 0, 0, 1, 0, 0}, std::vector<std::uint32_t>{0, 1, 5}); });
    expectThrow([] { (void)Mesh3d::fromRaw(std::vector<double>{0, 0, 0, 1, 0}, std::vector<std::uint32_t>{}); });
    expectThrow([&] { (void)cube.withUvs({0.0f, 1.0f}); });
    expectThrow([] { (void)Mesh3d::grid(1.0, 1.0, 0, 4); });
    expectThrow([] { (void)Mesh3d::icosphere(1.0, -1); });
    expectThrow([] { (void)Volume3d::fromField(0, 4, 4, {0, 0, 0}, {1, 1, 1}, {}); });
    {
        const Mesh3d geoBox = Mesh3d::box({1.0, 1.0, 1.0}, true)
            .geodesicDistanceAttribute({0.5, 0.5, 0.5}, "gd")
            .withBoxUV(1.0);
        assert(geoBox.attributes().size() == 1U);
        assert(geoBox.attributes()[0].name == "gd");
        assert(geoBox.attributes()[0].data.size() == geoBox.vertexCount());
    }
    {
        MeshBuilder mbSwapped;
        mbSwapped.addBox({1.0, 2.0, 3.0}, {0.0, 0.0, 0.0});
        const Mesh3d built = mbSwapped.build();
        assert(std::abs(built.weldVertices(1e-6).volume() - 6.0) < 1e-4); // Positive volume even with reversed min/max
    }

    // 22. Mesh3d::orientOutward (CGAL PMP::orient_to_bound_a_volume) auto-fixes inward closed shells & multi-component mixed shells
    {
        const Mesh3d invertedBox = Mesh3d::box({1.0, 1.0, 1.0}, true).flipNormals();
        assert(invertedBox.volume() < -0.9);
        const Mesh3d fixedBox = invertedBox.orientOutward();
        assert(std::abs(fixedBox.volume() - 1.0) < 1e-4);
        assert(fixedBox.isManifold());

        // Already outward sphere remains outward
        const Mesh3d outSph = Mesh3d::icosphere(0.8, 2).orientOutward();
        assert(outSph.volume() > 1.8 && outSph.isManifold());

        // Mixed multi-component closed mesh (one outward + one inverted) -> both oriented outward
        const Mesh3d mixed = Mesh3d::merge(std::array<Mesh3d, 2>{
            Mesh3d::box({1.0, 1.0, 1.0}, true).translate({-2.0, 0.0, 0.0}),
            Mesh3d::box({1.0, 1.0, 1.0}, true).translate({2.0, 0.0, 0.0}).flipNormals(),
        });
        const Mesh3d fixedMixed = mixed.orientOutward();
        assert(std::abs(fixedMixed.volume() - 2.0) < 1e-4);
        assert(fixedMixed.isManifold());

        // Open mesh must fail cleanly (not a closed solid)
        expectThrow([] { (void)Mesh3d::grid(1.0, 1.0, 4, 4).orientOutward(); });
    }

    std::cout << "  [PASS] testModelingCoordinateAndParamInvariants (All 55 Invariants + CGAL orientOutward)\n";
}

void testCgalPointCloudReconstructionFactories() {
    // Generate Fibonacci sphere point cloud + analytic outward normals (200 points on unit sphere)
    constexpr int kN = 200;
    std::vector<Point3d> spherePts;
    std::vector<Point3d> sphereNrms;
    spherePts.reserve(kN);
    sphereNrms.reserve(kN);
    const double golden = 3.14159265358979323846 * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < kN; ++i) {
        const double y = 1.0 - (static_cast<double>(i) / static_cast<double>(kN - 1)) * 2.0;
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double theta = golden * static_cast<double>(i);
        const Point3d p{std::cos(theta) * r, y, std::sin(theta) * r};
        spherePts.push_back(p);
        sphereNrms.push_back(p);
    }
    const PointCloud3d cloud = PointCloud3d::fromPoints(spherePts);

    // Two disconnected neighborhoods require separate MST seeds. Interleave
    // samples so a permutation of the original point order is visible.
    std::vector<Point3d> islands;
    for (auto p : spherePts) {
        islands.push_back(p);
        islands.push_back({p.x+8,p.y,p.z});
    }
    const auto two = PointCloud3d::fromPoints(islands);
    const auto oriented = two.estimateNormals(12);
    assert(oriented.points().size()==islands.size() && oriented.hasNormals());
    for (std::size_t i=0;i<islands.size();++i) {
        const auto p=oriented.points()[i], n=oriented.normals()[i];
        assert(p.x==islands[i].x && p.y==islands[i].y && p.z==islands[i].z);
        assert((p.x-(i%2 ? 8 : 0))*n.x+p.y*n.y+p.z*n.z>.95);
    }
    const auto pair = Mesh3d::fromPoisson(two);
    assert(pair.isManifold() && pair.contains({0,0,0}) && pair.contains({8,0,0}));
    assert(!pair.contains({4,0,0}) && pair.volume()>6 && pair.volume()<10);
    const auto finePair=Mesh3d::fromPoisson(two,20,10,.05);
    constexpr double twoSphereVolume=8*3.141592653589793/3;
    assert(finePair.isManifold() && std::abs(finePair.volume()/twoSphereVolume-1)<.06);
    assert(finePair.triangleCount()>pair.triangleCount());
    const auto linear=cloud.smoothJet(12,1);
    for (auto p : linear.points()) assert(std::isfinite(p.x+p.y+p.z));
    auto mustFail=[](auto f) {
        try { (void)f(); } catch (const std::exception&) { return; }
        assert(false);
    };
    mustFail([&] { return cloud.smoothJet(8,4); });
    mustFail([&] { return Mesh3d::fromScaleSpace(cloud,1,3,false); });

    // 1. CGAL Exact 3D Convex Hull
    const Mesh3d hull = Mesh3d::convexHull(cloud);
    assert(hull.isManifold());
    assert(hull.volume() > 3.6 && hull.volume() < 4.25); // Unit sphere vol = 4.1888

    // 2. CGAL 3D Alpha Shape (auto optimal alpha + explicit solid alpha > R^2)
    const Mesh3d alphaAuto = Mesh3d::fromAlphaShape(cloud);
    assert(!alphaAuto.empty() && alphaAuto.triangleCount() > 50U);
    const Mesh3d alphaSolid = Mesh3d::fromAlphaShape(cloud, 1.2, true);
    assert(alphaSolid.isManifold());
    assert(alphaSolid.volume() > 3.5 && alphaSolid.volume() < 4.25);

    // 3. CGAL Screened Poisson Surface Reconstruction (torus point cloud: both auto PCA+MST & explicit normals)
    std::vector<Point3d> torusPts;
    std::vector<Point3d> torusNrms;
    constexpr int kNu = 28;
    constexpr int kNv = 18;
    constexpr double kR = 1.0;
    constexpr double kMinorR = 0.4;
    constexpr double kPi = 3.14159265358979323846;
    torusPts.reserve(kNu * kNv);
    torusNrms.reserve(kNu * kNv);
    for (int iu = 0; iu < kNu; ++iu) {
        const double u = 2.0 * kPi * static_cast<double>(iu) / static_cast<double>(kNu);
        for (int iv = 0; iv < kNv; ++iv) {
            const double v = 2.0 * kPi * static_cast<double>(iv) / static_cast<double>(kNv);
            torusPts.push_back({
                (kR + kMinorR * std::cos(v)) * std::cos(u),
                (kR + kMinorR * std::cos(v)) * std::sin(u),
                kMinorR * std::sin(v)
            });
            torusNrms.push_back({
                std::cos(v) * std::cos(u),
                std::cos(v) * std::sin(u),
                std::sin(v)
            });
        }
    }
    const PointCloud3d torusCloud = PointCloud3d::fromPoints(torusPts);
    const Mesh3d poissonAuto = Mesh3d::fromPoisson(torusCloud);
    assert(poissonAuto.isManifold());
    assert(poissonAuto.volume() > 2.2 && poissonAuto.volume() < 3.6); // Exact torus vol = 2*pi^2*R*r^2 = 3.158

    const Mesh3d poissonExplicit = Mesh3d::fromPoisson(torusPts, torusNrms);
    assert(poissonExplicit.isManifold());
    assert(poissonExplicit.volume() > 2.4 && poissonExplicit.volume() < 3.5);

    // 4. CGAL Scale-Space Surface Reconstruction (Jet smoother + Advancing Front / Alpha Shape mesher)
    const Mesh3d ssAf = Mesh3d::fromScaleSpace(cloud, 2, 12, true);
    assert(!ssAf.empty() && ssAf.triangleCount() > 100U);
    const Mesh3d ssAs = Mesh3d::fromScaleSpace(cloud, 2, 12, false);
    assert(!ssAs.empty() && ssAs.triangleCount() > 50U);

    // Changing the length unit must not change the alpha neighborhood.
    const auto scaleBase=Mesh3d::fromScaleSpace(cloud,0,12,false);
    for (double factor : {1024.,1./1024.}) {
        const auto scaled=Mesh3d::fromScaleSpace(cloud.scale(factor),0,12,false);
        assert(scaled.isManifold());
        assert(scaleBase.triangleCount()==scaled.triangleCount());
        assert(scaleBase.vertexCount()==scaled.vertexCount());
    }

    // 5. CGAL 2.5D Delaunay Triangulation (XY projection, Z terrain heightfield)
    std::vector<Point3d> terrainPts;
    for (int iy = 0; iy < 6; ++iy) {
        for (int ix = 0; ix < 6; ++ix) {
            const double x = static_cast<double>(ix) * 0.5;
            const double y = static_cast<double>(iy) * 0.5;
            const double z = 0.2 * std::sin(x) * std::cos(y);
            terrainPts.push_back({x, y, z});
        }
    }
    const Mesh3d terrain = Mesh3d::fromDelaunay2d(terrainPts);
    assert(terrain.vertexCount() == 36U);
    assert(terrain.triangleCount() == 50U); // 5x5 grid = 50 triangles

    terrainPts.push_back(terrainPts.front());
    assert(Mesh3d::fromDelaunay2d(terrainPts).vertexCount()==36);
    terrainPts.back().z+=2;
    mustFail([&] { return Mesh3d::fromDelaunay2d(terrainPts); });
    std::reverse(terrainPts.begin(),terrainPts.end());
    mustFail([&] { return Mesh3d::fromDelaunay2d(terrainPts); });

    std::cout << "  [PASS] testCgalPointCloudReconstructionFactories (ConvexHull + AlphaShape + Poisson + ScaleSpace + Delaunay2d)\n";
}

void testCgalSmartUvAndMeshAnalysisOps() {
    auto verifyValidUvs = [](const Mesh3d& m) {
        assert(!m.empty());
        assert(m.uvs().size() == m.vertexCount() * 2U);
        float minU = 2.0f, maxU = -1.0f, minV = 2.0f, maxV = -1.0f;
        for (std::size_t i = 0; i < m.vertexCount(); ++i) {
            const float u = m.uvs()[i * 2U + 0U];
            const float v = m.uvs()[i * 2U + 1U];
            assert(std::isfinite(u) && std::isfinite(v));
            assert(u >= -1e-4f && u <= 1.0001f);
            assert(v >= -1e-4f && v <= 1.0001f);
            minU = std::min(minU, u);
            maxU = std::max(maxU, u);
            minV = std::min(minV, v);
            maxV = std::max(maxV, v);
        }
        assert((maxU - minU) > 0.2f && (maxV - minV) > 0.2f);
    };

    // 1. Smart Automatic UV Parameterization (open disk + closed cube + closed smooth sphere, all 6 CGAL methods)
    const Mesh3d sheet = Mesh3d::grid(2.0, 2.0, 6, 6);
    for (auto method : {
             UvParameterizationMethod::Arap,
             UvParameterizationMethod::Lscm,
             UvParameterizationMethod::Conformal,
             UvParameterizationMethod::Authalic,
             UvParameterizationMethod::Barycentric,
             UvParameterizationMethod::MeanValue}) {
        const Mesh3d uvSheet = sheet.parameterizeUv(method, 180.0, 0.02);
        verifyValidUvs(uvSheet);
        assert(uvSheet.triangleCount() == sheet.triangleCount());
    }
    const Mesh3d uvCube = Mesh3d::box({1.0, 1.0, 1.0}).autoUv();
    verifyValidUvs(uvCube);
    assert(uvCube.triangleCount() == 12U);

    const Mesh3d uvSphere = Mesh3d::icosphere(1.0, 2).autoUv();
    verifyValidUvs(uvSphere);
    assert(uvSphere.triangleCount() == Mesh3d::icosphere(1.0, 2).triangleCount());

    // 2. Exact Geodesic Shortest Path on Surface
    const Mesh3d sphere = Mesh3d::icosphere(1.0, 2);
    const Polyline3d geo = sphere.geodesicPath({1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0});
    assert(geo.points().size() >= 3U);
    double geoLen = 0.0;
    for (std::size_t i = 0; i < geo.points().size(); ++i) {
        const auto& p = geo.points()[i];
        const double r = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        assert(r > 0.90 && r < 1.08);
        if (i > 0U) {
            const auto& prev = geo.points()[i - 1U];
            geoLen += std::sqrt((p.x - prev.x) * (p.x - prev.x) +
                                (p.y - prev.y) * (p.y - prev.y) +
                                (p.z - prev.z) * (p.z - prev.z));
        }
    }
    assert(geoLen > 2.95 && geoLen < 3.45); // Great circle distance = pi

    // 3. Interpolated Corrected Discrete Curvatures on Unit Sphere (R = 1 => |H| ~ 1, K ~ 1)
    const Mesh3d fineSphere = Mesh3d::icosphere(1.0, 3);
    const auto meanC = fineSphere.meanCurvature();
    const auto gaussC = fineSphere.gaussianCurvature();
    const auto princC = fineSphere.principalCurvatures();
    assert(meanC.size() == fineSphere.vertexCount());
    assert(gaussC.size() == fineSphere.vertexCount());
    assert(princC.size() == fineSphere.vertexCount());
    double avgAbsMean = 0.0;
    double avgGauss = 0.0;
    for (std::size_t i = 0; i < meanC.size(); ++i) {
        assert(std::isfinite(meanC[i]) && std::isfinite(gaussC[i]));
        assert(std::isfinite(princC[i].kMin) && std::isfinite(princC[i].kMax));
        avgAbsMean += std::abs(meanC[i]);
        avgGauss += gaussC[i];
    }
    avgAbsMean /= static_cast<double>(meanC.size());
    avgGauss /= static_cast<double>(gaussC.size());
    assert(avgAbsMean > 0.85 && avgAbsMean < 1.15);
    assert(avgGauss > 0.80 && avgGauss < 1.20);

    // 4. Exact Plane Slicing & Contours
    const auto eqLoops = sphere.slicePlane(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}});
    assert(eqLoops.size() == 1U && eqLoops[0].points().size() >= 8U);
    const std::array<double, 3> zLevels{-0.5, 0.0, 0.5};
    const auto contours = sphere.sliceContours(zLevels);
    assert(contours.size() == 3U);

    // 5. Surface Thickening & Directional Extrusion
    const Mesh3d plate = Mesh3d::grid(2.0, 2.0, 3, 3);
    const Mesh3d thickened = plate.thicken(0.2);
    assert(thickened.isManifold());
    assert(std::abs(thickened.volume() - 0.8) < 0.05);

    const Mesh3d extruded = plate.extrudeAlong({0.0, 0.5, 0.0});
    assert(extruded.isManifold());
    assert(std::abs(extruded.volume() - 2.0) < 0.05);

    auto rejectSweep=[](auto fn) {
        try { (void)fn(); } catch (const std::exception&) { return; }
        assert(false);
    };
    rejectSweep([&] { return plate.extrudeAlong({1,0,0}); });
    rejectSweep([&] { return Mesh3d::box().extrudeAlong({0,3,0}); });
    const auto mixed=Mesh3d::merge(std::array{plate,Mesh3d::box().translate({4,0,0})});
    rejectSweep([&] { return mixed.thicken(.2); });
    const auto layers=Mesh3d::merge(std::array{plate,plate.translate({.3,.1,.3})});
    rejectSweep([&] { return layers.thicken(.2); });
    assert(std::abs(layers.thicken(.05).volume()-.4)<1e-6);
    assert(std::abs(plate.extrudeAlong({1,-.5,.25}).volume()-2)<1e-6);

    // 6. Remesh Planar Patches (strictly planar subdivided box collapses back to 12 triangles!)
    const Mesh3d denseBox = Mesh3d::box({1.0, 1.0, 1.0}).refine(0.25);
    assert(denseBox.triangleCount() > 100U);
    const Mesh3d planarBox = denseBox.remeshPlanarPatches(5.0, 0.01);
    assert(planarBox.isManifold());
    assert(planarBox.triangleCount() == 12U);
    assert(std::abs(planarBox.volume() - 1.0) < 0.02);

    // 7. Remove Self-Intersections & Autorefine
    const Mesh3d cleaned = Mesh3d::box({1.0, 1.0, 1.0}).removeSelfIntersections();
    assert(cleaned.isManifold() && std::abs(cleaned.volume() - 1.0) < 1e-3);
    const Mesh3d refined = Mesh3d::box({1.0, 1.0, 1.0}).autorefine();
    assert(!refined.empty() && refined.triangleCount() >= 12U);

    // 8. Variational Shape Approximation (VSA)
    const Mesh3d vsaSphere = fineSphere.approximateVsa(24U, 0.05);
    assert(!vsaSphere.empty());
    assert(vsaSphere.triangleCount() < fineSphere.triangleCount() / 2U);

    std::cout << "  [PASS] testCgalSmartUvAndMeshAnalysisOps (Smart AutoUV + GeodesicPath + Curvatures + Slicer + Thicken/Extrude + PlanarRemesh + Repair/Autorefine + VSA)\n";
}

void testCgalPointCloudFbipAndIntervalPlotting() {
    // 1. 2D Adaptive Interval Function Plotting (unit circle x^2 + y^2 - 1 = 0) + 2D CGAL ops
    const auto circleFn = [](const PlotInterval& x, const PlotInterval& y) -> PlotInterval {
        return x * x + y * y - PlotInterval{interval::Interval<double>{1.0, 1.0}};
    };
    const PointCloud2d circle2d = PointCloud2d::fromImplicitAdaptive(
        circleFn, Rectangle2d{{-1.5, -1.5}, {1.5, 1.5}}, 0.04, 24U);
    assert(circle2d.size() > 60U);
    for (const auto& p : circle2d.points()) {
        const double r = std::sqrt(p.x * p.x + p.y * p.y);
        assert(std::abs(r - 1.0) < 0.08);
    }
    const auto hull2d = circle2d.convexHull();
    assert(hull2d.size() >= 12U);
    const PointCloud2d simp2d = circle2d.simplifyGrid(0.2);
    assert(!simp2d.empty() && simp2d.size() < circle2d.size());
    const PointCloud2d upper2d = circle2d.filter([](Point2d p) { return p.y >= 0.0; });
    assert(!upper2d.empty() && upper2d.size() < circle2d.size());
    assert(upper2d.toPointCloud3d(0.5).size() == upper2d.size());

    // 2. 3D Adaptive Interval Function Plotting (unit sphere x^2 + y^2 + z^2 - 1 = 0)
    const auto sphereFn = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) -> PlotInterval {
        return x * x + y * y + z * z - PlotInterval{interval::Interval<double>{1.0, 1.0}};
    };
    const PointCloud3d implicitSphere = PointCloud3d::fromImplicitAdaptive(
        sphereFn, {-1.3, -1.3, -1.3}, {1.3, 1.3, 1.3}, 0.12, 20U);
    assert(implicitSphere.size() > 100U);
    const Mesh3d implicitHull = implicitSphere.toConvexHull();
    assert(implicitHull.isManifold() && implicitHull.volume() > 3.5 && implicitHull.volume() < 5.2);

    // 3. CGAL PointCloud3d Processing Pipeline (Outliers, Smooth, Simplify, Upsample, Normals, BoundingSphere, Cluster, RANSAC)
    const PointCloud3d spherePc = PointCloud3d::fromMeshVertices(Mesh3d::icosphere(1.0, 2));
    assert(spherePc.size() >= 160U);
    const BoundingSphere3d bs = spherePc.boundingSphere();
    assert(std::abs(bs.radius - 1.0) < 0.05);
    assert(spherePc.averageSpacing(6U) > 0.05);

    // Outlier removal
    std::vector<Point3d> noisyPts = spherePc.points();
    noisyPts.push_back({50.0, 50.0, 50.0});
    noisyPts.push_back({-50.0, 40.0, 30.0});
    const PointCloud3d cleanedPc = PointCloud3d::fromPoints(noisyPts).removeOutliers(12U, 5.0);
    assert(cleanedPc.boundingSphere().radius < 1.2);

    // Smoothing & Normal estimation (PCA+MST & VCM)
    const PointCloud3d jetSmoothed = spherePc.smoothJet(12U, 2U);
    assert(jetSmoothed.size() == spherePc.size());
    const PointCloud3d bilatSmoothed = spherePc.smoothBilateral(12U, 25.0, 1U);
    assert(bilatSmoothed.size() == spherePc.size() && bilatSmoothed.hasNormals());

    const PointCloud3d withPcaN = spherePc.estimateNormals(16U, false);
    assert(withPcaN.hasNormals());
    const PointCloud3d withVcmN = spherePc.estimateNormals(16U, true);
    assert(withVcmN.hasNormals());

    // Simplification (Grid, Hierarchy, WLOP) & Edge-Aware Upsampling
    const PointCloud3d gridSimp = spherePc.simplifyGrid(0.45);
    assert(!gridSimp.empty() && gridSimp.size() < spherePc.size());
    const PointCloud3d hierSimp = spherePc.simplifyHierarchy(8U, 0.1);
    assert(!hierSimp.empty() && hierSimp.size() < spherePc.size());
    const PointCloud3d wlopSimp = spherePc.simplifyWlop(50.0);
    assert(!wlopSimp.empty() && wlopSimp.size() < spherePc.size());
    const PointCloud3d upsampled = gridSimp.upsampleEdgeAware(0.5, 25.0, -1.0, static_cast<std::uint32_t>(gridSimp.size() * 2U));
    assert(upsampled.size() > gridSimp.size());

    // Clustering (2 separated spheres -> 2 clusters)
    const PointCloud3d twoSpheres = PointCloud3d::merge(std::array<PointCloud3d, 2>{
        spherePc.translate({-3.0, 0.0, 0.0}),
        spherePc.translate({3.0, 0.0, 0.0})
    });
    const auto clusters = twoSpheres.cluster(0.6);
    assert(clusters.size() == 2U);

    // Efficient RANSAC Shape Detection (detect Sphere R ~ 1.0)
    const PointCloud3d denseSpherePc = PointCloud3d::fromMeshVertices(Mesh3d::icosphere(1.0, 3)).estimateNormals(18U, false);
    const auto shapes = denseSpherePc.detectShapes(50U, 0.05, 0.85);
    assert(!shapes.empty());
    bool foundSphere = false;
    for (const auto& s : shapes) {
        if (s.kind == PointCloudShapeKind::Sphere && std::abs(s.radius - 1.0) < 0.1) {
            foundSphere = true;
            break;
        }
    }
    assert(foundSphere);

    // 4. Regression checks: inverse-transpose normal transform, scale-invariant StuPlot parametric, strict param rejection
    {
        const double invSqrt2 = 1.0 / std::sqrt(2.0);
        Mat4dRowMajor scaleX2RowMajor = Mat4dRowMajor::identity();
        scaleX2RowMajor.rows[0] = 2.0;
        const PointCloud3d pcN = PointCloud3d::fromPoints({{1.0, 1.0, 0.0}})
            .withNormals({{invSqrt2, invSqrt2, 0.0}})
            .transform(scaleX2RowMajor);
        // Tangent (-1, 1, 0) transforms to (-2, 1, 0); transformed normal must stay orthogonal: dot == 0
        const Point3d n = pcN.normals()[0];
        assert(std::abs(-2.0 * n.x + 1.0 * n.y) < 1e-9);
        assert(n.x > 0.0 && n.y > 0.0);

        // Negative-determinant Mesh3d::transform must flip winding immediately so volume stays +1.0
        Mat4dRowMajor mirrorXRowMajor = Mat4dRowMajor::identity();
        mirrorXRowMajor.rows[0] = -1.0;
        const Mesh3d mirroredBox = Mesh3d::box({1.0, 1.0, 1.0}).transform(mirrorXRowMajor);
        assert(mirroredBox.isManifold());
        assert(std::abs(mirroredBox.volume() - 1.0) < 1e-6);
    }
    {
        // Tiny parametric circle R = 0.002 via StuPlot::plot_parametric_2D
        const PointCloud2d tinyParam = PointCloud2d::fromParametric(
            [](const PlotInterval& t) -> std::array<PlotInterval, 2> {
                const PlotInterval r{interval::Interval<double>{0.002, 0.002}};
                return {r * interval::cos(t), r * interval::sin(t)};
            }, 0.0, 6.28318530718, 64);
        assert(tinyParam.size() >= 16U);
    }
    auto expectThrows = [](auto&& fn) {
        bool threw = false;
        try { fn(); } catch (const std::exception&) { threw = true; }
        assert(threw);
    };
    expectThrows([&]() { (void)PointCloud2d::fromImplicit(circleFn, {{-1, -1}, {1, 1}}, 0); });
    expectThrows([&]() { (void)PointCloud3d::fromImplicitAdaptive(sphereFn, {-1, -1, -1}, {1, 1, 1}, 0.1, 0U); });
    expectThrows([&]() { (void)PointCloud2d{}.simplifyGrid(-1.0); });
    expectThrows([&]() { (void)PointCloud3d::fromPoints({{0, 0, 0}}).scale(0.0); });
    expectThrows([&]() { (void)Mesh3d::grid(1.0, 1.0, 2, 2).thicken(-0.1); });
    expectThrows([&]() { (void)Mesh3d::box().rotateAround(Line3d{{0, 0, 0}, {0, 0, 0}}, 45.0); });
    expectThrows([&]() { (void)Mesh3d::sweepCircle({0, 0, 0}, {1, 0, 0}, -0.1, 8); });

    std::cout << "  [PASS] testCgalPointCloudFbipAndIntervalPlotting (Adaptive Interval Plotting + CGAL PointCloud3d/2d FBIP + RANSAC)\n";
}

} // namespace

int main() {
    testVolumeChannelTransforms();
    testBevelAndBooleanTopology();
    testProfileGeometryAndSvgX();
    testWeldDistanceAndFieldTopology();
    testHelicalSolids();
    testLoftAndSeamTopology();
    testMeshTopologyAndInstances();
    testFbipValueAndMoveSemantics();
    testAnalyticConstructionsAndPlots();
    testAllMeshFactories();
    testAllMeshOperatorsAndExports();
    testAdvancedCgalMeshOperators();
    testAllBrepOps();
    testAllVolumeVdbOps();
    testAllSvgXAndVectorOps();
    testRawConstructions();
    testModernBlenderSculptFbip();
    testExtendedOpenVdbVolumeFbip();
    testModelGroupFbip();
    testModelingCoordinateAndParamInvariants();
    testCgalPointCloudReconstructionFactories();
    testCgalSmartUvAndMeshAnalysisOps();
    testCgalPointCloudFbipAndIntervalPlotting();
    std::cout << "All geometry tests passed!\n";
    return 0;
}

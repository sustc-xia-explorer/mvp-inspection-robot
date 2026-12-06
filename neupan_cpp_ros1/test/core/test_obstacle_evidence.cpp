#include <gtest/gtest.h>
#include "neupan/obstacle_evidence.hpp"
#include "../../src/spatial_support.hpp"

using namespace neupan;
namespace {
ObstacleEvidence filter() {ObstacleEvidence f;f.configure(.495,.36,.3,.18);return f;}
Mat2X point(double x,double y=0.) {Mat2X p(2,1);p.col(0)=Vec2(x,y);return p;}

TEST(ObstacleEvidence, JumpingIsolatedPointDoesNotBlockPlanning) {
  auto f=filter();
  for (int i=0;i<12;++i) {
    EXPECT_EQ(f.update(point(1.5,.2*(i%3)),Vec3::Zero(),1.+i*.1).cols(),0);
    EXPECT_EQ(f.stats().pending,1u);
  }
}
TEST(ObstacleEvidence, ThinStableSingleBeamIsConfirmedInTwoOfThreeFrames) {
  auto f=filter();
  EXPECT_EQ(f.update(point(1.2),Vec3::Zero(),1.).cols(),0);
  EXPECT_EQ(f.update(Mat2X(2,0),Vec3::Zero(),1.1).cols(),0);
  EXPECT_EQ(f.update(point(1.21),Vec3::Zero(),1.2).cols(),1);
  EXPECT_EQ(f.stats().temporal,1u);
  // No ghost output after the object disappears or leaves the field of view.
  EXPECT_EQ(f.update(Mat2X(2,0),Vec3::Zero(),1.3).cols(),0);
}
TEST(ObstacleEvidence, ImmediateCloseProtectionIncludesSingleNewReturn) {
  auto f=filter();
  EXPECT_GT(f.protectedGap(),.3);
  EXPECT_EQ(f.update(point(.55),Vec3::Zero(),1.).cols(),1);
  EXPECT_EQ(f.stats().protected_close,1u);
}
TEST(ObstacleEvidence, WorldCoordinatesConfirmDespiteVehicleTranslationAndYaw) {
  auto f=filter();
  EXPECT_EQ(f.update(point(1.5,.5),Vec3::Zero(),1.).cols(),0);
  EXPECT_EQ(f.update(point(1.5,.5),Vec3(.02,.01,.04),1.1).cols(),1);
  EXPECT_EQ(f.stats().temporal,1u);
}
TEST(ObstacleEvidence, DuplicateStampAndDuplicateReturnsDoNotConfirmNoise) {
  auto f=filter();Mat2X p=point(1.5).replicate(1,5);
  EXPECT_EQ(f.update(p,Vec3::Zero(),1.).cols(),0);
  EXPECT_EQ(f.update(p,Vec3::Zero(),1.).cols(),0);
  EXPECT_EQ(f.update(point(1.5),Vec3::Zero(),2.).cols(),0);
  EXPECT_EQ(f.update(point(1.5),Vec3::Zero(),.5).cols(),0);
}
TEST(ObstacleEvidence, SpatialSupportBeforeProjectionPreservesThinPoleImmediately) {
  std::vector<std::array<float,4>> pole{{1.5f,0.f,.1f,1.f},{1.5f,0.f,.12f,1.f},{1.5f,0.f,.14f,1.f}};
  const auto support=neupan_perception::spatialSupport(pole);
  ASSERT_EQ(support.size(),3u);EXPECT_TRUE(support[0]);EXPECT_TRUE(support[1]);
  auto f=filter();
  EXPECT_EQ(f.update(point(1.5),Vec3::Zero(),1.,{support[1]}).cols(),1);
  EXPECT_EQ(f.stats().spatial,1u);
}
TEST(ObstacleEvidence, DenseScanSurfaceIsImmediateAndFarWallDoesNotSupportNearNoise) {
  auto f=filter();Mat2X p(2,4);p<<2.,2.,2.,1., 0.,.02,.04,0.;
  EXPECT_EQ(f.update(p,Vec3::Zero(),1.).cols(),3);
  EXPECT_EQ(f.stats().spatial,3u);EXPECT_EQ(f.stats().pending,1u);
}
}  // namespace

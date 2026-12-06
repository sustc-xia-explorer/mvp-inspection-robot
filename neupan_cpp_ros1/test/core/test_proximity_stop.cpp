#include <gtest/gtest.h>
#include <limits>
#include "neupan/proximity_stop.hpp"
#include "../../src/livox_noise_quality.hpp"

using neupan::ProximityStop;
TEST(ProximityStop, InstantHoldAndThreeDistinctClearFrames) {
  ProximityStop gate;
  EXPECT_TRUE(gate.update(true,.25,.3,.04,1.,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,true)); // no extra sensor evidence
  EXPECT_EQ(gate.clearFrames(),1);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.2,true));
  EXPECT_FALSE(gate.update(false,.5,.3,.04,1.3,true));
}
TEST(ProximityStop, IntermittentNoiseHoldsImmediatelyAndDoesNotPermanentlyLatch) {
  ProximityStop gate;
  for (int event=0;event<10;++event) {
    const double t=1.+event;
    EXPECT_TRUE(gate.update(true,.22,.3,.04,t,true));
    EXPECT_TRUE(gate.update(false,.5,.3,.04,t+.1,true));
    EXPECT_TRUE(gate.update(false,.5,.3,.04,t+.2,true));
    EXPECT_FALSE(gate.update(false,.5,.3,.04,t+.3,true));
  }
}
TEST(ProximityStop, ActualPersistentObstacleNeverReleases) {
  ProximityStop gate;
  for (int i=0;i<100;++i) EXPECT_TRUE(gate.update(true,.22,.3,.04,i*.1,true));
}
TEST(ProximityStop, HysteresisAndFaultAndClockResetCannotCountAsClear) {
  ProximityStop gate;gate.hold();
  EXPECT_TRUE(gate.update(false,.31,.3,.04,1.,true));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.1,false));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,1.2,true));
  EXPECT_TRUE(gate.update(false,.5,.3,.04,2.,true));EXPECT_EQ(gate.clearFrames(),1);
  EXPECT_TRUE(gate.update(false,.5,.3,.04,.5,true));EXPECT_EQ(gate.clearFrames(),0);
  EXPECT_TRUE(gate.update(false,std::numeric_limits<double>::quiet_NaN(),.3,.04,.6,true));
}
TEST(LivoxQuality, AllConfidenceFieldsAreCheckedWithoutErasingMediumReturns) {
  using neupan_perception::unreliableLivoxReturn;
  EXPECT_FALSE(unreliableLivoxReturn(0));
  for (unsigned int shift:{0u,2u,4u}) {
    EXPECT_FALSE(unreliableLivoxReturn(1u<<shift));
    EXPECT_TRUE(unreliableLivoxReturn(2u<<shift));
    EXPECT_TRUE(unreliableLivoxReturn(3u<<shift));
  }
  EXPECT_FALSE(unreliableLivoxReturn(0x80));EXPECT_FALSE(unreliableLivoxReturn(0xc0));
}

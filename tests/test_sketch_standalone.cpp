// Behaviour of the build without Home Assistant (USE_HOME_ASSISTANT false).
#include <EEPROM.h>

#include "sketch_harness.h"

namespace {

class StandaloneSketch : public ::testing::Test {
 protected:
  void SetUp() override {
    EEPROM.erase();
    setFlow(0);
    powerOn();
  }
};

TEST_F(StandaloneSketch, WatchdogClosesTheValveOnSustainedFlow) {
  setFlow(20);
  runFor(20 * 60);
  EXPECT_TRUE(valveIsClosed());
}

TEST_F(StandaloneSketch, ResetReopensAValveClosedByTheWatchdog) {
  setFlow(20);
  runFor(20 * 60);
  ASSERT_TRUE(valveIsClosed());
  setFlow(0);
  powerOn();
  runFor(5);
  EXPECT_FALSE(valveIsClosed());
}

TEST_F(StandaloneSketch, IgnoresAClosedStateLeftByAHomeAssistantBuild) {
  EEPROM.cell[0] = 0x01;
  powerOn();
  runFor(5);
  EXPECT_FALSE(valveIsClosed());
}

TEST_F(StandaloneSketch, LcdShowsThatHomeAssistantIsDisabled) {
  std::string seen;
  for (int i = 0; i < 40; i++) {
    runFor(1);
    seen += LiquidCrystal::row[0] + "|";
  }
  EXPECT_NE(seen.find("HA desativado"), std::string::npos) << seen;
}

}  // namespace

// Behaviour of the build with broker credentials (secrets.h). The values come from CMakeLists.txt.
#include "sketch_harness.h"

namespace {

TEST(SketchWithCredentials, LogsInToTheBroker) {
  powerOn();
  EXPECT_EQ(sim::broker.user, MQTT_USERNAME);
  EXPECT_EQ(sim::broker.password, MQTT_PASSWORD);
  EXPECT_FALSE(sim::broker.password.empty());
}

}  // namespace

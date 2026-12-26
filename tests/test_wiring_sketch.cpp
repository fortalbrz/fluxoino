// Behaviour of the interactive wiring test sketch (fluxoino_wiring_test.ino).
#include "sketch_harness.h"

namespace {

void start(const char* typed) {
  sim::board = sim::Board();
  Serial.output.clear();
  Serial.input = typed;
  setup();
}

TEST(WiringSketch, ValvePinIsDrivenAsAnOutput) {
  start("3");
  loop();
  EXPECT_EQ(sim::board.pinModes[kValvePin], OUTPUT);
}

TEST(WiringSketch, ValveMessagesMatchANormallyOpenValve) {
  start("3");
  loop();  // energises the coil first: that closes a normally open valve
  EXPECT_LT(Serial.output.find("closing valve"), Serial.output.find("opening valve"));
}

TEST(WiringSketch, FlowTestLeavesInterruptsEnabled) {
  start("4");
  setFlow(10);
  loop();
  EXPECT_TRUE(sim::board.interruptsEnabled);
  const std::string label = "water flow: ";
  const size_t at = Serial.output.find(label);
  ASSERT_NE(at, std::string::npos) << Serial.output;
  EXPECT_NEAR(std::stod(Serial.output.substr(at + label.size())), 10, 0.3);
}

TEST(WiringSketch, LineEndingAfterTheOptionIsNotTakenAsAnAnswer) {
  start("3\r\n");
  Serial.typedLater = "2";
  for (int i = 0; i < 12; i++) loop();  // the valve test runs for 10 s, then the menu comes back
  EXPECT_NE(Serial.output.find("Testing LCD"), std::string::npos) << Serial.output;
  EXPECT_EQ(Serial.output.find("illegal input"), std::string::npos) << Serial.output;
}

TEST(WiringSketch, InvalidOptionAsksAgain) {
  start("9\n2\n");
  EXPECT_NE(Serial.output.find("illegal input"), std::string::npos);
  EXPECT_NE(Serial.output.find("Testing LCD"), std::string::npos);
}

}  // namespace

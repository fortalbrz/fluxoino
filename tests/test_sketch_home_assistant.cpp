// Behaviour of the default build (Home Assistant + LCD + valve + watchdog).
#include "sketch_harness.h"

namespace {

template <typename T>
T& entity(const char* id) {
  for (auto* candidate : HABaseDeviceType::all)
    if (std::string(candidate->id) == id) return dynamic_cast<T&>(*candidate);
  throw std::runtime_error(std::string("no entity ") + id);
}

HASensor& flowSensor() { return entity<HASensor>("flow_sensor"); }
HASensor& leakSensor() { return entity<HASensor>("leakage_prob_sensor"); }
HASwitch& valveSwitch() { return entity<HASwitch>("flow_switch"); }
HAButton& resetButton() { return entity<HAButton>("flow_reset"); }

class HomeAssistantSketch : public ::testing::Test {
 protected:
  void SetUp() override {
    EEPROM.erase();
    setFlow(0);
    sim::broker = sim::Broker();
    boot();
  }
  void boot() {
    sim::broker.connected = false;
    valveSwitch().setCurrentState(false);  // library default after a restart
    valveSwitch().published = -1;
    for (auto* e : HABaseDeviceType::all) e->availabilityHistory.clear();
    powerOn();
    resetButton().press();
  }
};

// --- concurrency -----------------------------------------------------------------------------------

TEST_F(HomeAssistantSketch, NetworkStackNeverRunsWithInterruptsDisabled) {
  runFor(5);
  EXPECT_FALSE(sim::broker.interruptsWereDisabledInLoop);
}

TEST_F(HomeAssistantSketch, ClockDoesNotStandStillDuringTheLoop) {
  runFor(3);
  sim::broker.blockMs = 5000;
  runFor(8);
  EXPECT_EQ(sim::board.realMicros, sim::board.countedMicros);
}

TEST_F(HomeAssistantSketch, PulsesArrivingWhileTheNetworkBlocksAreStillMeasured) {
  setFlow(20);
  runFor(5);
  sim::broker.blockMs = 5000;  // broker unreachable: the library waits for its connect timeout
  runFor(5.5);                 // the sample taken right after the blocking call
  EXPECT_NEAR(flowSensor().published, 20, 0.5);
}

TEST_F(HomeAssistantSketch, LongSampleDoesNotInflateTheFlow) {
  setFlow(10);
  runFor(3);
  for (int i = 0; i < 20; i++) {
    sim::broker.blockMs = 2500;
    runFor(2.6);
    EXPECT_NEAR(flowSensor().published, 10, 0.5);
  }
}

TEST_F(HomeAssistantSketch, ValveCommandsAreServedWithoutWaitingForTheSample) {
  runFor(3);
  const uint64_t before = sim::board.realMicros;
  loop();
  EXPECT_LT(sim::board.realMicros - before, 100000u);
}

// --- Home Assistant state --------------------------------------------------------------------------

TEST_F(HomeAssistantSketch, EntitiesDoNotFlapBetweenOnlineAndOffline) {
  runFor(10);
  for (auto* e : HABaseDeviceType::all) EXPECT_EQ(e->availabilityHistory.find("10"), std::string::npos) << e->id;
}

TEST_F(HomeAssistantSketch, FlowIsReportedInLitersPerMinute) {
  setFlow(12);
  runFor(10);
  EXPECT_NEAR(flowSensor().published, 12, 0.3);
  EXPECT_EQ(flowSensor().unit, "L/min");
  EXPECT_EQ(flowSensor().deviceClass, "volume_flow_rate");  // "water" does not accept L/min
}

TEST_F(HomeAssistantSketch, LeakageSensorIsAPercentage) {
  setFlow(4.5);  // settles at half of the 9 L/min trip level
  runFor(3600);
  EXPECT_NEAR(leakSensor().published, 50, 1);
  EXPECT_EQ(leakSensor().unit, "%");
}

TEST_F(HomeAssistantSketch, SwitchClosesAndOpensTheValve) {
  runFor(2);
  valveSwitch().command(true);
  EXPECT_TRUE(valveIsClosed());
  EXPECT_EQ(valveSwitch().published, 1);
  valveSwitch().command(false);
  EXPECT_FALSE(valveIsClosed());
  EXPECT_EQ(valveSwitch().published, 0);
}

TEST_F(HomeAssistantSketch, RestoredValveStateIsReportedAfterAPowerCut) {
  runFor(2);
  valveSwitch().command(true);
  boot();
  runFor(2);
  EXPECT_TRUE(valveIsClosed());
  EXPECT_EQ(valveSwitch().published, 1);
}

TEST_F(HomeAssistantSketch, UnchangedValuesAreNotRepublished) {
  runFor(5);
  const int messages = flowSensor().messages;
  runFor(30);
  EXPECT_EQ(flowSensor().messages, messages);
}

TEST_F(HomeAssistantSketch, SensorValuesAreRepublishedAfterAReconnection) {
  runFor(5);
  sim::broker.reachable = false;
  runFor(3);
  flowSensor().published = leakSensor().published = -1;  // the broker lost its retained messages
  sim::broker.reachable = true;
  runFor(3);
  EXPECT_EQ(flowSensor().published, 0);
  EXPECT_EQ(leakSensor().published, 0);
}

TEST_F(HomeAssistantSketch, SensorValuesAreRepublishedAfterAnImmediateReconnection) {
  runFor(5);
  flowSensor().published = leakSensor().published = -1;  // broker restarted without its retained messages
  sim::broker.restarted = true;
  runFor(3);
  EXPECT_EQ(flowSensor().published, 0);
  EXPECT_EQ(leakSensor().published, 0);
}

// --- leakage watchdog ------------------------------------------------------------------------------

TEST_F(HomeAssistantSketch, WatchdogClosesTheValveOnSustainedFlowAndTellsHomeAssistant) {
  setFlow(20);
  runFor(20 * 60);
  EXPECT_TRUE(valveIsClosed());
  EXPECT_EQ(valveSwitch().published, 1);
}

TEST_F(HomeAssistantSketch, WatchdogCloseWhileOfflineIsReportedOnReconnect) {
  runFor(2);
  sim::broker.reachable = false;
  setFlow(20);
  runFor(20 * 60);
  ASSERT_TRUE(valveIsClosed());
  sim::broker.reachable = true;
  runFor(2);
  EXPECT_EQ(valveSwitch().published, 1);
}

TEST_F(HomeAssistantSketch, WatchdogIgnoresFlowBelowTheThreshold) {
  setFlow(8);
  runFor(2 * 3600);
  EXPECT_FALSE(valveIsClosed());
}

TEST_F(HomeAssistantSketch, ReopeningTheValveStartsANewObservationWindow) {
  setFlow(20);
  runFor(20 * 60);
  ASSERT_TRUE(valveIsClosed());
  valveSwitch().command(false);  // the tap is still running
  runFor(60);
  EXPECT_FALSE(valveIsClosed());
}

TEST_F(HomeAssistantSketch, EepromIsOnlyWrittenWhenTheValveMoves) {
  const int afterFirstBoot = EEPROM.writes;
  setFlow(20);
  runFor(3600);
  EXPECT_EQ(EEPROM.writes, afterFirstBoot + 1);
}

// --- LCD -------------------------------------------------------------------------------------------

TEST_F(HomeAssistantSketch, LcdLinesFitIn16Columns) {
  setFlow(29.9);
  runFor(60);
  EXPECT_LE(LiquidCrystal::longestLine, 16u);
}

TEST_F(HomeAssistantSketch, LcdShowsTheRealConnectionState) {
  std::string seen;
  sim::broker.reachable = false;
  boot();
  for (int i = 0; i < 40; i++) {
    runFor(1);
    seen += LiquidCrystal::row[0] + "|";
  }
  EXPECT_NE(seen.find("HA desconectado"), std::string::npos) << seen;
  EXPECT_EQ(seen.find("HA conectado"), std::string::npos) << seen;
}

}  // namespace

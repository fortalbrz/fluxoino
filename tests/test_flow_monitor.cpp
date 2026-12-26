// Unit tests for the flow / leakage maths and the number formatting (no hardware involved).
#include <gtest/gtest.h>

#include "../fluxoino/flow_monitor.h"
#include "../fluxoino/format_decimal.h"

namespace {

// 450 pulses/L, no smoothing, 10 min window, trips at 9 L/min
FlowMonitor makeMonitor(double smoothing = 1, double windowSeconds = 600) {
  return FlowMonitor(450, smoothing, windowSeconds, 9);
}

constexpr uint16_t pulsesFor(double litersPerMinute, double seconds) {
  return static_cast<uint16_t>(litersPerMinute * 450 / 60 * seconds + 0.5);
}

TEST(FlowMonitor, ConvertsPulsesToLitersPerMinute) {
  FlowMonitor monitor = makeMonitor();
  monitor.update(75, 1000);  // 75 pulses/s / 7.5
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 100);
}

TEST(FlowMonitor, ConvertsPulsesToCubicMetersPerHour) {
  FlowMonitor monitor = makeMonitor();
  monitor.update(225, 1000);  // 30 L/min
  EXPECT_EQ(monitor.flowCentiCubicMetersPerHour(), 180);
}

TEST(FlowMonitor, ScalesByTheRealSampleDuration) {
  FlowMonitor monitor = makeMonitor();
  monitor.update(150, 2000);
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 100);
}

TEST(FlowMonitor, IgnoresAnEmptySample) {
  FlowMonitor monitor = makeMonitor();
  monitor.update(75, 1000);
  monitor.update(5, 0);
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 100);
}

TEST(FlowMonitor, SmoothsTheFlow) {
  FlowMonitor monitor = makeMonitor(0.5);
  monitor.update(75, 1000);
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 50);
  monitor.update(75, 1000);
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 75);
}

TEST(FlowMonitor, HeavySmoothingStillReachesZeroWhenTheTapCloses) {
  FlowMonitor monitor = makeMonitor(0.01);
  for (int i = 0; i < 3000; i++) monitor.update(pulsesFor(18, 1), 1000);
  ASSERT_GT(monitor.leakageDeciPercent(), 0);
  for (int i = 0; i < 3000; i++) monitor.update(0, 1000);
  EXPECT_EQ(monitor.leakageDeciPercent(), 0);
}

TEST(FlowMonitor, DoesNotOverflowOnALongBlockedSample) {
  FlowMonitor monitor = makeMonitor();
  monitor.update(pulsesFor(30, 60), 60000);
  EXPECT_NEAR(monitor.flowDeciLitersPerMinute(), 300, 1);
  monitor.update(65535, 60000);  // absurd count: must saturate, not wrap around
  EXPECT_GT(monitor.flowDeciLitersPerMinute(), 700);
}

int secondsToTrip(FlowMonitor monitor, double flow, int sampleSeconds) {
  int seconds = 0;
  while (!monitor.leakageDetected() && seconds < 100000) {
    monitor.update(pulsesFor(flow, sampleSeconds), 1000 * sampleSeconds);
    seconds += sampleSeconds;
  }
  return seconds;
}

TEST(FlowMonitor, TripTimeMatchesTheDocumentedFormula) {
  // t = -window * ln(1 - trip / flow), the table in README.md
  EXPECT_NEAR(secondsToTrip(makeMonitor(), 30, 1), 214, 3);
  EXPECT_NEAR(secondsToTrip(makeMonitor(), 18, 1), 416, 3);
  EXPECT_NEAR(secondsToTrip(makeMonitor(), 12, 1), 832, 5);
  EXPECT_NEAR(secondsToTrip(makeMonitor(), 10, 1), 1382, 15);
}

TEST(FlowMonitor, TripTimeDoesNotDependOnTheSampleDuration) {
  EXPECT_NEAR(secondsToTrip(makeMonitor(), 18, 5), 416, 8);
}

TEST(FlowMonitor, NeverTripsBelowTheThreshold) {
  FlowMonitor monitor = makeMonitor();
  for (int i = 0; i < 100000; i++) monitor.update(pulsesFor(8.8, 1), 1000);
  EXPECT_FALSE(monitor.leakageDetected());
  EXPECT_LT(monitor.leakageDeciPercent(), 1000);
}

TEST(FlowMonitor, LeakageLevelIsCappedAt100Percent) {
  FlowMonitor monitor = makeMonitor();
  for (int i = 0; i < 5000; i++) monitor.update(pulsesFor(30, 1), 1000);
  EXPECT_EQ(monitor.leakageDeciPercent(), 1000);
  EXPECT_TRUE(monitor.leakageDetected());
}

TEST(FlowMonitor, ClosingTheTapClearsTheLeakageLevel) {
  FlowMonitor monitor = makeMonitor();
  for (int i = 0; i < 300; i++) monitor.update(pulsesFor(18, 1), 1000);
  EXPECT_GT(monitor.leakageDeciPercent(), 500);
  monitor.update(0, 1000);
  EXPECT_EQ(monitor.leakageDeciPercent(), 0);
}

TEST(FlowMonitor, SampleLongerThanTheWindowStaysBounded) {
  FlowMonitor monitor = makeMonitor(1, 10);
  monitor.update(pulsesFor(6, 60), 60000);
  EXPECT_NEAR(monitor.leakageDeciPercent(), 667, 5);
}

TEST(FlowMonitor, ResetForgetsEverything) {
  FlowMonitor monitor = makeMonitor();
  for (int i = 0; i < 1000; i++) monitor.update(pulsesFor(30, 1), 1000);
  monitor.reset();
  EXPECT_EQ(monitor.flowDeciLitersPerMinute(), 0);
  EXPECT_EQ(monitor.leakageDeciPercent(), 0);
  EXPECT_FALSE(monitor.leakageDetected());
}

std::string format(uint16_t value, uint8_t decimals) {
  char text[DECIMAL_TEXT_SIZE];
  return formatDecimal(text, value, decimals);
}

TEST(FormatDecimal, PlacesTheDecimalPoint) {
  EXPECT_EQ(format(123, 1), "12.3");
  EXPECT_EQ(format(180, 2), "1.80");
}

TEST(FormatDecimal, KeepsLeadingAndInnerZeros) {
  EXPECT_EQ(format(0, 1), "0.0");
  EXPECT_EQ(format(5, 2), "0.05");
  EXPECT_EQ(format(1000, 1), "100.0");
}

TEST(FormatDecimal, FitsTheLargestValue) { EXPECT_EQ(format(65535, 1), "6553.5"); }

}  // namespace

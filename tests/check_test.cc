#include <gtest/gtest.h>

#include "encoder_check.h"

namespace ec_glove::check {
TEST(EncoderCheck, WrapBothDirectionsAndRetainExtrema) {
  Channel c;
  c.Update(179, true);
  c.Update(-179, true);
  EXPECT_DOUBLE_EQ(c.Range(), 2);
  c.Update(178, true);
  EXPECT_DOUBLE_EQ(c.minimum, 178);
  EXPECT_DOUBLE_EQ(c.maximum, 181);
  c.Update(170, true);
  EXPECT_DOUBLE_EQ(c.Range(), 11);
  Channel reverse;
  reverse.Update(-179, true);
  reverse.Update(179, true);
  EXPECT_DOUBLE_EQ(reverse.minimum, -181);
  EXPECT_DOUBLE_EQ(reverse.Range(), 2);
}
TEST(EncoderCheck, ThresholdAndFirstSample) {
  Channel c;
  EXPECT_FALSE(c.Failed(Mode::kDynamic));
  c.Update(0, true);
  EXPECT_FALSE(c.Failed(Mode::kStatic));
  EXPECT_TRUE(c.Failed(Mode::kDynamic));
  c.Update(5, true);
  EXPECT_FALSE(c.Failed(Mode::kStatic));
  EXPECT_TRUE(c.Failed(Mode::kDynamic));
  c.Update(5.001, true);
  EXPECT_TRUE(c.Failed(Mode::kStatic));
  EXPECT_FALSE(c.Failed(Mode::kDynamic));
}
TEST(EncoderCheck, InvalidSamplesAndRecovery) {
  Channel c;
  c.Update(90, false);
  EXPECT_FALSE(c.seen);
  c.Update(179, true);
  c.Update(0, false);
  EXPECT_DOUBLE_EQ(c.Range(), 0);
  EXPECT_FALSE(c.online);
  EXPECT_TRUE(c.interrupted);
  c.Update(-179, true);
  EXPECT_DOUBLE_EQ(c.Range(), 2);
  EXPECT_TRUE(c.online);
}
TEST(EncoderCheck, AllChannelsAndSummaryFiltering) {
  Statistics s;
  EncoderValues values{};
  EncoderValidity valid{};
  valid.fill(true);
  values.fill(32768);
  s.Update(values, valid, true);
  for (std::size_t i = 0; i < kEncoderCount; ++i) {
    values[i] += 2000;
    s.Update(values, valid, true);
    EXPECT_TRUE(s.channels[i].Failed(Mode::kStatic));
    const auto label = "SPI " + std::to_string(i / 10) + " Cs " + std::to_string(i % 10) + ":";
    EXPECT_NE(s.Summary(Mode::kStatic).find(label), std::string::npos);
    EXPECT_EQ(s.Summary(Mode::kDynamic).find(label), std::string::npos);
  }
  const double before = s.channels[0].Range();
  values.fill(0);
  s.Update(values, valid, false);
  EXPECT_DOUBLE_EQ(s.channels[0].Range(), before);
  EXPECT_FALSE(s.channels[0].online);
  EXPECT_NE(s.Summary(Mode::kStatic).find("OFFLINE"), std::string::npos);
}
TEST(EncoderCheck, NeverSeenIsNotDynamicFailure) {
  Statistics s;
  EXPECT_EQ(s.Summary(Mode::kDynamic).find("Range <= 5 deg:\nNone\n"), 1U);
  EXPECT_NE(s.Summary(Mode::kDynamic).find("SPI 4 Cs 9: NO DATA"), std::string::npos);
}
}  // namespace ec_glove::check

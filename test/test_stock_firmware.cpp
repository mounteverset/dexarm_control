#include "stock_firmware.hpp"

#include <cmath>
#include <fcntl.h>
#include <numbers>
#include <poll.h>
#include <pty.h>
#include <stop_token>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <gtest/gtest.h>

using dexarm::EncoderTicks;
using dexarm::JointPositions;
using dexarm::StockFirmware;
using dexarm::parse_calibration_ticks;
using dexarm::parse_encoder_ticks;
using dexarm::radians_per_tick;

TEST(StockFirmwareUnit, ParsesCalibrationAndEncoderLinesWithTrailingWhitespace)
{
  const auto cal = parse_calibration_ticks({"echo:  M889 X4095 Y100 Z0   "});
  EXPECT_EQ(cal, (EncoderTicks{4095, 100, 0}));

  const auto enc = parse_encoder_ticks({"M894 X0 Y2048 Z4095  "});
  EXPECT_EQ(enc, (EncoderTicks{0, 2048, 4095}));

  EXPECT_THROW(parse_encoder_ticks({"M894 X4096 Y0 Z0"}), std::runtime_error);
  EXPECT_THROW(parse_calibration_ticks({"echo: no calibration"}), std::runtime_error);
}

TEST(StockFirmwareUnit, TickPositionConversionWrapsCleanlyAcrossZero)
{
  StockFirmware fw;
  fw.set_zero_for_testing({4095, 100, 200});

  const auto pos = fw.to_positions({0, 100, 199});
  EXPECT_NEAR(pos[0], radians_per_tick, 1e-12);
  EXPECT_NEAR(pos[1], 0.0, 1e-12);
  EXPECT_NEAR(pos[2], -radians_per_tick, 1e-12);

  // Round-trip including negative angles beyond one revolution
  const auto ticks = fw.to_ticks({3 * radians_per_tick, -2 * radians_per_tick, -std::numbers::pi});
  EXPECT_EQ(ticks[0], 2);
  EXPECT_EQ(ticks[1], 98);
  EXPECT_EQ(ticks[2], (200 + 2048) % 4096);
}

TEST(StockFirmwareUnit, DrainsTrailingOkAndHandlesEofDisconnect)
{
  int master = -1;
  int slave = -1;
  ASSERT_EQ(openpty(&master, &slave, nullptr, nullptr, nullptr), 0);
  const std::string slave_path = ttyname(slave);

  std::jthread responder([&](std::stop_token stop) {
      std::string buf;
      pollfd pfd{master, POLLIN, 0};
      while (!stop.stop_requested()) {
        if (poll(&pfd, 1, 20) <= 0) {
          continue;
        }
        char tmp[128];
        const ssize_t n = ::read(master, tmp, sizeof(tmp));
        if (n <= 0) {
          break;
        }
        buf.append(tmp, static_cast<size_t>(n));
        size_t pos = std::string::npos;
        while ((pos = buf.find('\n')) != std::string::npos) {
          std::string cmd = buf.substr(0, pos);
          buf.erase(0, pos + 1);
          if (!cmd.empty() && cmd.back() == '\r') {
            cmd.pop_back();
          }
          std::string reply;
          if (cmd == "M2011") {
            reply = "Hardware V3.2\r\nok\r\n";
          } else if (cmd == "M2010") {
            reply = "Firmware V2.4.4\r\nok\r\n";
          } else if (cmd == "M503") {
            reply = "echo:  M889 X100 Y200 Z300\r\nok\r\n";
          } else if (cmd == "M893") {
            reply = "M894 X101 Y202 Z303\r\nok\r\n";
          } else if (cmd.starts_with("M894 ")) {
            // Simulate normal M894 ok followed by M893 reply+ok
            reply = "ok\r\n";
          } else if (cmd == "M410") {
            reply = "ok\r\n";
          }
          if (!reply.empty()) {
            std::ignore = ::write(master, reply.data(), reply.size());
          }
        }
      }
    });

  StockFirmware fw;
  ASSERT_NO_THROW(fw.open(slave_path));
  const auto ticks = fw.move_to_encoders({101, 202, 303}, {});
  EXPECT_EQ(ticks, (EncoderTicks{101, 202, 303}));
  // Follow-up non-encoder command must not see a stale leftover "ok"
  EXPECT_NO_THROW(fw.quick_stop());

  // Closing master should cause read_encoders to fail promptly (not spin until timeout)
  responder.request_stop();
  ::close(master);
  responder.join();
  EXPECT_THROW(fw.read_encoders(), std::runtime_error);
  fw.close();
  ::close(slave);
}

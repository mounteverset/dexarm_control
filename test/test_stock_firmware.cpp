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
using dexarm::MarlinPoint;
using dexarm::StockFirmware;
using dexarm::marlin_forward_kinematics;
using dexarm::parse_calibration_ticks;
using dexarm::parse_encoder_ticks;
using dexarm::parse_front_module_offset;
using dexarm::parse_m114_position;
using dexarm::radians_per_tick;

TEST(StockFirmwareUnit, ParsesCalibrationEncoderModuleOffsetAndM114)
{
  const auto cal = parse_calibration_ticks({"echo:  M889 X4095 Y100 Z0   "});
  EXPECT_EQ(cal, (EncoderTicks{4095, 100, 0}));

  const auto enc = parse_encoder_ticks({"M894 X0 Y2048 Z4095  "});
  EXPECT_EQ(enc, (EncoderTicks{0, 2048, 4095}));

  EXPECT_THROW(parse_encoder_ticks({"M894 X4096 Y0 Z0"}), std::runtime_error);
  EXPECT_THROW(parse_calibration_ticks({"echo: no calibration"}), std::runtime_error);

  const auto off = parse_front_module_offset({"echo:FRONT_MODULE_OFFSET101.50"});
  ASSERT_TRUE(off.has_value());
  EXPECT_DOUBLE_EQ(*off, 101.5);
  EXPECT_FALSE(parse_front_module_offset({"echo:  M889 X1 Y2 Z3"}).has_value());

  const auto m114 = parse_m114_position({"X:-12.50 Y:298.75 Z:4.25 E:0.00 Count A:0 B:0 C:0"});
  ASSERT_TRUE(m114.has_value());
  EXPECT_DOUBLE_EQ(m114->x, -12.5);
  EXPECT_DOUBLE_EQ(m114->y, 298.75);
  EXPECT_DOUBLE_EQ(m114->z, 4.25);
}

TEST(StockFirmwareUnit, TickPositionConversionWrapsCleanlyAcrossZero)
{
  StockFirmware fw;
  fw.set_zero_for_testing({4095, 100, 200});

  const auto pos = fw.to_positions({0, 100, 199});
  EXPECT_NEAR(pos[0], radians_per_tick, 1e-12);
  EXPECT_NEAR(pos[1], 0.0, 1e-12);
  EXPECT_NEAR(pos[2], -radians_per_tick, 1e-12);

  const auto ticks = fw.to_ticks({3 * radians_per_tick, -2 * radians_per_tick, -std::numbers::pi});
  EXPECT_EQ(ticks[0], 2);
  EXPECT_EQ(ticks[1], 98);
  EXPECT_EQ(ticks[2], (200 + 2048) % 4096);
}

TEST(StockFirmwareUnit, MarlinForwardKinematicsMatchesFirmwareEquations)
{
  constexpr double deg_to_rad = std::numbers::pi / 180.0;
  const double dexarm_offset = 101.5 + 12.5;
  // Factory calibration zero (0, 0, 0) -> X=0, Y~222.47, Z~169.74
  const auto p0 = marlin_forward_kinematics({0.0, 0.0, 0.0}, dexarm_offset);
  EXPECT_NEAR(p0.x, 0.0, 1e-3);
  EXPECT_NEAR(p0.y, 222.47, 0.1);
  EXPECT_NEAR(p0.z, 169.74, 0.1);

  // Typical DexArm home pose (~0.09 deg, 52.65 deg, -61.96 deg) -> X~0.46, Y~296.73, Z~0.37
  const auto ph = marlin_forward_kinematics(
    {0.088 * deg_to_rad, 52.65 * deg_to_rad, -61.96 * deg_to_rad}, dexarm_offset);
  EXPECT_NEAR(ph.x, 0.46, 0.1);
  EXPECT_NEAR(ph.y, 296.73, 0.1);
  EXPECT_NEAR(ph.z, 0.37, 0.1);
}

TEST(StockFirmwareUnit, G1ModeSyncsLevelingStreamsCommandsAndHandlesEof)
{
  int master = -1;
  int slave = -1;
  ASSERT_EQ(openpty(&master, &slave, nullptr, nullptr, nullptr), 0);
  const std::string slave_path = ttyname(slave);

  std::vector<std::string> seen_g1;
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
            reply = "echo:  M889 X100 Y200 Z300\r\necho:FRONT_MODULE_OFFSET105.00\r\nok\r\n";
          } else if (cmd == "M893") {
            reply = "M894 X100 Y200 Z300\r\nok\r\n";
          } else if (cmd == "G90" || cmd == "M2001" || cmd == "M205 B0" || cmd == "M410" ||
            cmd.starts_with("M204 "))
          {
            reply = "ok\r\n";
          } else if (cmd == "M114") {
            // Simulate a +2.0 mm leveling offset relative to raw FK z (~169.74)
            reply = "X:0.00 Y:225.97 Z:167.74 E:0.00\r\nok\r\n";
          } else if (cmd.starts_with("G0 ")) {
            seen_g1.push_back(cmd);
            if (cmd.find("Y-5.000") != std::string::npos) {
              reply = "Y beyond limit.....\r\nok\r\n";
            } else {
              reply = "ok\r\n";
            }
          } else if (cmd.starts_with("M894 ")) {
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
  EXPECT_DOUBLE_EQ(fw.dexarm_offset_mm(), 117.5);  // 105.0 + 12.5

  const auto ticks = fw.read_encoders();
  ASSERT_NO_THROW(fw.prepare_g1_mode(ticks));
  const auto pt = fw.to_marlin_point(fw.to_positions(ticks));
  EXPECT_NEAR(pt.z, 167.74, 0.05);  // Leveling offset applied!

  ASSERT_NO_THROW(fw.move_g1({10.0, 280.0, 20.0}, 1500.0, {}));
  ASSERT_EQ(seen_g1.size(), 1u);
  EXPECT_EQ(seen_g1[0], "G0 X10.000 Y280.000 Z20.000 F1500.0");

  // Firmware limit rejection text must raise an exception
  EXPECT_THROW(fw.move_g1({0.0, -5.0, 20.0}, 1500.0, {}), std::runtime_error);
  EXPECT_NO_THROW(fw.quick_stop());

  responder.request_stop();
  ::close(master);
  responder.join();
  EXPECT_THROW(fw.read_encoders(), std::runtime_error);
  fw.close();
  ::close(slave);
}

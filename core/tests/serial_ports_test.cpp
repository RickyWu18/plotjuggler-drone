// SPDX-License-Identifier: MIT

#include "pj_drone_core/io/serial_ports.hpp"

#include <gtest/gtest.h>

namespace io = pj_drone::io;

TEST(SerialPorts, AbsentPortIsNotFound) {
  EXPECT_FALSE(io::findSerialPort("PJ_TEST_NO_SUCH_PORT").has_value());
}

TEST(SerialPorts, EveryListedPortIsFoundByName) {
  for (const auto& port : io::availableSerialPorts()) {
    const auto found = io::findSerialPort(port.name);
    ASSERT_TRUE(found.has_value()) << port.name;
    EXPECT_EQ(found->system_location, port.system_location);
  }
}

// SPDX-License-Identifier: MIT

#include "../transport.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

namespace {

using mavlink_detail::TcpTransport;

// Polls until the transport reports an error, at most `timeout`.
std::optional<std::string> waitForError(const TcpTransport& transport, std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto error = transport.error()) {
      return error;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return std::nullopt;
}

TEST(TcpTransportTest, RemoteCloseIsReportedAfterTheDataItSent) {
  asio::io_context server_io;
  asio::ip::tcp::acceptor acceptor(server_io, asio::ip::tcp::endpoint(asio::ip::address_v4::loopback(), 0));
  const uint16_t port = acceptor.local_endpoint().port();

  std::thread server([&] {
    asio::ip::tcp::socket peer(server_io);
    acceptor.accept(peer);
    const std::array<uint8_t, 3> bytes{1, 2, 3};
    asio::write(peer, asio::buffer(bytes));
    peer.shutdown(asio::ip::tcp::socket::shutdown_both);
    peer.close();
  });

  TcpTransport transport("127.0.0.1", port);
  ASSERT_TRUE(transport.open());
  server.join();

  const auto error = waitForError(transport, std::chrono::seconds(5));
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("Connection closed by 127.0.0.1:" + std::to_string(port)), std::string::npos) << *error;

  std::vector<uint8_t> received;
  auto batch = transport.queue.drain();
  while (!batch.empty()) {
    received.insert(received.end(), batch.front().data.begin(), batch.front().data.end());
    batch.pop();
  }
  EXPECT_EQ(received, (std::vector<uint8_t>{1, 2, 3}));
  transport.close();
}

TEST(TcpTransportTest, LocalCloseReportsNoError) {
  asio::io_context server_io;
  asio::ip::tcp::acceptor acceptor(server_io, asio::ip::tcp::endpoint(asio::ip::address_v4::loopback(), 0));
  asio::ip::tcp::socket peer(server_io);
  std::thread server([&] { acceptor.accept(peer); });

  TcpTransport transport("127.0.0.1", acceptor.local_endpoint().port());
  ASSERT_TRUE(transport.open());
  server.join();
  transport.close();
  EXPECT_FALSE(transport.error().has_value());
}

}  // namespace

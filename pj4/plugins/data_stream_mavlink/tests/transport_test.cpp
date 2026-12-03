// SPDX-License-Identifier: MIT

#include "../transport.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

namespace {

using mavlink_detail::TcpTransport;

/// What a poller sees: the bytes in queue order, then the error chunk that ends the stream (if one arrives in time).
struct Received {
  std::vector<uint8_t> bytes;
  std::optional<std::string> error;
  bool data_after_error = false;
};

Received drainUntilError(TcpTransport& transport, std::chrono::seconds timeout) {
  Received received;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!received.error && std::chrono::steady_clock::now() < deadline) {
    for (auto batch = transport.queue.drain(); !batch.empty(); batch.pop()) {
      auto& chunk = batch.front();
      if (received.error) {
        received.data_after_error = true;
      } else if (chunk.error) {
        received.error = std::move(chunk.error);
      } else {
        received.bytes.insert(received.bytes.end(), chunk.data.begin(), chunk.data.end());
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return received;
}

TEST(TcpTransportTest, RemoteCloseIsQueuedAfterTheDataItSent) {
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

  const auto received = drainUntilError(transport, std::chrono::seconds(5));
  ASSERT_TRUE(received.error.has_value());
  EXPECT_NE(received.error->find("Connection closed by 127.0.0.1:" + std::to_string(port)), std::string::npos)
      << *received.error;
  EXPECT_EQ(received.bytes, (std::vector<uint8_t>{1, 2, 3}));
  EXPECT_FALSE(received.data_after_error);
  transport.close();
}

TEST(TcpTransportTest, LocalCloseQueuesNoError) {
  asio::io_context server_io;
  asio::ip::tcp::acceptor acceptor(server_io, asio::ip::tcp::endpoint(asio::ip::address_v4::loopback(), 0));
  asio::ip::tcp::socket peer(server_io);
  std::thread server([&] { acceptor.accept(peer); });

  TcpTransport transport("127.0.0.1", acceptor.local_endpoint().port());
  ASSERT_TRUE(transport.open());
  server.join();
  transport.close();

  for (auto batch = transport.queue.drain(); !batch.empty(); batch.pop()) {
    EXPECT_FALSE(batch.front().error.has_value()) << *batch.front().error;
  }
}

}  // namespace

// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <asio.hpp>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <pj_base/expected.hpp>
#include <pj_plugins/sdk/streaming_source.hpp>
#include <string>
#include <thread>
#include <vector>

#include "pj_drone_core/io/serial_ports.hpp"

namespace mavlink_detail {

/// Bytes read from the link plus the wall-clock time (ns since epoch) they were received at. A chunk with `error` set
/// carries no data and is the last one the link pushes: it says why the link stopped receiving.
struct Chunk {
  std::vector<uint8_t> data;
  int64_t timestamp_ns = 0;
  std::optional<std::string> error;
};

inline int64_t nowNs() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

/// Receive-only MAVLink link (UDP, TCP client or serial). A background io thread pushes what arrives into `queue`;
/// the owner drains it from onPoll().
class Transport {
 public:
  virtual ~Transport() = default;

  virtual PJ::Status open() = 0;
  virtual void close() = 0;

  PJ::sdk::DrainQueue<Chunk> queue;
};

/// Shared io_context + thread plumbing for the three links.
class AsioTransport : public Transport {
 public:
  // No destructor work here: the derived transports call stopIo() in their own destructors, while their socket still
  // exists (a virtual call from this destructor would hit the already-destroyed derived part).
  void close() override {
    stopIo();
  }

 protected:
  void startIo() {
    io_thread_ = std::thread([this] { io_.run(); });
  }

  // Idempotent. Stops and joins the io thread first, so the handle is closed while no handler is running.
  void stopIo() {
    stopped_ = true;
    io_.stop();
    if (io_thread_.joinable()) {
      io_thread_.join();
    }
    asio::error_code ec;
    closeHandle(ec);
  }

  // Completion of every read: queues what arrived, or the link's error as its last chunk. True to read again.
  bool onRead(asio::error_code ec, size_t n) {
    if (stopped_) {
      return false;
    }
    if (ec) {
      queue.push({{}, nowNs(), describe(ec)});
      return false;
    }
    if (n > 0) {
      queue.push({std::vector<uint8_t>(buffer_.data(), buffer_.data() + n), nowNs(), std::nullopt});
    }
    return true;
  }

  virtual std::string describe(asio::error_code ec) const = 0;
  virtual void closeHandle(asio::error_code& ec) = 0;

  asio::io_context io_;
  std::atomic<bool> stopped_{false};
  std::array<uint8_t, 65536> buffer_{};

 private:
  std::thread io_thread_;
};

/// UDP: binds AnyIPv4:port and reads datagrams.
class UdpTransport : public AsioTransport {
 public:
  explicit UdpTransport(uint16_t port) : port_(port), socket_(io_) {}
  ~UdpTransport() override {
    stopIo();
  }

  PJ::Status open() override {
    asio::error_code ec;
    socket_.open(asio::ip::udp::v4(), ec);
    if (!ec) {
      socket_.bind(asio::ip::udp::endpoint(asio::ip::udp::v4(), port_), ec);
    }
    if (ec) {
      return PJ::unexpected(ec.message());
    }
    receive();
    startIo();
    return PJ::okStatus();
  }

 private:
  void receive() {
    socket_.async_receive_from(asio::buffer(buffer_), sender_, [this](asio::error_code ec, size_t n) {
      if (onRead(ec, n)) {
        receive();
      }
    });
  }

  std::string describe(asio::error_code ec) const override {
    return "UDP port " + std::to_string(port_) + ": " + ec.message();
  }

  void closeHandle(asio::error_code& ec) override {
    socket_.close(ec);
  }

  uint16_t port_;
  asio::ip::udp::socket socket_;
  asio::ip::udp::endpoint sender_;
};

/// TCP client: connects to host:port (5 s timeout) and reads the byte stream.
class TcpTransport : public AsioTransport {
 public:
  TcpTransport(std::string host, uint16_t port) : host_(std::move(host)), port_(port), socket_(io_) {}
  ~TcpTransport() override {
    stopIo();
  }

  PJ::Status open() override {
    const std::string target = host_ + ":" + std::to_string(port_);
    asio::error_code ec;
    asio::ip::tcp::resolver resolver(io_);
    const auto endpoints = resolver.resolve(host_, std::to_string(port_), ec);
    if (ec) {
      return PJ::unexpected("Cannot connect to " + target + ": " + ec.message());
    }

    asio::error_code connect_ec = asio::error::would_block;
    asio::async_connect(
        socket_, endpoints, [&](asio::error_code result, const asio::ip::tcp::endpoint&) { connect_ec = result; });
    io_.restart();
    io_.run_for(std::chrono::seconds(5));
    if (connect_ec == asio::error::would_block) {
      connect_ec = asio::error::timed_out;
    }
    if (connect_ec) {
      asio::error_code ignored;
      socket_.close(ignored);
      return PJ::unexpected("Cannot connect to " + target + ": " + connect_ec.message());
    }

    io_.restart();
    receive();
    startIo();
    return PJ::okStatus();
  }

 private:
  void receive() {
    socket_.async_read_some(asio::buffer(buffer_.data(), 4096), [this](asio::error_code ec, size_t n) {
      if (onRead(ec, n)) {
        receive();
      }
    });
  }

  std::string describe(asio::error_code ec) const override {
    const std::string target = host_ + ":" + std::to_string(port_);
    return ec == asio::error::eof ? "Connection closed by " + target
                                  : "Connection to " + target + " lost: " + ec.message();
  }

  void closeHandle(asio::error_code& ec) override {
    socket_.close(ec);
  }

  std::string host_;
  uint16_t port_;
  asio::ip::tcp::socket socket_;
};

/// Serial port, 8N1, no flow control.
class SerialTransport : public AsioTransport {
 public:
  SerialTransport(pj_drone::io::SerialPortInfo info, unsigned baud) : info_(std::move(info)), baud_(baud), port_(io_) {}
  ~SerialTransport() override {
    stopIo();
  }

  PJ::Status open() override {
    asio::error_code ec;
    port_.open(info_.system_location, ec);
    if (!ec) {
      port_.set_option(asio::serial_port_base::baud_rate(baud_), ec);
    }
    if (!ec) {
      port_.set_option(asio::serial_port_base::character_size(8), ec);
    }
    if (!ec) {
      port_.set_option(asio::serial_port_base::parity(asio::serial_port_base::parity::none), ec);
    }
    if (!ec) {
      port_.set_option(asio::serial_port_base::stop_bits(asio::serial_port_base::stop_bits::one), ec);
    }
    if (!ec) {
      port_.set_option(asio::serial_port_base::flow_control(asio::serial_port_base::flow_control::none), ec);
    }
    if (ec) {
      asio::error_code ignored;
      port_.close(ignored);
      return PJ::unexpected("Cannot open " + info_.name + ": " + ec.message());
    }
    receive();
    startIo();
    return PJ::okStatus();
  }

 private:
  void receive() {
    port_.async_read_some(asio::buffer(buffer_.data(), 4096), [this](asio::error_code ec, size_t n) {
      if (onRead(ec, n)) {
        receive();
      }
    });
  }

  std::string describe(asio::error_code ec) const override {
    return "Serial port " + info_.name + " lost: " + ec.message();
  }

  void closeHandle(asio::error_code& ec) override {
    port_.close(ec);
  }

  pj_drone::io::SerialPortInfo info_;
  unsigned baud_;
  asio::serial_port port_;
};

}  // namespace mavlink_detail

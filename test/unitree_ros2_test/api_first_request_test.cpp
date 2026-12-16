// Copyright 2026 Yusuf Guenena
// SPDX-License-Identifier: BSD-3-Clause
// First request of a new generic client. GO2 firmware reads requests best-effort
// and can discover the client's writer after the client has matched the firmware's
// reader; a request sent in between is lost. The peer here models that: it drops
// every request received within 100 ms of first matching the client's writer.
//   late-discovery  the first call succeeds, and later calls do not wait again
//   short-timeout   a timeout below the discovery wait publishes nothing, and the
//                   client works once the timeout is raised
#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include "common/base_client.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using unitree_api::msg::Request;
using unitree_api::msg::Response;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode != "late-discovery" && mode != "short-timeout") {
    std::cerr << "usage: " << argv[0] << " late-discovery|short-timeout" << std::endl;
    return 2;
  }
  const std::string prefix = "/unitree_test/first_request";
  auto node = std::make_shared<rclcpp::Node>("unitree_first_request_client");
  auto peer = std::make_shared<rclcpp::Node>("unitree_first_request_peer");
  auto writer = peer->create_publisher<Response>(prefix + "/response", 10);
  std::atomic<int64_t> matched_ns{0};
  std::atomic<int> received{0}, dropped{0};
  const auto now_ns = []() {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
    };
  auto reader = peer->create_subscription<Request>(
    prefix + "/request", rclcpp::QoS(10).best_effort(),
    [&](Request::ConstSharedPtr request) {
      ++received;
      const int64_t matched = matched_ns.load();
      if (matched == 0 || now_ns() - matched < 100'000'000) {
        ++dropped;
        return;
      }
      Response response;
      response.header.identity = request->header.identity;
      writer->publish(response);
    });
  std::atomic<bool> stop{false};
  std::thread watch([&]() {
      while (!stop.load()) {
        if (matched_ns.load() == 0 && reader->get_publisher_count() > 0) {
          matched_ns.store(now_ns());
        }
        std::this_thread::sleep_for(1ms);
      }
    });
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.add_node(peer);
  std::thread spin([&]() {executor.spin();});

  bool passed = false;
  {
    BaseClient client(node.get(), prefix + "/request", prefix + "/response");
    Request request;
    request.header.identity.api_id = 1003;
    if (mode == "late-discovery") {
      client.SetTimeout(3s);
      const int32_t first = client.Call(request);
      auto fastest = std::chrono::nanoseconds::max();
      bool later_ok = true;
      for (int i = 0; i < 5; ++i) {
        const auto start = Clock::now();
        later_ok = client.Call(request) == UT_ROBOT_SUCCESS && later_ok;
        fastest = std::min(fastest, std::chrono::nanoseconds(Clock::now() - start));
      }
      std::cout << "first=" << first << " dropped=" << dropped.load() << " later_ok=" <<
        later_ok << " fastest_later_ms=" << fastest.count() / 1e6 << std::endl;
      passed = first == UT_ROBOT_SUCCESS && dropped.load() == 0 && later_ok && fastest < 200ms;
    } else {
      client.SetTimeout(100ms);
      const int32_t first = client.Call(request);
      std::this_thread::sleep_for(300ms);  // A published request would arrive by now.
      const int early = received.load();
      client.SetTimeout(3s);
      const int32_t next = client.Call(request);
      std::cout << "first=" << first << " received=" << early << " next=" << next << std::endl;
      passed = first == UT_ROBOT_TASK_NOT_PUBLISHED && early == 0 && next == UT_ROBOT_SUCCESS;
    }
  }
  executor.cancel();
  spin.join();
  stop.store(true);
  watch.join();
  rclcpp::shutdown();
  return passed ? 0 : 1;
}

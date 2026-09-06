#ifndef AOS_EVENTS_PING_LIB_H_
#define AOS_EVENTS_PING_LIB_H_

#include <chrono>
#include <string_view>

#include "aos/application_interface/application.h"
#include "aos/events/event_loop.h"
#include "aos/testing/ping_pong/ping_static.h"
#include "aos/testing/ping_pong/pong_static.h"

namespace aos {

// Class which sends out a Ping message every X ms, and times the response.
class Ping : public aos::AosApplication {
 public:
  static Result<std::unique_ptr<AosApplication>> Create(
      EventLoop *const event_loop) {
    return std::make_unique<Ping>(event_loop);
  }

  Ping(EventLoop *event_loop, std::string_view channel_name = "/test");

  void set_quiet(bool quiet) { quiet_ = quiet; }

 private:
  // Sends out the ping message with an incrementing count.
  void SendPing();

  // Receives the reply and measures the latency.
  void HandlePong(const examples::Pong &pong);

  aos::EventLoop *event_loop_;
  aos::Sender<examples::PingStatic> sender_;
  // Timer handle which sends the Ping message.
  aos::TimerHandler *timer_handle_;
  // Number of pings sent.
  int count_ = 0;
  // Last pong value received so we can detect missed pongs.
  int last_pong_value_ = 0;

  bool quiet_ = true;
};

}  // namespace aos

#endif  // AOS_EVENTS_PING_LIB_H_

// WS-DROP (card 317): which socket the server closes when its table fills. Never the WebSocket, never a busy socket.
#include "../../../components/async_web_server/include/socket_reclaim.hpp"
#include "unity.h"

namespace
{
namespace sr = socket_reclaim;

constexpr size_t kCap = 5;

void test_not_full_closes_nothing()
{
  const sr::Slot slots[] = {{10, false, false, false, 0, true}, {11, false, false, false, 0, true}};
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(slots, 2, kCap, 11, 1000));
}

void test_oldest_idle_http_socket_is_closed()
{
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},    // WebSocket, oldest
      {11, false, false, false, 400, true},
      {12, false, false, false, 100, true},  // oldest idle HTTP
      {13, false, false, false, 900, true},
      {14, false, false, false, 1000, true},  // the new one
  };
  TEST_ASSERT_EQUAL_INT(12, sr::pickVictim(slots, 5, kCap, 14, 1000));
}

// The bug: every HTTP socket holds a request in flight, so IDF's LRU purge closed the WebSocket.
void test_websocket_survives_when_every_http_socket_is_busy()
{
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},
      {11, false, true, false, 100, true},
      {12, false, true, false, 200, true},
      {13, false, true, false, 300, true},
      {14, false, false, false, 1000, true},
  };
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(slots, 5, kCap, 14, 1000));
}

void test_new_socket_is_never_the_victim()
{
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},  {11, false, true, false, 0, true}, {12, false, true, false, 0, true},
      {13, false, true, false, 0, true},  {14, false, false, false, 0, true},
  };
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(slots, 5, kCap, 14, 50));
}

void test_socket_already_closing_is_skipped()
{
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},     {11, false, false, true, 100, true},  // shut down, not reaped yet
      {12, false, false, false, 300, true},  {13, false, true, false, 200, true}, {14, false, false, false, 1000, true},
  };
  TEST_ASSERT_EQUAL_INT(12, sr::pickVictim(slots, 5, kCap, 14, 1000));
}

void test_age_survives_millisecond_wrap()
{
  // now wrapped past zero: 0xFFFFFF00 is 0x150 ms old, 0x10 is 0x40 ms old.
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},
      {11, false, false, false, 0x10, true},
      {12, false, false, false, 0xFFFFFF00u, true},
      {13, false, true, false, 0, true},
      {14, false, false, false, 0x50, true},
  };
  TEST_ASSERT_EQUAL_INT(12, sr::pickVictim(slots, 5, kCap, 14, 0x50));
}

void test_bad_input_closes_nothing()
{
  const sr::Slot slots[] = {{10, false, false, false, 0, true}};
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(nullptr, 5, kCap, -1, 0));
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(slots, 1, 0, -1, 0));
  const sr::Slot negative[] = {{-1, false, false, false, 0, true}, {-1, false, false, false, 0, true}};
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(negative, 2, 2, 99, 0));
}

// A connection just accepted has not sent its request yet: closing it fails that request (seen on the board as
// connection errors under load). It waits kFreshGraceMs; one that sends nothing for longer is fair game.
void test_fresh_connection_without_a_request_is_spared()
{
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},
      {11, false, true, false, 100, true},
      {12, false, true, false, 200, true},
      {13, false, false, false, 900, false},  // accepted 100 ms ago, request not in yet
      {14, false, false, false, 1000, false},
  };
  TEST_ASSERT_EQUAL_INT(-1, sr::pickVictim(slots, 5, kCap, 14, 1000));
}

void test_connection_silent_past_the_grace_is_closed()
{
  const uint32_t now = 10000;
  const sr::Slot slots[] = {
      {10, true, false, false, 0, true},
      {11, false, true, false, 100, true},
      {12, false, true, false, 200, true},
      {13, false, false, false, now - sr::kFreshGraceMs - 1, false},
      {14, false, false, false, now, false},
  };
  TEST_ASSERT_EQUAL_INT(13, sr::pickVictim(slots, 5, kCap, 14, now));
}
}  // namespace

extern "C" void run_socket_reclaim_tests(void)
{
  RUN_TEST(test_not_full_closes_nothing);
  RUN_TEST(test_oldest_idle_http_socket_is_closed);
  RUN_TEST(test_websocket_survives_when_every_http_socket_is_busy);
  RUN_TEST(test_new_socket_is_never_the_victim);
  RUN_TEST(test_socket_already_closing_is_skipped);
  RUN_TEST(test_age_survives_millisecond_wrap);
  RUN_TEST(test_bad_input_closes_nothing);
  RUN_TEST(test_fresh_connection_without_a_request_is_spared);
  RUN_TEST(test_connection_silent_past_the_grace_is_closed);
}

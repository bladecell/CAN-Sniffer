#include "http_stream.hpp"
#include "unity.h"

#include <string>

namespace
{
namespace hs = http_stream;
constexpr int64_t kFiveMinutes = 300'000'000;

struct FakeSink
{
    int headers = 0;
    int terminal = 0;
    std::string body;
    std::string events;
    bool prepareOk = true;
    bool sendOk = true;
    int64_t* clock = nullptr;
    int64_t sendDelay = 0;

    bool prepare()
    {
        ++headers;
        events += 'H';
        return prepareOk;
    }

    bool send(const char* data, size_t size)
    {
        events += size == 0 ? 'Z' : 'D';
        if (clock != nullptr) { *clock += sendDelay; }
        if (!sendOk) { return false; }
        if (size == 0) { ++terminal; }
        else { body.append(data, size); }
        return true;
    }
};

void test_expiry_before_first_attempt_returns_timeout()
{
    int64_t now = 123;
    FakeSink sink;
    hs::Response response([&now] { return now; }, sink);
    now += kFiveMinutes;

    TEST_ASSERT_FALSE(response.write("abc", 3));
    TEST_ASSERT_TRUE(response.result() == hs::Result::Timeout);
    TEST_ASSERT_EQUAL_INT(0, sink.headers);
    TEST_ASSERT_EQUAL_INT(0, sink.terminal);
    TEST_ASSERT_TRUE(sink.body.empty());
}

void test_read_that_ends_at_deadline_does_not_send()
{
    int64_t now = 123;
    FakeSink sink;
    hs::Response response([&now] { return now; }, sink);
    auto read = [&](char* out, size_t, size_t& size)
    {
        *out = 'a';
        size = 1;
        now += kFiveMinutes;
        return hs::Read::Data;
    };

    TEST_ASSERT_FALSE(hs::pump(response, read));
    TEST_ASSERT_TRUE(response.result() == hs::Result::Timeout);
    TEST_ASSERT_EQUAL_INT(0, sink.headers);
    TEST_ASSERT_TRUE(sink.body.empty());
}

void test_success_prepares_once_and_terminates_even_when_empty()
{
    for (const int total : {0, 2})
    {
        int64_t now = 0;
        int next = 0;
        FakeSink sink;
        hs::Response response([&now] { return now; }, sink);
        TEST_ASSERT_TRUE(hs::pump(response, [&](char* out, size_t, size_t& n) {
            if (next == total) { return hs::Read::Done; }
            *out = "ab"[next++];
            n = 1;
            return hs::Read::Data;
        }));
        TEST_ASSERT_TRUE(response.finish());
        TEST_ASSERT_TRUE(response.result() == hs::Result::Complete);
        TEST_ASSERT_FALSE(response.finish());
        TEST_ASSERT_EQUAL_STRING(total == 0 ? "" : "ab", sink.body.c_str());
        TEST_ASSERT_EQUAL_STRING(total == 0 ? "HZ" : "HDDZ", sink.events.c_str());
    }
}

void test_progress_does_not_extend_deadline_or_allow_success_terminator()
{
    int64_t now = 0;
    FakeSink sink;
    sink.clock = &now;
    sink.sendDelay = kFiveMinutes / 2;
    hs::Response response([&now] { return now; }, sink);
    int reads = 0;
    TEST_ASSERT_FALSE(hs::pump(response, [&](char* out, size_t, size_t& n) {
        if (reads == 2) { return hs::Read::Done; }
        *out = "ab"[reads++];
        n = 1;
        return hs::Read::Data;
    }));
    TEST_ASSERT_TRUE(response.result() == hs::Result::Abort);
    TEST_ASSERT_TRUE(response.timedOut());
    TEST_ASSERT_FALSE(response.finish());
    TEST_ASSERT_EQUAL_INT(2, reads);
    TEST_ASSERT_EQUAL_STRING("ab", sink.body.c_str());
    TEST_ASSERT_EQUAL_STRING("HDD", sink.events.c_str());
}

void test_source_error_changes_from_error_to_abort_at_first_attempt()
{
    for (const bool sendFirst : {false, true})
    {
        FakeSink sink;
        hs::Response response([] { return int64_t{0}; }, sink);
        if (sendFirst) { TEST_ASSERT_TRUE(response.write("abc", 3)); }
        response.sourceFailed();
        TEST_ASSERT_TRUE(response.result() == (sendFirst ? hs::Result::Abort : hs::Result::SourceError));
        TEST_ASSERT_FALSE(response.finish());
        TEST_ASSERT_EQUAL_STRING(sendFirst ? "HD" : "", sink.events.c_str());
    }
}

void test_first_send_failure_is_abort_for_data_and_empty_streams()
{
    for (const bool empty : {false, true})
    {
        FakeSink sink;
        sink.sendOk = false;
        hs::Response response([] { return int64_t{0}; }, sink);
        TEST_ASSERT_FALSE(empty ? response.finish() : response.write("abc", 3));
        TEST_ASSERT_TRUE(response.result() == hs::Result::Abort);
        TEST_ASSERT_FALSE(response.finish());
        TEST_ASSERT_EQUAL_STRING(empty ? "HZ" : "HD", sink.events.c_str());
    }
}

void test_header_failure_does_not_commit()
{
    FakeSink sink;
    sink.prepareOk = false;
    hs::Response response([] { return int64_t{0}; }, sink);
    TEST_ASSERT_FALSE(response.write("abc", 3));
    TEST_ASSERT_TRUE(response.result() == hs::Result::HeaderError);
    TEST_ASSERT_FALSE(response.finish());
    TEST_ASSERT_EQUAL_STRING("H", sink.events.c_str());
}

void test_expiry_between_last_data_and_finish_is_abort()
{
    int64_t now = 0;
    FakeSink sink;
    hs::Response response([&now] { return now; }, sink);
    TEST_ASSERT_TRUE(response.write("abc", 3));
    now = kFiveMinutes;
    TEST_ASSERT_FALSE(response.finish());
    TEST_ASSERT_TRUE(response.result() == hs::Result::Abort);
    TEST_ASSERT_EQUAL_STRING("HD", sink.events.c_str());
}

void test_successful_final_chunk_is_not_retracted()
{
    int64_t now = 0;
    FakeSink sink;
    sink.clock = &now;
    hs::Response response([&now] { return now; }, sink);
    TEST_ASSERT_TRUE(response.write("abc", 3));
    now = kFiveMinutes - 1;
    sink.sendDelay = 2;
    TEST_ASSERT_TRUE(response.finish());
    TEST_ASSERT_TRUE(response.result() == hs::Result::Complete);
    TEST_ASSERT_EQUAL_STRING("HDZ", sink.events.c_str());
}
}

extern "C" void run_http_stream_tests()
{
    RUN_TEST(test_expiry_before_first_attempt_returns_timeout);
    RUN_TEST(test_read_that_ends_at_deadline_does_not_send);
    RUN_TEST(test_success_prepares_once_and_terminates_even_when_empty);
    RUN_TEST(test_progress_does_not_extend_deadline_or_allow_success_terminator);
    RUN_TEST(test_source_error_changes_from_error_to_abort_at_first_attempt);
    RUN_TEST(test_first_send_failure_is_abort_for_data_and_empty_streams);
    RUN_TEST(test_header_failure_does_not_commit);
    RUN_TEST(test_expiry_between_last_data_and_finish_is_abort);
    RUN_TEST(test_successful_final_chunk_is_not_retracted);
}

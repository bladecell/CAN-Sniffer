#pragma once

#include <cstddef>
#include <cstdint>

namespace http_stream
{
inline constexpr int64_t kBudgetUs = 5LL * 60 * 1000 * 1000;

enum class Result { Pending, Complete, Timeout, SourceError, HeaderError, Abort };
enum class Read { Data, Done, Failed };

template <class Clock, class Sink>
class Response
{
public:
    Response(Clock clock, Sink& sink) : clock_(clock), sink_(sink), deadline_(clock_() + kBudgetUs) {}

    bool ready()
    {
        if (result_ == Result::Pending && clock_() >= deadline_)
        {
            timedOut_ = true;
            fail(Result::Timeout);
        }
        return result_ == Result::Pending;
    }

    void sourceFailed()
    {
        if (ready()) { fail(Result::SourceError); }
    }

    bool write(const char* data, size_t size) { return send(data, size); }
    bool finish() { return send(nullptr, 0); }
    Result result() const { return result_; }
    bool timedOut() const { return timedOut_; }

private:
    bool send(const char* data, size_t size)
    {
        if (!ready()) { return false; }
        if (!attempted_ && !sink_.prepare())
        {
            result_ = Result::HeaderError;
            return false;
        }
        // A failing send can still have written part of the response.
        attempted_ = true;
        if (!sink_.send(data, size))
        {
            result_ = Result::Abort;
            return false;
        }
        if (size == 0)
        {
            result_ = Result::Complete;
            return true;
        }
        return ready();
    }

    void fail(Result beforeSend) { result_ = attempted_ ? Result::Abort : beforeSend; }

    Clock clock_;
    Sink& sink_;
    const int64_t deadline_;
    Result result_ = Result::Pending;
    bool attempted_ = false;
    bool timedOut_ = false;
};

// The caller chooses when to close its source relative to the final chunk.
template <class Sink, class Source>
bool pump(Sink& sink, Source&& read)
{
    char chunk[1024];
    while (sink.ready())
    {
        size_t size = 0;
        const auto result = read(chunk, sizeof(chunk), size);
        if (!sink.ready()) { return false; }
        if (result == Read::Done) { return true; }
        if (result != Read::Data || size == 0 || size > sizeof(chunk))
        {
            sink.sourceFailed();
            return false;
        }
        if (!sink.write(chunk, size)) { return false; }
    }
    return false;
}
}

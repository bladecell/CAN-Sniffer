#pragma once

// OTA core: the receive loop, progress, single-flight gate and the wire texts. Pure C++ with function-pointer operations,
// so it is host-tested without flash or sockets (test_ota_core.cpp). ota.cpp wires the operations to esp_ota_*, esp_partition_*
// and httpd_req_recv. No allocation: the caller owns the one receive buffer.

#include <atomic>
#include <cstdint>
#include <cstdio>

#include "ota_image.hpp"

namespace ota
{
enum class State : uint8_t { Idle, Receiving, Verifying, Rebooting, Error };

enum class Verdict : uint8_t { Ok, Downgrade, Reject };

// What the app's verify callback gets, before anything is erased.
struct ImageInfo
{
  Target      target;
  const char* project;
  const char* version;  // firmware: app descriptor version; www: bundle version
  uint16_t    chipId;   // firmware only, 0 for www
  uint32_t    size;     // bytes the client announced
  const char* running;  // version of the running firmware
};

struct Policy
{
  size_t      maxFirmware;  // largest accepted firmware body
  size_t      maxWww;       // largest accepted web bundle body (header included)
  uint32_t    idleMs;       // no data for this long: Stall
  uint32_t    totalMs;      // whole upload: Timeout
  const char* project;      // image project_name must equal this
  uint16_t    chipId;       // image chip id must equal this
  const char* runningVersion;
  uint16_t    fwApi;        // the running firmware's API level, for web bundles
};

// All operations return 0 on success. recv: >0 bytes, 0 = nothing within its own time slice, <0 = connection closed or failed.
// fwBegin / wwwBegin: 1 = no partition to write to, anything else non-zero = erase failed. fwEnd: 1 = the image check failed,
// other non-zero = flash failure; it releases the handle itself, so no fwAbort follows. wwwBegin picks the target slot and the
// sequence number; wwwCommit writes that sequence word, the last write of the update.
struct Ops
{
  void* ctx = nullptr;
  int (*recv)(void*, uint8_t*, size_t)                                  = nullptr;
  int64_t (*nowMs)(void*)                                                = nullptr;
  Verdict (*verify)(void*, const ImageInfo&, const char** why)           = nullptr;  // optional
  int (*fwBegin)(void*, size_t imageSize)                                = nullptr;
  int (*fwWrite)(void*, const uint8_t*, size_t)                          = nullptr;
  int (*fwEnd)(void*)                                                    = nullptr;
  void (*fwAbort)(void*)                                                 = nullptr;
  int (*wwwBegin)(void*, size_t totalBytes, uint32_t* seq)               = nullptr;
  int (*wwwWrite)(void*, size_t off, const uint8_t*, size_t)             = nullptr;
  int (*wwwCommit)(void*, uint32_t seq)                                  = nullptr;
  void (*wwwAbort)(void*)                                                = nullptr;
};

struct Result
{
  Err         err;
  const char* why;  // the verify callback's reason (Downgrade / Rejected), else nullptr
};

// Progress read by GET /ota/status from other tasks.
struct Progress
{
  std::atomic<State>    state{State::Idle};
  std::atomic<Target>   target{Target::None};
  std::atomic<uint32_t> bytes{0};
  std::atomic<uint32_t> total{0};
  std::atomic<Err>      error{Err::None};

  void start(Target t, uint32_t announced)
  {
    error  = Err::None;
    bytes  = 0;
    total  = announced;
    target = t;
    state  = State::Receiving;
  }
  void fail(Err e)
  {
    error = e;
    state = State::Error;
  }
};

// One update at a time.
class Gate
{
public:
  bool tryEnter()
  {
    bool expected = false;
    return busy_.compare_exchange_strong(expected, true);
  }
  void leave() { busy_.store(false); }
  bool busy() const { return busy_.load(); }

private:
  std::atomic<bool> busy_{false};
};

constexpr size_t kMinBuffer = kFwHeadBytes;

namespace detail
{
struct Clock
{
  const Ops&    o;
  const Policy& p;
  int64_t       start;
  int64_t       last;
};

inline Err beginRc(int rc) { return rc == 0 ? Err::None : (rc == 1 ? Err::Unavailable : Err::FlashFail); }

// One recv into dst (at most `want` bytes). Returns Err::None with *n > 0, or the reason to give up.
inline Err pull(Clock& c, uint8_t* dst, size_t want, size_t* n)
{
  for (;;)
  {
    const int r   = c.o.recv(c.o.ctx, dst, want);
    const int64_t now = c.o.nowMs(c.o.ctx);
    if (r > 0)
    {
      if (static_cast<size_t>(r) > want) { return Err::FlashFail; }  // a recv that overruns is a bug, never write it
      c.last = now;
      *n     = static_cast<size_t>(r);
      return now - c.start >= static_cast<int64_t>(c.p.totalMs) ? Err::Timeout : Err::None;
    }
    if (r < 0) { return Err::Disconnect; }
    if (now - c.start >= static_cast<int64_t>(c.p.totalMs)) { return Err::Timeout; }
    if (now - c.last >= static_cast<int64_t>(c.p.idleMs)) { return Err::Stall; }
  }
}

inline Result fail(Err e, const char* why = nullptr) { return Result{e, why}; }

inline Result checkVerdict(const Policy& p, const Ops& o, const ImageInfo& info)
{
  (void)p;
  if (o.verify == nullptr) { return fail(Err::None); }
  const char* why = nullptr;
  switch (o.verify(o.ctx, info, &why))
  {
    case Verdict::Ok: return fail(Err::None);
    case Verdict::Downgrade: return fail(Err::Downgrade, why);
    default: return fail(Err::Rejected, why);
  }
}

inline Result run(Target t, uint32_t contentLen, const Policy& p, const Ops& o, uint8_t* buf, size_t cap, Progress& pr)
{
  const bool fw = t == Target::Firmware;
  if (buf == nullptr || cap < kMinBuffer || o.recv == nullptr || o.nowMs == nullptr) { return fail(Err::Unavailable); }
  if (fw ? (o.fwBegin == nullptr || o.fwWrite == nullptr || o.fwEnd == nullptr || o.fwAbort == nullptr)
         : (o.wwwBegin == nullptr || o.wwwWrite == nullptr || o.wwwCommit == nullptr || o.wwwAbort == nullptr))
  {
    return fail(Err::Unavailable);
  }
  if (contentLen == 0) { return fail(Err::BadLength); }
  const size_t headNeed = fw ? kFwHeadBytes : kWebHeaderBytes;
  if (contentLen < headNeed) { return fail(Err::BadImage); }
  if (contentLen > (fw ? p.maxFirmware : p.maxWww)) { return fail(Err::TooLarge); }

  Clock  clk{o, p, o.nowMs(o.ctx), 0};
  clk.last = clk.start;
  size_t got    = 0;
  size_t filled = 0;

  // The head must be complete before anything is erased.
  while (filled < headNeed)
  {
    size_t want = cap - filled;
    if (want > contentLen - got) { want = contentLen - got; }
    size_t n = 0;
    Err    e = pull(clk, buf + filled, want, &n);
    if (e != Err::None) { return fail(e); }
    got += n;
    filled += n;
    pr.bytes = static_cast<uint32_t>(got);
  }

  WebHeader wh{};
  uint32_t  seq = 0;
  if (fw)
  {
    FwInfo info{};
    Err    e = parseFirmwareHead(buf, filled, &info);
    if (e != Err::None) { return fail(e); }
    if (p.project != nullptr && strcmp(info.project, p.project) != 0) { return fail(Err::WrongProject); }
    if (info.chipId != p.chipId) { return fail(Err::WrongChip); }
    Result v = checkVerdict(p, o, ImageInfo{t, info.project, info.version, info.chipId, contentLen, p.runningVersion});
    if (v.err != Err::None) { return v; }
    e = beginRc(o.fwBegin(o.ctx, contentLen));
    if (e != Err::None) { return fail(e); }
    if (o.fwWrite(o.ctx, buf, filled) != 0)
    {
      o.fwAbort(o.ctx);
      return fail(Err::FlashFail);
    }
  }
  else
  {
    Err e = parseWebHeader(buf, filled, &wh);
    if (e != Err::None) { return fail(e); }
    if (p.project != nullptr && strcmp(wh.project, p.project) != 0) { return fail(Err::WrongProject); }
    if (wh.fwApi > p.fwApi) { return fail(Err::Incompatible); }
    if (static_cast<uint64_t>(wh.length) + kWebHeaderBytes != contentLen) { return fail(Err::BadImage); }
    Result v = checkVerdict(p, o, ImageInfo{t, wh.project, wh.version, 0, contentLen, p.runningVersion});
    if (v.err != Err::None) { return v; }
    e = beginRc(o.wwwBegin(o.ctx, contentLen, &seq));
    if (e != Err::None) { return fail(e); }
    // The client's sequence word is never stored: it stays erased until the CRC has been checked.
    wr32(buf + kSeqOffset, kSeqUnset);
    if (o.wwwWrite(o.ctx, 0, buf, filled) != 0)
    {
      o.wwwAbort(o.ctx);
      return fail(Err::FlashFail);
    }
  }

  Crc32 crc;
  if (!fw) { crc.update(buf + kWebHeaderBytes, filled - kWebHeaderBytes); }
  clk.last = o.nowMs(o.ctx);  // the erase above is not a stall
  size_t offset = filled;

  while (got < contentLen)
  {
    size_t want = cap;
    if (want > contentLen - got) { want = contentLen - got; }
    size_t n = 0;
    Err    e = pull(clk, buf, want, &n);
    int    rc = 0;
    if (e == Err::None)
    {
      rc = fw ? o.fwWrite(o.ctx, buf, n) : o.wwwWrite(o.ctx, offset, buf, n);
      if (rc != 0) { e = Err::FlashFail; }
    }
    if (e != Err::None)
    {
      fw ? o.fwAbort(o.ctx) : o.wwwAbort(o.ctx);
      return fail(e);
    }
    if (!fw) { crc.update(buf, n); }
    got += n;
    offset += n;
    pr.bytes = static_cast<uint32_t>(got);
  }

  pr.state = State::Verifying;
  if (fw)
  {
    const int rc = o.fwEnd(o.ctx);
    if (rc != 0) { return fail(rc == 1 ? Err::BadImage : Err::FlashFail); }
    return fail(Err::None);
  }
  if (crc.value() != wh.crc)
  {
    o.wwwAbort(o.ctx);
    return fail(Err::BadCrc);
  }
  if (o.wwwCommit(o.ctx, seq) != 0)
  {
    o.wwwAbort(o.ctx);
    return fail(Err::FlashFail);
  }
  return fail(Err::None);
}
}  // namespace detail

// Receives `contentLen` body bytes of one update through `ops` into the flash target and checks them. Err::None: the new
// image (or bundle) is complete, verified and committed; the caller reboots. Any other result leaves the running firmware and
// the active web slot untouched. `buf` is the single receive buffer (at least kMinBuffer bytes).
inline Result receive(Target t, uint32_t contentLen, const Policy& p, const Ops& o, uint8_t* buf, size_t cap, Progress& pr)
{
  pr.start(t, contentLen);
  const Result r = detail::run(t, contentLen, p, o, buf, cap, pr);
  if (r.err == Err::None)
  {
    pr.state = State::Rebooting;
  }
  else
  {
    pr.fail(r.err);
  }
  return r;
}

// ---------------------------------------------------------------- wire texts

struct Http
{
  int         status;  // 0: nobody to answer
  const char* code;
  const char* reason;
};

inline Http httpFor(Err e)
{
  switch (e)
  {
    case Err::Busy: return {409, "OTA_BUSY", "An update is already running"};
    case Err::Refused: return {409, "OTA_REFUSED", "Update not allowed now"};
    case Err::BadLength: return {400, "BAD_REQUEST", "Content-Length required"};
    case Err::TooLarge: return {413, "TOO_LARGE", "Image too large"};
    case Err::BadImage: return {422, "OTA_BAD_IMAGE", "Not a valid image"};
    case Err::WrongProject: return {422, "OTA_WRONG_PROJECT", "Image is for another project"};
    case Err::WrongChip: return {422, "OTA_WRONG_CHIP", "Image is for another chip"};
    case Err::Downgrade: return {422, "OTA_DOWNGRADE", "Version is older than allowed"};
    case Err::Rejected: return {422, "OTA_REJECTED", "Image rejected"};
    case Err::BadCrc: return {422, "OTA_BAD_CRC", "Bundle checksum mismatch"};
    case Err::Incompatible: return {422, "OTA_INCOMPATIBLE", "Bundle needs newer firmware"};
    case Err::Stall: return {408, "REQUEST_TIMEOUT", "Upload stalled"};
    case Err::Timeout: return {408, "REQUEST_TIMEOUT", "Upload took too long"};
    case Err::FlashFail: return {500, "OTA_FLASH_FAILED", "Flash write failed"};
    case Err::Unavailable: return {503, "OTA_UNAVAILABLE", "Update not available"};
    case Err::NotFound: return {404, "NOT_FOUND", "Not found"};
    case Err::BadContentType: return {415, "BAD_CONTENT_TYPE", "Content-Type must be application/octet-stream"};
    case Err::Disconnect:
    case Err::None:
    default: return {0, nullptr, nullptr};
  }
}

// Code of the last failure for GET /ota/status; nullptr when none.
inline const char* codeOf(Err e) { return httpFor(e).code; }

constexpr size_t kErrorBodyMax = 320;

// {"status":"error","reason":"...","code":"..."} (docs/api.md, Error body). `reasonOverride` replaces the standard reason; it
// is escaped and cut to fit. Returns the length, 0 when `out` cannot hold the body without the reason.
inline size_t errorBody(const Http& h, const char* reasonOverride, char* out, size_t cap)
{
  if (out == nullptr || cap == 0) { return 0; }
  out[0] = '\0';
  if (h.code == nullptr) { return 0; }
  static const char head[] = "{\"status\":\"error\",\"reason\":\"";
  const size_t headLen = sizeof(head) - 1;
  const size_t tailLen = strlen("\",\"code\":\"") + strlen(h.code) + strlen("\"}");
  if (cap < headLen + tailLen + 1) { return 0; }
  memcpy(out, head, headLen);
  size_t      w      = headLen;
  const char* reason = reasonOverride != nullptr && reasonOverride[0] != '\0' ? reasonOverride : h.reason;
  for (const unsigned char* c = reinterpret_cast<const unsigned char*>(reason); c != nullptr && *c != '\0'; ++c)
  {
    char        pair[2] = {0, 0};
    size_t      need    = 1;
    if (*c == '"' || *c == '\\') { pair[0] = '\\'; pair[1] = static_cast<char>(*c); need = 2; }
    else { pair[0] = (*c < 0x20 || *c >= 0x7F) ? (*c < 0x20 ? ' ' : '?') : static_cast<char>(*c); }
    if (w + need + tailLen + 1 > cap) { break; }
    memcpy(out + w, pair, need);
    w += need;
  }
  const int n = snprintf(out + w, cap - w, "\",\"code\":\"%s\"}", h.code);
  if (n < 0 || static_cast<size_t>(n) >= cap - w)
  {
    out[0] = '\0';
    return 0;
  }
  return w + static_cast<size_t>(n);
}

inline const char* stateName(State s)
{
  switch (s)
  {
    case State::Idle: return "idle";
    case State::Receiving: return "receiving";
    case State::Verifying: return "verifying";
    case State::Rebooting: return "rebooting";
    default: return "error";
  }
}

// GET /ota/status body. `webVersion` is emitted only when it is made of version characters, so nothing needs escaping.
// Returns the length, 0 when `out` is too small.
inline size_t statusJson(const Progress& pr, bool pendingVerify, const char* webVersion, char* out, size_t cap)
{
  if (out == nullptr || cap == 0) { return 0; }
  const Target t = pr.target.load();
  const char*  code = codeOf(pr.error.load());
  const bool   showVersion = webVersion != nullptr && versionOk(webVersion) && strlen(webVersion) <= kWebVersionLen;
  const char*  tgt = t == Target::None ? "null" : (t == Target::Firmware ? "\"firmware\"" : "\"www\"");
  const int n = snprintf(out, cap,
                         "{\"state\":\"%s\",\"target\":%s,\"bytes\":%u,\"total\":%u,\"error\":%s%s%s,\"pending_verify\":%s,"
                         "\"web_version\":%s%s%s}",
                         stateName(pr.state.load()), tgt, static_cast<unsigned>(pr.bytes.load()),
                         static_cast<unsigned>(pr.total.load()), code != nullptr ? "\"" : "", code != nullptr ? code : "null",
                         code != nullptr ? "\"" : "", pendingVerify ? "true" : "false", showVersion ? "\"" : "",
                         showVersion ? webVersion : "null", showVersion ? "\"" : "");
  if (n < 0 || static_cast<size_t>(n) >= cap)
  {
    out[0] = '\0';
    return 0;
  }
  return static_cast<size_t>(n);
}

// "application/octet-stream" with optional parameters, case-insensitive.
inline bool contentTypeIsOctet(const char* v)
{
  static const char want[] = "application/octet-stream";
  if (v == nullptr) { return false; }
  size_t i = 0;
  for (; want[i] != '\0'; ++i)
  {
    char c = v[i];
    if (c == '\0') { return false; }
    if (c >= 'A' && c <= 'Z') { c = static_cast<char>(c - 'A' + 'a'); }
    if (c != want[i]) { return false; }
  }
  return v[i] == '\0' || v[i] == ';' || v[i] == ' ';
}

}  // namespace ota

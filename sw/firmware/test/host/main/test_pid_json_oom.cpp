// pidjson::parse must refuse, not abort, when the result would not fit in the free heap (card B8).
#include <string>

#include "json_budget.hpp"
#include "pid_json.hpp"
#include "unity.h"

namespace
{
std::string oneItem(int pid)
{
    return "{\"id\":" + std::to_string(2015) + ",\"mode\":1,\"pid\":" + std::to_string(pid) +
           ",\"length\":2,\"name\":\"n\",\"unit\":\"u\",\"desc\":\"d\",\"formula\":\"A\",\"minV\":null,\"maxV\":null,"
           "\"priority\":1,\"interval\":100,\"color\":0,\"icon\":\"i\"}";
}

pidjson::ParseResult parseWithHeap(size_t freeHeap, std::vector<PIDDefinitionData>& defs)
{
    cJSON* root = cJSON_Parse(("[" + oneItem(12) + "," + oneItem(13) + "]").c_str());
    TEST_ASSERT_NOT_NULL(root);
    const pidjson::ParseResult r = pidjson::parse(root, defs, freeHeap);
    cJSON_Delete(root);
    return r;
}
}  // namespace

static void test_parse_refuses_when_heap_is_below_reserve(void)
{
    std::vector<PIDDefinitionData> defs(1);
    const pidjson::ParseResult     r = parseWithHeap(json_budget::HEAP_RESERVE, defs);
    TEST_ASSERT_FALSE(r.ok);
    TEST_ASSERT_EQUAL_INT(507, r.httpStatus);
    TEST_ASSERT_EQUAL_UINT32(0, defs.size());
}

static void test_parse_accepts_with_enough_heap(void)
{
    std::vector<PIDDefinitionData> defs;
    TEST_ASSERT_TRUE(parseWithHeap(json_budget::HEAP_RESERVE + 64 * 1024, defs).ok);
    TEST_ASSERT_EQUAL_UINT32(2, defs.size());
}

extern "C" void run_pid_json_oom_tests(void)
{
    RUN_TEST(test_parse_refuses_when_heap_is_below_reserve);
    RUN_TEST(test_parse_accepts_with_enough_heap);
}

// No PID is built in: every one, including the former core set (0x04 0x05 0x0C 0x0D 0x0F 0x10), can be changed or
// removed through the data model, and an empty database is valid.
#include <string>
#include <vector>

#include "obd2_data_model.hpp"
#include "pid_json.hpp"
#include "unity.h"

namespace
{
class Model : public OBD2DataModel
{
public:
  using OBD2DataModel::removePidUnguarded;
    Model()
    {
        pidMapMtx        = xSemaphoreCreateMutex();
        subscribers_mtx_ = xSemaphoreCreateMutex();
        vinData.mtx_     = xSemaphoreCreateMutex();
        dtcData.mtx_     = xSemaphoreCreateMutex();
        TEST_ASSERT_EQUAL_INT(ESP_OK, initDef());
    }
    // OBD2::replacePIDDefinitions applies the requested set as is, then swaps the model.
    esp_err_t replace(const std::vector<PIDDefinitionData>& d) { return replacePIDDefinitions(d, {}, {}); }
};

PIDDefinitionData item(uint16_t pid, const char* name, uint8_t mode = 1)
{
    PIDDefinitionData d = {};
    d.id                = 0x7DF;
    d.mode              = mode;
    d.pid               = pid;
    d.len               = mode == 1 ? 2 : 3;
    d.name              = name;
    d.formula           = "A";
    d.updateInterval_ms = 500;
    return d;
}

const uint16_t FORMER_CORE[] = {0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x10};

std::vector<PIDDefinitionData> formerCore(const char* rpmName)
{
    std::vector<PIDDefinitionData> defs;
    for (uint16_t pid : FORMER_CORE)
    {
        defs.push_back(item(pid, pid == 0x0C ? rpmName : "x"));
    }
    return defs;
}

bool has(const std::vector<PIDDefinitionData>& snap, uint16_t pid, PIDDefinitionData* out = nullptr)
{
    for (const auto& d : snap)
    {
        if (d.pid == pid)
        {
            if (out != nullptr)
            {
                *out = d;
            }
            return true;
        }
    }
    return false;
}
}  // namespace

static void test_empty_database_is_valid(void)
{
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace({}));
    std::vector<PIDDefinitionData> snap;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.getDefinitionSnapshot(snap));
    TEST_ASSERT_EQUAL_UINT32(0, snap.size());
    TEST_ASSERT_EQUAL_UINT32(0, m.getPIDDEFSize());
}

static void test_former_core_pid_can_be_changed(void)
{
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace(formerCore("Engine RPM")));
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace(formerCore("Mine")));
    std::vector<PIDDefinitionData> snap;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.getDefinitionSnapshot(snap));
    TEST_ASSERT_EQUAL_UINT32(6, snap.size());
    PIDDefinitionData rpm = {};
    TEST_ASSERT_TRUE(has(snap, 0x0C, &rpm));
    TEST_ASSERT_EQUAL_STRING("Mine", rpm.name.c_str());
}

static void test_former_core_pid_can_be_removed(void)
{
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace(formerCore("Engine RPM")));
    for (uint16_t pid : FORMER_CORE)
    {
        TEST_ASSERT_EQUAL_INT(ESP_OK, m.removePidUnguarded(pid));
    }
    TEST_ASSERT_EQUAL_UINT32(0, m.getPIDDEFSize());
}

static void test_put_omitting_former_core_drops_it(void)
{
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace(formerCore("Engine RPM")));
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace({item(61840, "Custom", 0x22)}));
    std::vector<PIDDefinitionData> snap;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.getDefinitionSnapshot(snap));
    TEST_ASSERT_EQUAL_UINT32(1, snap.size());
    TEST_ASSERT_TRUE(has(snap, 61840));
    TEST_ASSERT_FALSE(has(snap, 0x0C));
}

static void test_former_core_pid_can_change_mode(void)
{
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace({item(0x0C, "x", 0x22)}));
    std::vector<PIDDefinitionData> snap;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.getDefinitionSnapshot(snap));
    PIDDefinitionData d = {};
    TEST_ASSERT_TRUE(has(snap, 0x0C, &d));
    TEST_ASSERT_EQUAL_UINT8(0x22, d.mode);
}

static void test_capacity_256_passes_257_fails(void)
{
    auto custom = [](size_t n)
    {
        std::vector<PIDDefinitionData> defs;
        for (size_t i = 0; i < n; i++)
        {
            defs.push_back(item((uint16_t)(0x1000 + i), "c", 0x22));
        }
        return defs;
    };
    Model m;
    TEST_ASSERT_EQUAL_INT(ESP_OK, m.replace(custom(256)));
    TEST_ASSERT_EQUAL_UINT32(256, m.getPIDDEFSize());
    Model n;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_SIZE, n.replace(custom(257)));
}

extern "C" void run_pid_editable_tests(void)
{
    RUN_TEST(test_empty_database_is_valid);
    RUN_TEST(test_former_core_pid_can_be_changed);
    RUN_TEST(test_former_core_pid_can_be_removed);
    RUN_TEST(test_put_omitting_former_core_drops_it);
    RUN_TEST(test_former_core_pid_can_change_mode);
    RUN_TEST(test_capacity_256_passes_257_fails);
}

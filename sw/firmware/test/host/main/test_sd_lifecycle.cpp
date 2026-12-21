#include "unity.h"
#include "sd_lifecycle_fake.hpp"
#include <string>

// Compile the production lifecycle with fake task, card-detect and FAT effects.
#define stat(...) sd_fake::stat_path(__VA_ARGS__)
#define mkdir(...) sd_fake::mkdir_path(__VA_ARGS__)
#include "../../../components/sd_card/sd_card.cpp"
#undef mkdir
#undef stat

namespace
{
constexpr const char* directories[] = {"/config", "/logs"};
constexpr SDCard::Config config{0, 0, 0, 1, "/fake-sd", 1, 5, false, directories};

struct OtherTask
{
    OtherTask() { sd_fake::task = &sd_fake::task2; }
    ~OtherTask() { sd_fake::task = &sd_fake::task1; }
};

struct Fixture
{
    Fixture()
    {
        sd_fake::tick = 0;
        sd_fake::gate_wait = 0;
        sd_fake::fail_lease_alloc = false;
        sd_fake::present = true;
        sd_fake::mount_result = ESP_OK;
        sd_fake::unmount_result = ESP_OK;
        sd_fake::format_result = ESP_OK;
        sd_fake::config_dir = false;
        sd_fake::logs_dir = false;
    }

    ~Fixture()
    {
        sd_fake::during_format = {};
        sd_fake::during_mkdir = {};
        sd_fake::fail_lease_alloc = false;
    }
};

void init_mount_callback_allows_foreign_operation()
{
    Fixture fixture;
    bool other_task_acquired = false;
    SDCard sd;
    sd.on_mount([&] {
        OtherTask other;
        auto operation = sd.acquire_operation(0, true);
        other_task_acquired = operation.acquired() && sd_fake::config_dir && sd_fake::logs_dir;
    });

    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    TEST_ASSERT_TRUE(other_task_acquired);
}

void format_keeps_io_out_until_ready_and_delivers_events_in_order()
{
    Fixture fixture;
    std::string events;
    SDCard sd;
    sd_fake::mount_result = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    sd_fake::mount_result = ESP_OK;
    auto cannot_acquire = [&] {
        OtherTask other;
        TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, sd.acquire_operation(0, false).status());
    };
    sd_fake::during_mkdir = cannot_acquire;
    sd_fake::during_format = cannot_acquire;

    auto observe = [&](char event) {
        OtherTask other;
        {
            auto operation = sd.acquire_operation(0, true);
            TEST_ASSERT_TRUE(operation.acquired());
            TEST_ASSERT_TRUE(sd_fake::config_dir);
            TEST_ASSERT_TRUE(sd_fake::logs_dir);
        }
        bool admitted = true;
        TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, sd.format_sdcard(1, &admitted));
        TEST_ASSERT_FALSE(admitted);
        events += event;
    };
    sd.on_mount([&] { observe('M'); });
    sd.on_unmount([&] { observe('U'); });

    TEST_ASSERT_EQUAL(ESP_OK, sd.format_sdcard());
    TEST_ASSERT_EQUAL_STRING("MUM", events.c_str());
    sd.on_unmount({});
}

void callbacks_track_only_successful_transitions()
{
    Fixture fixture;
    std::string events;
    SDCard sd;
    sd.on_mount([&] { events += 'M'; });
    sd.on_unmount([&] { events += 'U'; });
    sd_fake::present = false;
    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    bool admitted = false;
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_FOUND, sd.format_sdcard(0, &admitted));
    TEST_ASSERT_TRUE(admitted);
    TEST_ASSERT_EQUAL_STRING("", events.c_str());

    sd_fake::present = true;
    sd.update_card_status();
    TEST_ASSERT_EQUAL(ESP_OK, sd.mount_sdcard());  // no-op
    TEST_ASSERT_EQUAL_STRING("M", events.c_str());

    sd_fake::format_result = ESP_ERR_TIMEOUT;
    admitted = false;
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, sd.format_sdcard(0, &admitted));
    TEST_ASSERT_TRUE(admitted);  // Driver timeout, not the HTTP busy case.
    TEST_ASSERT_EQUAL_STRING("M", events.c_str());

    sd_fake::format_result = ESP_OK;
    sd_fake::unmount_result = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_OK, sd.format_sdcard());  // Legacy remount is a no-op after a failed unmount.
    TEST_ASSERT_EQUAL(ESP_FAIL, sd.deinit());
    TEST_ASSERT_EQUAL_STRING("M", events.c_str());

    sd_fake::unmount_result = ESP_OK;
    sd_fake::during_format = [] { sd_fake::mount_result = ESP_FAIL; };
    TEST_ASSERT_EQUAL(ESP_FAIL, sd.format_sdcard());
    TEST_ASSERT_EQUAL(ESP_OK, sd.unmount_sdcard());  // no-op
    TEST_ASSERT_EQUAL_STRING("MU", events.c_str());
}

void lifecycle_respects_bounded_waits_and_refuses_nested_entry()
{
    Fixture fixture;
    SDCard sd;
    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    auto operation = sd.acquire_operation(0, true);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, sd.unmount_sdcard());
    {
        OtherTask other;
        sd_fake::gate_wait = 30;
        TickType_t start = sd_fake::tick;
        TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, sd.deinit());
        TEST_ASSERT_EQUAL(5000, sd_fake::tick - start);
        start = sd_fake::tick;
        sd.update_card_status();
        TEST_ASSERT_EQUAL(250, sd_fake::tick - start);
        start = sd_fake::tick;
        bool admitted = true;
        TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, sd.format_sdcard(1000, &admitted));
        TEST_ASSERT_FALSE(admitted);
        TEST_ASSERT_EQUAL(1000, sd_fake::tick - start);
        sd_fake::gate_wait = 0;
    }
}

void removal_and_deinit_notify_after_the_lease_is_released()
{
    Fixture fixture;
    unsigned notifications = 0;
    SDCard sd;
    sd.on_unmount([&] {
        TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, sd.mount_sdcard());  // Same-task callback reentry.
        OtherTask other;
        auto operation = sd.acquire_operation(0);
        TEST_ASSERT_TRUE(operation.acquired());
        TEST_ASSERT_FALSE(operation.mounted());
        ++notifications;
    });

    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    sd_fake::present = false;
    sd.update_card_status();
    TEST_ASSERT_EQUAL(1, notifications);
    sd_fake::present = true;
    sd.update_card_status();
    TEST_ASSERT_EQUAL(ESP_OK, sd.deinit());
    TEST_ASSERT_EQUAL(2, notifications);
}

void lease_allocation_failure_is_retryable()
{
    Fixture fixture;
    sd_fake::fail_lease_alloc = true;
    SDCard sd;
    bool admitted = true;
    TEST_ASSERT_EQUAL(ESP_ERR_NO_MEM, sd.init(config));
    TEST_ASSERT_EQUAL(ESP_ERR_NO_MEM, sd.format_sdcard(1000, &admitted));
    TEST_ASSERT_FALSE(admitted);
    sd_fake::fail_lease_alloc = false;
    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
}

void registration_is_kept_while_card_is_unavailable()
{
    Fixture fixture;
    std::string events;
    SDCard sd;
    for (int i = 0; i < sd_health::kTimeoutLimit; ++i)
    {
        sd.report_io(ESP_ERR_TIMEOUT);
    }
    TEST_ASSERT_TRUE(sd.unavailable());
    sd.on_mount([&] { events += 'M'; });
    sd.on_unmount([&] { events += 'U'; });
    TEST_ASSERT_EQUAL(ESP_OK, sd.init(config));
    TEST_ASSERT_EQUAL_STRING("M", events.c_str());
}
}

extern "C" void run_sd_lifecycle_tests()
{
    RUN_TEST(init_mount_callback_allows_foreign_operation);
    RUN_TEST(format_keeps_io_out_until_ready_and_delivers_events_in_order);
    RUN_TEST(callbacks_track_only_successful_transitions);
    RUN_TEST(lifecycle_respects_bounded_waits_and_refuses_nested_entry);
    RUN_TEST(removal_and_deinit_notify_after_the_lease_is_released);
    RUN_TEST(lease_allocation_failure_is_retryable);
    RUN_TEST(registration_is_kept_while_card_is_unavailable);
}

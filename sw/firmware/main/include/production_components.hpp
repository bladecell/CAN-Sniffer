#pragma once

#include "application_components.hpp"
#include "supervisor_registry.hpp"
#include <array>

// The production component table. Header-only so host tests can register it with the real Registry and Core; the
// callbacks are only addressed here, so a host build supplies stubs for them.
namespace production_components
{
inline std::array<supervisor::Descriptor, 9> descriptors()
{
    using namespace supervisor;
    std::array<Descriptor, 9> table{{
        {Id::POWER_MANAGEMENT, "POWER_MANAGEMENT", application_components::setupPowerManagement, nullptr, nullptr, true,
         Participation::RETAINED, Role::POWER_MANAGEMENT, 1},
        {Id::FLASH_FILESYSTEM, "FLASH_FILESYSTEM", application_components::setupFlashFilesystem, nullptr, nullptr, true,
         Participation::RETAINED, Role::FLASH_FILESYSTEM, 2},
        {Id::SD_CARD, "SD_CARD", application_components::setupSdCard, application_components::stopSdCard, nullptr,
         false, Participation::NORMAL, Role::SD_CARD, 3, 4},
        {Id::BATTERY, "BATTERY", application_components::setupBattery, application_components::stopBattery, nullptr,
         false, Participation::BATTERY, Role::BATTERY, 4},
        {Id::CAN, "CAN", application_components::setupCan, application_components::stopCan, nullptr, false,
         Participation::PROBE, Role::CAN, 5, 3},
        {Id::OBD,
         "OBD",
         application_components::setupObd,
         application_components::stopObd,
         nullptr,
         false,
         Participation::NORMAL,
         Role::OBD,
         6,
         1,
         {{{Id::CAN}, {Id::SD_CARD}}},
         2,
         true},
        {Id::WIFI, "WIFI", application_components::setupWifi, application_components::stopWifi, nullptr, false,
         Participation::NORMAL, Role::WIFI, 7, 2, {}, 0, false},
        {Id::WEBSERVER,
         "WEBSERVER",
         application_components::setupWebserver,
         application_components::stopWebserver,
         nullptr,
         false,
         Participation::NORMAL,
         Role::WEBSERVER,
         8,
         0,
         {{{Id::OBD}, {Id::WIFI}, {Id::FLASH_FILESYSTEM}, {Id::SD_CARD}}},
         4,
         false},
        // Application component (ID 9+, no legacy role). Stops before OBD and SD, which it consumes.
        {static_cast<Id>(9), "RECORDER", application_components::setupRecorder, application_components::stopRecorder,
         nullptr, false, Participation::NORMAL, Role::NONE, 9, 0, {{{Id::SD_CARD}, {Id::OBD, true}}}, 2, false},
    }};
    // Own bounded waits of about 5 s or more: SD deinit lease 5 s, OBD stop 5 s, web server worker drain, recorder trigger 6 s
    // plus writer stop 5 s. A hang beyond those caps is not possible there; everything else stays watched.
    for (auto& d : table)
    {
        d.longWait = d.id == Id::SD_CARD || d.id == Id::OBD || d.id == Id::WEBSERVER || d.id == static_cast<Id>(9);
    }
    return table;
}
}  // namespace production_components

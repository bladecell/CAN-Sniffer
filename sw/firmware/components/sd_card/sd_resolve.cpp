// Name lookup through FatFS: kept out of sd_card.cpp so the host lifecycle test needs no FatFS headers.
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "sd_card.hpp"
#include "ff.h"
#include "diskio_sdmmc.h"

esp_err_t SDCard::resolve_name(const char* relative_path, char* name, size_t cap)
{
    if (relative_path == nullptr || name == nullptr || cap == 0 || relative_path[0] != '/')
    {
        return ESP_ERR_INVALID_ARG;
    }
    Operation operation = acquire_operation(portMAX_DELAY, true);
    if (!operation)
    {
        return operation.status();
    }
    if (card == nullptr)
    {
        return ESP_ERR_INVALID_STATE;
    }
    // f_stat on an 8.3 alias returns the alias itself, so find the entry by scanning its directory for fname or altname.
    const unsigned pdrv  = static_cast<unsigned>(ff_diskio_get_pdrv_card(card));
    const char*    slash = strrchr(relative_path, '/');
    const char*    leaf  = slash + 1;
    char           path[PATH_MAX];
    if (*leaf == '\0' ||
        snprintf(path, sizeof(path), "%u:%.*s", pdrv, slash == relative_path ? 1 : static_cast<int>(slash - relative_path),
                 relative_path) >= static_cast<int>(sizeof(path)))
    {
        return ESP_ERR_INVALID_ARG;
    }
    FF_DIR dir;
    FRESULT res = f_opendir(&dir, path);
    if (res == FR_NO_FILE || res == FR_NO_PATH)
    {
        return ESP_ERR_NOT_FOUND;
    }
    if (res != FR_OK)
    {
        return ESP_FAIL;
    }
    constexpr unsigned kMaxScan = 4096;  // a bigger directory is "cannot tell", which the guard treats as in use
    FILINFO            info;
    esp_err_t          err = ESP_ERR_NOT_FOUND;
    unsigned           n   = 0;
    for (;; ++n)
    {
        res = f_readdir(&dir, &info);
        if (res != FR_OK || n >= kMaxScan)
        {
            err = ESP_FAIL;
            break;
        }
        if (info.fname[0] == '\0') { break; }  // end of directory
        if (strcasecmp(info.fname, leaf) == 0 || (info.altname[0] != '\0' && strcasecmp(info.altname, leaf) == 0))
        {
            err = snprintf(name, cap, "%s", info.fname) < static_cast<int>(cap) ? ESP_OK : ESP_FAIL;
            break;
        }
    }
    (void)f_closedir(&dir);
    if (err != ESP_ERR_NOT_FOUND) { return err; }
    // No name or alias matched: let FatFS decide (non-ASCII case variants).
    if (snprintf(path, sizeof(path), "%u:%s", pdrv, relative_path) >= static_cast<int>(sizeof(path))) { return ESP_ERR_INVALID_SIZE; }
    res = f_stat(path, &info);
    if (res == FR_NO_FILE || res == FR_NO_PATH) { return ESP_ERR_NOT_FOUND; }
    if (res != FR_OK || snprintf(name, cap, "%s", info.fname) >= static_cast<int>(cap)) { return ESP_FAIL; }
    return ESP_OK;
}

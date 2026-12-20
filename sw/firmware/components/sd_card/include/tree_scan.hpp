#pragma once

// The per-entry loop of GET /sd_card/tree. The path mapping and stat() are parameters so host tests can run it over a
// temp dir and make an entry vanish between readdir and stat.

#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <sys/stat.h>

#include <memory>
#include <new>

#include "cJSON.h"
#include "esp_err.h"
#include "esp_log.h"
#include "tree_limits.hpp"

namespace sd_tree
{
constexpr int         kScanDepthLimit = 10;
constexpr const char* kScanTag        = "SD_CARD";

inline esp_err_t directory_errno_to_error(int error)
{
  switch (error)
  {
  case ENOENT:
  case ENOTDIR:
    return ESP_ERR_NOT_FOUND;
  case ENOMEM:
  case EMFILE:
  case ENFILE:
    return ESP_ERR_NO_MEM;
  default:
    // In particular, do not turn EIO, ENODEV, or descriptor exhaustion
    // into a valid (but incomplete) directory tree.
    return ESP_FAIL;
  }
}

// `level` counts the directories between this one and the requested one (0 = the requested directory).
template <class AbsPath, class StatFn>
inline esp_err_t scanDirectory(const char* relative_path, int level, Budget& budget, cJSON*& tree, AbsPath&& get_absolute_path,
                               StatFn&& stat)
{
    tree = nullptr;

    if (level > kScanDepthLimit)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    struct ScanBuffers
    {
        char full_path[PATH_MAX];
        char next_rel[PATH_MAX];
        char next_full[PATH_MAX];
    };

    std::unique_ptr<ScanBuffers> bufs(new (std::nothrow) ScanBuffers);
    if (!bufs)
    {
        return ESP_ERR_NO_MEM;
    }

    const esp_err_t path_error = get_absolute_path(relative_path, bufs->full_path, sizeof(bufs->full_path));
    if (path_error != ESP_OK)
    {
        return path_error;
    }

    struct stat directory_stat;
    if (stat(bufs->full_path, &directory_stat) != 0)
    {
        const int stat_errno = errno;
        ESP_LOGD("SD_CARD", "Failed to stat directory %s: %s", bufs->full_path, strerror(stat_errno));
        return directory_errno_to_error(stat_errno);
    }

    if (!S_ISDIR(directory_stat.st_mode))
    {
        ESP_LOGD("SD_CARD", "Path is not a directory: %s", bufs->full_path);
        return ESP_ERR_NOT_FOUND;
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        ESP_LOGE(kScanTag, "OOM building directory scan");
        return ESP_ERR_NO_MEM;
    }
    if (cJSON_AddStringToObject(root, "path", (relative_path[0] == '\0') ? "/" : relative_path) == nullptr)
    {
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }

    cJSON* children = cJSON_CreateArray();
    if (children == nullptr)
    {
        cJSON_Delete(root);
        ESP_LOGE(kScanTag, "OOM building directory scan children");
        return ESP_ERR_NO_MEM;
    }
    cJSON_AddItemToObject(root, "children", children);

    DIR* dir = opendir(bufs->full_path);
    if (!dir)
    {
        const int open_errno = errno;
        ESP_LOGD("SD_CARD", "Failed to open directory %s: %s", bufs->full_path, strerror(open_errno));
        cJSON_Delete(root);
        return directory_errno_to_error(open_errno);
    }

    struct dirent* entry;
    int read_errno = 0;
    while (true)
    {
        errno = 0;
        entry = readdir(dir);
        if (entry == nullptr)
        {
            read_errno = errno;
            break;
        }

        if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0)
        {
            continue;
        }

        const Budget::Verdict verdict = budget.next(level);
        if (verdict == Budget::Verdict::Skip)
        {
            continue;
        }
        if (verdict == Budget::Verdict::Stop)
        {
            break;  // limit reached: keep what is already in the tree
        }

        const size_t relative_len = strlen(relative_path);
        const char*  separator = (relative_len > 0 && relative_path[relative_len - 1] == '/') ? "" : "/";
        int next_rel_len = snprintf(bufs->next_rel, sizeof(bufs->next_rel), "%s%s%s", relative_path, separator,
                                    entry->d_name);
        if (next_rel_len < 0 || (size_t)next_rel_len >= sizeof(bufs->next_rel))
        {
            continue;
        }

        if (get_absolute_path(bufs->next_rel, bufs->next_full, sizeof(bufs->next_full)) != ESP_OK)
        {
            continue;
        }

        struct stat st;
        if (stat(bufs->next_full, &st) != 0)
        {
            const int stat_errno = errno;
            ESP_LOGD("SD_CARD", "Failed to stat tree entry %s: %s", bufs->next_full, strerror(stat_errno));
            if (entryVanished(stat_errno))
            {
                continue;  // deleted or rotated away since readdir: list the rest
            }
            closedir(dir);
            cJSON_Delete(root);
            return directory_errno_to_error(stat_errno);
        }

        if (S_ISDIR(st.st_mode))
        {
            cJSON* sub_dir = nullptr;
            if (!budget.mayExpand(level))
            {
                // Listed but not opened: the client asks again with this path to see inside.
                budget.markTruncated();
                sub_dir = cJSON_CreateObject();
                if (sub_dir == nullptr || cJSON_AddStringToObject(sub_dir, "path", bufs->next_rel) == nullptr ||
                    cJSON_AddArrayToObject(sub_dir, "children") == nullptr ||
                    cJSON_AddTrueToObject(sub_dir, "truncated") == nullptr)
                {
                    cJSON_Delete(sub_dir);
                    closedir(dir);
                    cJSON_Delete(root);
                    return ESP_ERR_NO_MEM;
                }
                cJSON_AddItemToArray(children, sub_dir);
                continue;
            }
            esp_err_t err = scanDirectory(bufs->next_rel, level + 1, budget, sub_dir, get_absolute_path, stat);
            if (err == ESP_ERR_NOT_FOUND)
            {
                continue;  // the subdirectory vanished between stat and opendir
            }
            if (err != ESP_OK)
            {
                closedir(dir);
                cJSON_Delete(root);
                return err;
            }
            cJSON_AddItemToArray(children, sub_dir);
        }
        else
        {
            cJSON* file = cJSON_CreateObject();
            if (file == nullptr)
            {
                ESP_LOGE(kScanTag, "OOM building directory scan entry");
                closedir(dir);
                cJSON_Delete(root);
                return ESP_ERR_NO_MEM;
            }
            if (cJSON_AddStringToObject(file, "name", entry->d_name) == nullptr ||
                cJSON_AddStringToObject(file, "type", "file") == nullptr ||
                cJSON_AddNumberToObject(file, "size", (double)st.st_size) == nullptr)
            {
                cJSON_Delete(file);
                closedir(dir);
                cJSON_Delete(root);
                return ESP_ERR_NO_MEM;
            }
            cJSON_AddItemToArray(children, file);
        }
    }

    const int close_result = closedir(dir);
    const int close_errno = errno;

    if (read_errno != 0)
    {
        ESP_LOGD("SD_CARD", "Failed to read directory %s: %s", bufs->full_path, strerror(read_errno));
        cJSON_Delete(root);
        return directory_errno_to_error(read_errno);
    }

    if (close_result != 0)
    {
        ESP_LOGD("SD_CARD", "Failed to close directory %s: %s", bufs->full_path, strerror(close_errno));
        cJSON_Delete(root);
        return directory_errno_to_error(close_errno);
    }

    tree = root;
    return ESP_OK;
}
}  // namespace sd_tree

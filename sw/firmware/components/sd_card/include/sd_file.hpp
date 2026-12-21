#pragma once

#include <cstdio>
#include <utility>

#include "sd_health.hpp"

namespace sd_file
{

template <typename AfterClose>
void closeBefore(FILE*& file, AfterClose afterClose)
{
  FILE* closing = std::exchange(file, nullptr);
  const esp_err_t err = closing == nullptr || std::fclose(closing) == 0 ? ESP_OK : ESP_FAIL;
  afterClose(err);
}

inline esp_err_t read(FILE* file, char* out, size_t cap, size_t& got)
{
  got = std::fread(out, 1, cap, file);
  return std::ferror(file) != 0 ? sd_health::ioError(errno) : ESP_OK;
}

inline esp_err_t flush(FILE* file)
{
  return std::fflush(file) == 0 && std::ferror(file) == 0 ? ESP_OK : ESP_FAIL;
}

}  // namespace sd_file

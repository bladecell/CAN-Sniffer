#pragma once

#include "esp_err.h"

namespace sd_format
{
template <typename IsPresent, typename Mount>
esp_err_t mountForFormat(bool detectConfigured, IsPresent isPresent, Mount mount)
{
  if (detectConfigured && !isPresent()) {
    return ESP_ERR_NOT_FOUND;
  }
  return mount();
}
}  // namespace sd_format

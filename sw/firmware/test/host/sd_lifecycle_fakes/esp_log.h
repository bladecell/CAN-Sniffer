#pragma once

template<typename... Args> inline void sdFakeLog(Args...) {}
#define ESP_LOGD sdFakeLog
#define ESP_LOGE sdFakeLog
#define ESP_LOGI sdFakeLog
#define ESP_LOGW sdFakeLog

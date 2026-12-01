#pragma once
#include <stddef.h>

typedef int nvs_handle_t;
enum { ESP_OK, NVS_READONLY, NVS_READWRITE };
int nvs_open(const char *ns, int mode, nvs_handle_t *handle);
int nvs_get_blob(nvs_handle_t handle, const char *key, void *out, size_t *size);
int nvs_set_blob(nvs_handle_t handle, const char *key, const void *data, size_t size);
int nvs_commit(nvs_handle_t handle);
void nvs_close(nvs_handle_t handle);

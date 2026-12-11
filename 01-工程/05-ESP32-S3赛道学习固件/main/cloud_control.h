#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

void cloud_network_ready(bool ready);
esp_err_t cloud_control_start(void);

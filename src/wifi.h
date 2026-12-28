#pragma once
#include <stdbool.h>

void wifi_start(void);          // start without waiting for a connection
bool wifi_is_connected(void);   // whether there is a connection right now
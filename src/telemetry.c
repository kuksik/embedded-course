#include <stdio.h>
#include <inttypes.h>
#include "lwip/sockets.h"
#include "esp_timer.h"
#include "telemetry.h"
#include "wifi.h"
#include "secrets.h"

#define TELEMETRY_PORT 5005

static int sock = -1;
static struct sockaddr_in ground;

void telemetry_init(void)
{
    printf("telemetry_init \n");
    sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        printf("telemetry: socket error\n");
    }
    ground.sin_family = AF_INET;
    ground.sin_port = htons(TELEMETRY_PORT);
    ground.sin_addr.s_addr = inet_addr(GROUND_IP);
}

void telemetry_send(const state_t *s, const baro_t *b)
{
    static uint32_t seq = 0;
    // Count every packet, even unsent ones, so the ground station sees the gap
    uint32_t n = seq++;

    if (sock < 0 || !wifi_is_connected()) {
        return;
    }

    // JSON null means no valid data
    char alt[16] = "null", press[16] = "null", temp[16] = "null", hum[16] = "null";
    if (b->valid) {
        snprintf(alt,   sizeof(alt),   "%.2f", b->alt_m);
        snprintf(press, sizeof(press), "%.1f", b->pressure_pa);
        snprintf(temp,  sizeof(temp),  "%.1f", b->temp_c);
        snprintf(hum,   sizeof(hum),   "%.1f", b->humidity_pct);
    }

    char msg[256];
    int len = snprintf(msg, sizeof(msg),
        "{\"seq\":%" PRIu32 ",\"ms\":%" PRIu32 ",\"pot_mv\":%d,\"pot_raw\":%d,\"led\":%d,\"failsafe\":%d,\"missed\":%d,"
        "\"heap_free\":%d,\"heap_min\":%d,\"heap_largest\":%d,\"alt\":%s,\"press\":%s,\"temp\":%s,\"hum\":%s}",
        n, (uint32_t)(esp_timer_get_time() / 1000), s->pot_mv, s->pot_raw, s->duty, s->failsafe, s->missed,
        s->heap_free_kb, s->heap_min_kb, s->heap_largest_kb, alt, press, temp, hum);

    // Never block the control loop: if the packet can't be sent now, drop it
    sendto(sock, msg, len, MSG_DONTWAIT,
           (struct sockaddr *)&ground, sizeof(ground));
}
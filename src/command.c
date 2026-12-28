#include <stdio.h>
#include <string.h>
#include "lwip/sockets.h"
#include "esp_timer.h"
#include "command.h"

#define COMMAND_PORT    5006
#define LINK_TIMEOUT_US (2 * 1000 * 1000)

static int sock = -1;
static int64_t last_hb_us = -LINK_TIMEOUT_US;   // no link until the first HB
static bool led_enabled = false;                // safe state at startup

void command_init(void)
{
    printf("command_init \n");
    sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(COMMAND_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    printf("command_done \n");
    if (sock < 0 || bind(sock, (struct sockaddr *)&local, sizeof(local)) < 0) {
        printf("command: socket error\n");
    }
}

bool command_link_ok(void)
{
    return esp_timer_get_time() - last_hb_us < LINK_TIMEOUT_US;
}

bool command_led_enabled(void)
{   
    // printf("led_enabled %i \n", led_enabled);
    return led_enabled;
}

void command_poll(void)
{
    char buf[32];
    int n;

    while ((n = recv(sock, buf, sizeof(buf) - 1, MSG_DONTWAIT)) > 0) {
        buf[n] = '\0';
        // printf("cmd: [%s]\n", buf);     // debug: show every packet

        if (strcmp(buf, "HB") == 0) {
            last_hb_us = esp_timer_get_time();
        } else if (strcmp(buf, "LED 1") == 0) {
            led_enabled = true;
        } else if (strcmp(buf, "LED 0") == 0) {
            led_enabled = false;
        }
    }
    if (n < 0 && errno != EWOULDBLOCK) {
        printf("command: recv errno %d\n", errno);
    } else {
        // printf("led_enabled %i \n", led_enabled);
    }


    // Drop the permission: after the link returns, it must be given again
    if (!command_link_ok()) {
        // printf("!command_link_ok \n");
        led_enabled = false;
    }
}
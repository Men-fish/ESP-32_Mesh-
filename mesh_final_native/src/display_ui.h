#ifndef DISPLAY_UI_H
#define DISPLAY_UI_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
enum { TX_NONE, TX_PENDING, TX_DELIVERED, TX_FAILED, TX_BROADCAST, TX_READ, TX_UNKNOWN };
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
 uint16_t id,from; uint8_t ttl,brightness,neighbors; int8_t power,rssi;
 bool radio,conflict,usb,unread,rx_restored,rx_broadcast; uint32_t rx_at,rx_serial,tx_id;
 uint8_t tx_status; /* 0 none, 1 pending, 2 delivered, 3 failed, 4 broadcast */
 uint8_t history_index,history_count; /* 1 = newest */
 uint32_t inbox_id, sent_id;
 uint16_t sent_to, sent_owner;
 uint8_t sent_status,sent_index,sent_count;
 char sent_text[899];
 char text[899],notice[64];
} display_state_t;
typedef void (*display_command_fn)(const char *);
void display_start(display_command_fn);
void display_update(const display_state_t *);
void display_button(unsigned,unsigned); /* DOWN/UP/OK; short=0,long=1,repeat=2,release=3,press=4 */
void display_test(bool);
bool display_menu_active(void);
uint32_t display_game_state(void); /* diagnostic snapshot: active/pause/over + score */
#ifdef __cplusplus
}
#endif
#endif

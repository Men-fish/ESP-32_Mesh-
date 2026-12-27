#ifndef MESSAGE_STORE_H
#define MESSAGE_STORE_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#define MESSAGE_HISTORY_SIZE 10
typedef struct {
 uint16_t from,len;
 uint32_t id,at;
 int8_t rssi;
 bool unread,restored,broadcast,broadcast_known;
 char text[899];
} message_record_t;
typedef struct {
 message_record_t records[MESSAGE_HISTORY_SIZE];
 unsigned head,count,selected;
} message_store_t;
void message_store_clear(message_store_t *);
bool message_store_add(message_store_t *,uint16_t,uint32_t,uint32_t,int8_t,const uint8_t *,size_t);
message_record_t *message_store_get(message_store_t *,unsigned);
message_record_t *message_store_previous(message_store_t *);
#define MESSAGE_RECORD_BYTES_MAX 922
size_t message_record_encode(const message_record_t *,uint32_t,uint8_t *,size_t);
bool message_record_decode(const uint8_t *,size_t,message_record_t *,uint32_t *);
#endif

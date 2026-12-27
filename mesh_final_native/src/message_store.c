#include "message_store.h"
#include <string.h>
void message_store_clear(message_store_t *s){memset(s,0,sizeof(*s));}
message_record_t *message_store_get(message_store_t *s,unsigned index){
 if(index>=s->count)return NULL;
 return &s->records[(s->head+MESSAGE_HISTORY_SIZE-1-index)%MESSAGE_HISTORY_SIZE];
}
bool message_store_add(message_store_t *s,uint16_t from,uint32_t id,uint32_t at,int8_t rssi,const uint8_t *text,size_t n){
 if(!text||!n||n>898)return false;
 message_record_t *r=&s->records[s->head];
 r->from=from;r->id=id;r->at=at;r->rssi=rssi;r->len=(uint16_t)n;r->unread=true;r->restored=false;r->broadcast=false;r->broadcast_known=true;
 memcpy(r->text,text,n);r->text[n]=0;
 s->head=(s->head+1)%MESSAGE_HISTORY_SIZE;
 if(s->count<MESSAGE_HISTORY_SIZE)s->count++;
 s->selected=0;return true;
}
static void w16(uint8_t *b,uint16_t x){b[0]=(uint8_t)x;b[1]=(uint8_t)(x>>8);}
static void w32(uint8_t *b,uint32_t x){w16(b,(uint16_t)x);w16(b+2,(uint16_t)(x>>16));}
static uint16_t r16(const uint8_t *b){return (uint16_t)(b[0]|(uint16_t)b[1]<<8);}
static uint32_t r32(const uint8_t *b){return r16(b)|(uint32_t)r16(b+2)<<16;}
size_t message_record_encode(const message_record_t *r,uint32_t seq,uint8_t *b,size_t cap){
 if(!r||!b||!r->len||r->len>898||!r->from||r->from==65535||cap<24u+r->len)return 0;
 memset(b,0,24);memcpy(b,"HS02",4);w32(b+4,seq);w16(b+8,r->from);w16(b+10,r->len);
 w32(b+12,r->id);w32(b+16,r->at);b[20]=(uint8_t)r->rssi;b[21]=r->unread?1:0;b[22]=r->broadcast?1:0;
 memcpy(b+24,r->text,r->len);return 24u+r->len;
}
bool message_record_decode(const uint8_t *b,size_t n,message_record_t *r,uint32_t *seq){
 if(!b||!r||!seq||n<24)return false;
 bool legacy=memcmp(b,"HS01",4)==0;
 if(!legacy&&memcmp(b,"HS02",4))return false;
 uint16_t len=r16(b+10),from=r16(b+8);
 if(!len||len>898||n!=24u+len||!from||from==65535||b[21]>1||b[22]>(legacy?0:1)||b[23])return false;
 memset(r,0,sizeof(*r));r->from=from;r->len=len;r->id=r32(b+12);r->at=r32(b+16);r->rssi=(int8_t)b[20];
 r->unread=b[21]!=0;r->restored=true;r->broadcast=!legacy&&b[22]!=0;r->broadcast_known=!legacy;memcpy(r->text,b+24,len);r->text[len]=0;*seq=r32(b+4);return true;
}
message_record_t *message_store_previous(message_store_t *s){
 if(!s->count)return NULL;
 s->selected=(s->selected+1)%s->count;
 message_record_t *r=message_store_get(s,s->selected);r->unread=false;return r;
}

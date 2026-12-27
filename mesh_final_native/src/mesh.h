#ifndef MESH_H
#define MESH_H
#include "proto.h"
typedef bool (*mesh_tx_fn)(void *,const uint8_t *,size_t);
typedef void (*mesh_event_fn)(void *,const char *,uint16_t,uint32_t,const uint8_t *,size_t,int8_t);
typedef uint32_t (*mesh_random_fn)(void *);
typedef struct { bool used; uint16_t id; int8_t rssi; uint32_t last; } mesh_node_t;
typedef struct { bool used; uint16_t src; uint32_t id,ack_at; } delivered_t;
typedef struct { bool used; uint32_t due; uint8_t bytes[PKT_HDR_LEN+FRAG_PAYLOAD_MAX],len; } pending_t;
typedef struct { uint16_t dst,len; uint32_t id; uint8_t text[MSG_TEXT_MAX]; } outgoing_t;
typedef struct {
    uint16_t id; uint8_t ttl; bool conflict,debug,usb;
    uint32_t seq,hello_at,now,rx_ok,rx_bad,rx_dup,tx_frames,fwd_drop;
    uint32_t rx_own,fwd_sched,fwd_cancel,reasm_timeout,reasm_reject,ack_late;
    dup_cache_t dup; reasm_t reasm; mesh_node_t nodes[16];
    delivered_t delivered[10]; unsigned delivered_head;
    pending_t pending[8]; outgoing_t queue[4],current;
    unsigned head,count; bool active,waiting; uint8_t frag,attempt;
    uint32_t next_frag,ack_deadline;
    bool async_tx,last_queued;
    unsigned dropacks;
    mesh_tx_fn tx; mesh_event_fn event; mesh_random_fn random; void *ctx;
} mesh_t;
void mesh_init(mesh_t *,uint16_t,uint32_t,uint32_t,mesh_tx_fn,mesh_event_fn,mesh_random_fn,void *);
bool mesh_send(mesh_t *,uint16_t,const uint8_t *,size_t,uint32_t *);
bool mesh_send_id(mesh_t *,uint16_t,const uint8_t *,size_t,uint32_t);
bool mesh_read_receipt(mesh_t *,uint16_t,uint32_t);
void mesh_remember_delivery(mesh_t *,uint16_t,uint32_t,uint32_t);
void mesh_rx(mesh_t *,const uint8_t *,size_t,int8_t,uint32_t);
void mesh_tick(mesh_t *,uint32_t);
void mesh_tx_complete(mesh_t *,const uint8_t *,size_t,bool,uint32_t);
#endif

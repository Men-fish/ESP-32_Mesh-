#ifndef MESH_PROTO_H
#define MESH_PROTO_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define PROTO_VERSION 1
#define PKT_HDR_LEN 14
#define FRAG_PAYLOAD_MAX 102
#define FRAG_CNT_MAX 9
#define MSG_TEXT_MAX 898
#define ADDR_BROADCAST UINT16_MAX
typedef enum { PKT_DATA=1, PKT_ACK, PKT_HELLO, PKT_PING, PKT_READ, PKT_READ_ACK } pkt_type_t;
typedef enum { PE_OK, PE_SHORT, PE_VERSION, PE_TYPE, PE_LEN, PE_FRAG, PE_TTL, PE_ADDR } pkt_err_t;
typedef struct {
    uint8_t version, type;
    uint16_t src, dst;
    uint32_t msg_id;
    uint8_t frag_idx, frag_cnt, ttl, len;
    const uint8_t *payload;
} pkt_t;
/* Decode borrows the input buffer; encode never serializes native struct padding. */
pkt_err_t pkt_decode(const uint8_t *in, size_t len, pkt_t *out);
size_t pkt_encode(const pkt_t *p, uint8_t *out, size_t cap);
typedef struct { bool used; uint8_t type, frag; uint16_t src; uint32_t id, at; } dup_entry_t;
typedef struct { dup_entry_t entries[32]; unsigned head; } dup_cache_t;
bool dup_seen(const dup_cache_t *c, const pkt_t *p, uint32_t now);
void dup_add(dup_cache_t *c, const pkt_t *p, uint32_t now);
typedef struct {
    bool used;
    uint16_t src, dst, bitmap, total_len;
    uint32_t id, last_ms;
    uint8_t frag_cnt, last_len;
    uint8_t buf[FRAG_PAYLOAD_MAX * FRAG_CNT_MAX];
} reasm_slot_t;
typedef struct { reasm_slot_t slots[3]; } reasm_t;
typedef enum { RA_PARTIAL, RA_COMPLETE, RA_REJECT } reasm_res_t;
reasm_res_t reasm_put(reasm_t *r, const pkt_t *p, uint32_t now, const reasm_slot_t **done);
void reasm_release(reasm_t *r, const reasm_slot_t *s);
unsigned reasm_expire(reasm_t *r, uint32_t now);
#endif

#include "proto.h"
#include <string.h>
static uint16_t u16(const uint8_t *b) { return (uint16_t)(b[0] | (uint16_t)b[1]<<8); }
static uint32_t u32(const uint8_t *b) { return (uint32_t)u16(b) | (uint32_t)u16(b+2)<<16; }
static void w16(uint8_t *b, uint16_t v) { b[0]=(uint8_t)v; b[1]=(uint8_t)(v>>8); }
static void w32(uint8_t *b, uint32_t v) { w16(b,(uint16_t)v); w16(b+2,(uint16_t)(v>>16)); }
static pkt_err_t validate(const pkt_t *p) {
    if (p->version!=PROTO_VERSION) return PE_VERSION;
    if (p->type<PKT_DATA || p->type>PKT_READ_ACK) return PE_TYPE;
    if (p->len>FRAG_PAYLOAD_MAX || (p->len && !p->payload)) return PE_LEN;
    if (!p->frag_cnt || p->frag_cnt>FRAG_CNT_MAX || p->frag_idx>=p->frag_cnt) return PE_FRAG;
    if (!p->ttl || p->ttl>15) return PE_TTL;
    if (!p->src || p->src==ADDR_BROADCAST || !p->dst) return PE_ADDR;
    if (p->type!=PKT_DATA && p->type!=PKT_PING && (p->frag_cnt!=1 || p->frag_idx)) return PE_FRAG;
    if (p->type>=PKT_READ && (p->len || p->dst==ADDR_BROADCAST)) return PE_LEN;
    return PE_OK;
}
pkt_err_t pkt_decode(const uint8_t *in, size_t len, pkt_t *out) {
    if (!in || !out || len<PKT_HDR_LEN) return PE_SHORT;
    pkt_t p={.version=in[0],.type=in[1],.src=u16(in+2),.dst=u16(in+4),
        .msg_id=u32(in+6),.frag_idx=in[10],.frag_cnt=in[11],.ttl=in[12],.len=in[13],.payload=in+14};
    if (p.version!=PROTO_VERSION) return PE_VERSION;
    if (p.type<PKT_DATA || p.type>PKT_READ_ACK) return PE_TYPE;
    if (len!=PKT_HDR_LEN+(size_t)p.len) return PE_LEN;
    pkt_err_t e=validate(&p);
    if (e==PE_OK) *out=p;
    return e;
}
size_t pkt_encode(const pkt_t *p, uint8_t *out, size_t cap) {
    if (!p || !out || validate(p)!=PE_OK || cap<PKT_HDR_LEN+(size_t)p->len) return 0;
    out[0]=p->version; out[1]=p->type; w16(out+2,p->src); w16(out+4,p->dst); w32(out+6,p->msg_id);
    out[10]=p->frag_idx; out[11]=p->frag_cnt; out[12]=p->ttl; out[13]=p->len;
    if (p->len) memcpy(out+14,p->payload,p->len);
    return PKT_HDR_LEN+p->len;
}

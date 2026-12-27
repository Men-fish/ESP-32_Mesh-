#include "proto.h"
#include <string.h>
unsigned reasm_expire(reasm_t *r, uint32_t now) {
    unsigned n=0;
    for (unsigned i=0;i<3;i++) if (r->slots[i].used && (uint32_t)(now-r->slots[i].last_ms)>=5000) {
        r->slots[i].used=false; n++;
    }
    return n;
}
void reasm_release(reasm_t *r, const reasm_slot_t *s) {
    for (unsigned i=0;i<3;i++) if (&r->slots[i]==s) r->slots[i].used=false;
}
reasm_res_t reasm_put(reasm_t *r, const pkt_t *p, uint32_t now, const reasm_slot_t **done) {
    if (done) *done=NULL;
    if (!done || !p || p->type!=PKT_DATA || !p->frag_cnt || p->frag_cnt>FRAG_CNT_MAX ||
        p->frag_idx>=p->frag_cnt || !p->len || p->len>FRAG_PAYLOAD_MAX || !p->payload ||
        (p->frag_idx+1<p->frag_cnt && p->len!=FRAG_PAYLOAD_MAX) ||
        (p->frag_idx+1==p->frag_cnt && (p->frag_cnt-1)*FRAG_PAYLOAD_MAX+p->len>MSG_TEXT_MAX)) return RA_REJECT;
    reasm_expire(r,now);
    reasm_slot_t *s=NULL,*free_slot=NULL,*oldest=&r->slots[0];
    for (unsigned i=0;i<3;i++) {
        reasm_slot_t *q=&r->slots[i];
        if (q->used && q->src==p->src && q->id==p->msg_id) s=q;
        if (!q->used) free_slot=q;
        if ((uint32_t)(now-q->last_ms)>(uint32_t)(now-oldest->last_ms)) oldest=q;
    }
    if (!s) {
        s=free_slot?free_slot:oldest; memset(s,0,sizeof(*s));
        s->used=true; s->src=p->src; s->dst=p->dst; s->id=p->msg_id; s->frag_cnt=p->frag_cnt;
    }
    if (s->frag_cnt!=p->frag_cnt || s->dst!=p->dst) return RA_REJECT;
    uint16_t bit=(uint16_t)(1u<<p->frag_idx);
    if (!(s->bitmap&bit)) {
        memcpy(s->buf+p->frag_idx*FRAG_PAYLOAD_MAX,p->payload,p->len);
        s->bitmap|=bit; s->last_ms=now;
        if (p->frag_idx+1==p->frag_cnt) s->last_len=p->len;
    }
    if (s->bitmap!=(1u<<s->frag_cnt)-1) return RA_PARTIAL;
    s->total_len=(uint16_t)((s->frag_cnt-1)*FRAG_PAYLOAD_MAX+s->last_len); *done=s;
    return RA_COMPLETE;
}

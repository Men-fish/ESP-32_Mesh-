#include "mesh.h"
#include <string.h>
static bool due(uint32_t now,uint32_t at) { return (int32_t)(now-at)>=0; }
static uint32_t rnd(mesh_t *m,unsigned n) { return m->random(m->ctx)%n; }
static void evt(mesh_t *m,const char *s,uint16_t src,uint32_t id,const uint8_t *b,size_t n,int8_t rssi) {
    m->event(m->ctx,s,src,id,b,n,rssi);
}
static bool emit(mesh_t *m,pkt_t *p) {
    uint8_t b[PKT_HDR_LEN+FRAG_PAYLOAD_MAX]; size_t n=pkt_encode(p,b,sizeof(b));
    if (!n || !m->tx(m->ctx,b,n)) return false;
    m->tx_frames++; return true;
}
static pkt_t packet(mesh_t *m,uint8_t type,uint16_t dst,uint32_t id) {
    pkt_t p={.version=PROTO_VERSION,.type=type,.src=m->id,.dst=dst,.msg_id=id,.frag_cnt=1,.ttl=m->ttl}; return p;
}
static bool ack(mesh_t *m,uint16_t dst,uint32_t id) {
    if (m->dropacks) { m->dropacks--; return false; }
    pkt_t a=packet(m,PKT_ACK,dst,id); return emit(m,&a);
}
void mesh_init(mesh_t *m,uint16_t id,uint32_t seed,uint32_t now,mesh_tx_fn tx,mesh_event_fn event,mesh_random_fn random,void *ctx) {
    memset(m,0,sizeof(*m)); m->id=id; m->seq=seed; m->ttl=6;
    m->tx=tx; m->event=event; m->random=random; m->ctx=ctx; m->hello_at=now+500+rnd(m,1001);
}
bool mesh_send(mesh_t *m,uint16_t dst,const uint8_t *text,size_t len,uint32_t *id) {
    *id=++m->seq;
    return mesh_send_id(m,dst,text,len,*id);
}
bool mesh_send_id(mesh_t *m,uint16_t dst,const uint8_t *text,size_t len,uint32_t id) {
    if (!dst || dst==m->id || !len || len>MSG_TEXT_MAX || m->count==4) return false;
    outgoing_t *o=&m->queue[(m->head+m->count)%4];
    o->dst=dst; o->len=(uint16_t)len; o->id=id; memcpy(o->text,text,len);
    m->count++; return true;
}
bool mesh_read_receipt(mesh_t *m,uint16_t dst,uint32_t id) {
    pkt_t p=packet(m,PKT_READ,dst,id);
    return emit(m,&p);
}
void mesh_remember_delivery(mesh_t *m,uint16_t src,uint32_t id,uint32_t now) {
    m->delivered[m->delivered_head]=(delivered_t){true,src,id,now};
    m->delivered_head=(m->delivered_head+1)%10;
}
static bool same(const pkt_t *a,const pkt_t *b) { return a->type==b->type && a->src==b->src && a->msg_id==b->msg_id && a->frag_idx==b->frag_idx; }
void mesh_rx(mesh_t *m,const uint8_t *b,size_t n,int8_t rssi,uint32_t now) {
    m->now=now; pkt_t p;
    if (pkt_decode(b,n,&p)!=PE_OK) { m->rx_bad++; return; }
    m->rx_ok++;
    if (p.src==m->id) {
        m->rx_own++;
        if (p.type==PKT_HELLO) { m->conflict=true; evt(m,"ID_CONFLICT",p.src,0,NULL,0,rssi); }
        return;
    }
    if (p.type==PKT_HELLO) {
        if (p.dst!=ADDR_BROADCAST || p.ttl!=1 || p.len!=3) { m->rx_bad++; return; }
        mesh_node_t *slot=NULL,*old=&m->nodes[0];
        for (unsigned i=0;i<16;i++) {
            mesh_node_t *q=&m->nodes[i];
            if (q->used && q->id==p.src) { slot=q; break; }
            if (!q->used) slot=q;
            if ((uint32_t)(now-q->last)>(uint32_t)(now-old->last)) old=q;
        }
        if (!slot) slot=old;
        int8_t avg=slot->used && slot->id==p.src?(int8_t)((3*(int)slot->rssi+rssi)/4):rssi;
        *slot=(mesh_node_t){true,p.src,avg,now}; return;
    }
    if (p.type==PKT_PING) return; /* Undefined by design document. */
    if (p.type==PKT_ACK && (p.len || p.dst==ADDR_BROADCAST)) { m->rx_bad++; return; }
    /* Delivered lookup precedes short-lived duplicate lookup: retries after 2.5s must not redisplay. */
    if (p.type==PKT_DATA && p.dst==m->id) {
        for (unsigned i=0;i<10;i++) {
            delivered_t *d=&m->delivered[i];
            if (d->used && d->src==p.src && d->id==p.msg_id) {
                if ((uint32_t)(now-d->ack_at)>=500 && ack(m,p.src,p.msg_id)) d->ack_at=now;
                return;
            }
        }
    }
    if (p.dst==m->id && p.type==PKT_READ) {
        evt(m,"READ",p.src,p.msg_id,NULL,0,rssi);
        pkt_t response=packet(m,PKT_READ_ACK,p.src,p.msg_id);
        emit(m,&response);
        return;
    }
    if (p.dst==m->id && p.type==PKT_READ_ACK) {
        evt(m,"READ_ACK",p.src,p.msg_id,NULL,0,rssi);
        return;
    }
    if (dup_seen(&m->dup,&p,now)) {
        m->rx_dup++;
        for (unsigned i=0;i<8;i++) if (m->pending[i].used) {
            pkt_t q; if (pkt_decode(m->pending[i].bytes,m->pending[i].len,&q)==PE_OK && same(&p,&q)) {m->pending[i].used=false;m->fwd_cancel++;}
        }
        return;
    }
    dup_add(&m->dup,&p,now);
    if (p.type==PKT_ACK && p.dst==m->id) {
        if (m->active && p.src==m->current.dst && p.msg_id==m->current.id) {
            evt(m,"DELIVERED",p.src,p.msg_id,NULL,0,rssi); m->active=false;
        }else {m->ack_late++;evt(m,"LATE_ACK",p.src,p.msg_id,NULL,0,rssi);}
        return;
    }
    if (p.type==PKT_DATA && (p.dst==m->id || p.dst==ADDR_BROADCAST)) {
        const reasm_slot_t *s;
        reasm_res_t result=reasm_put(&m->reasm,&p,now,&s);
        if(result==RA_REJECT)m->reasm_reject++;
        if (result==RA_COMPLETE) {
            evt(m,p.dst==ADDR_BROADCAST?"RX BCAST":"RX",p.src,p.msg_id,s->buf,s->total_len,rssi);
            if (p.dst==m->id) {
                mesh_remember_delivery(m,p.src,p.msg_id,now); ack(m,p.src,p.msg_id);
            }
            reasm_release(&m->reasm,s);
        }
        if (p.dst==m->id || result==RA_REJECT) return;
    }
    if (p.ttl<=1) return;
    for (unsigned i=0;i<8;i++) if (!m->pending[i].used) {
        pending_t *s=&m->pending[i]; p.ttl--; s->len=(uint8_t)pkt_encode(&p,s->bytes,sizeof(s->bytes));
        s->due=now+10+rnd(m,41); s->used=true; m->fwd_sched++;return;
    }
    m->fwd_drop++;
}
void mesh_tick(mesh_t *m,uint32_t now) {
    m->now=now; m->reasm_timeout+=reasm_expire(&m->reasm,now);
    for (unsigned i=0;i<16;i++) if (m->nodes[i].used && (uint32_t)(now-m->nodes[i].last)>=30000) m->nodes[i].used=false;
    for (unsigned i=0;i<8;i++) {
        pending_t *s=&m->pending[i];
        if (s->used && due(now,s->due) && m->tx(m->ctx,s->bytes,s->len)) {
            s->used=false; m->tx_frames++;
            if (!m->async_tx) evt(m,"RELAY",0,0,NULL,0,0);
        }
    }
    if (due(now,m->hello_at)) {
        uint8_t data[]={1,0,m->usb?1:0}; pkt_t p=packet(m,PKT_HELLO,ADDR_BROADCAST,++m->seq);
        p.ttl=1; p.len=3; p.payload=data;
        if (emit(m,&p)) m->hello_at=now+10000+rnd(m,501);
    }
    if (!m->active && m->count) {
        m->current=m->queue[m->head]; m->head=(m->head+1)%4; m->count--;
        m->active=true; m->waiting=false; m->last_queued=false; m->frag=0; m->attempt=1; m->next_frag=now;
    }
    if (!m->active || m->last_queued) return;
    if (m->waiting) {
        if (!due(now,m->ack_deadline)) return;
        if (m->attempt==3) { evt(m,"DELIVERY_FAILED",m->current.dst,m->current.id,NULL,0,0); m->active=false; return; }
        m->attempt++; m->frag=0; m->waiting=false; m->next_frag=now;
    }
    if (!due(now,m->next_frag)) return;
    outgoing_t *o=&m->current; pkt_t p=packet(m,PKT_DATA,o->dst,o->id);
    p.frag_cnt=(uint8_t)((o->len+FRAG_PAYLOAD_MAX-1)/FRAG_PAYLOAD_MAX); p.frag_idx=m->frag;
    size_t offset=m->frag*FRAG_PAYLOAD_MAX; p.len=(uint8_t)(o->len-offset>FRAG_PAYLOAD_MAX?FRAG_PAYLOAD_MAX:o->len-offset); p.payload=o->text+offset;
    if (!emit(m,&p)) return;
    m->frag++; m->next_frag=now+15;
    if (m->frag==p.frag_cnt) {
        if (m->async_tx) { m->last_queued=true; return; }
        if (o->dst==ADDR_BROADCAST) { evt(m,"BROADCAST_SENT",o->dst,o->id,NULL,0,0); m->active=false; }
        else { m->waiting=true; m->ack_deadline=now+2500+rnd(m,501); }
    }
}
void mesh_tx_complete(mesh_t *m,const uint8_t *b,size_t n,bool success,uint32_t now) {
    pkt_t p; if (pkt_decode(b,n,&p)!=PE_OK) return;
    if (success && p.src!=m->id) evt(m,"RELAY",0,0,NULL,0,0);
    if (!m->active || !m->last_queued || p.type!=PKT_DATA || p.src!=m->id ||
        p.msg_id!=m->current.id || p.frag_idx+1!=p.frag_cnt) return;
    m->last_queued=false;
    if (p.dst==ADDR_BROADCAST) {
        evt(m,success?"BROADCAST_SENT":"DELIVERY_FAILED",p.dst,p.msg_id,NULL,0,0); m->active=false;
    } else { m->waiting=true; m->ack_deadline=now+(success?2500+rnd(m,501):0); }
}

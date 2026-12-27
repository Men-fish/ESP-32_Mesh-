#include "proto.h"
bool dup_seen(const dup_cache_t *c, const pkt_t *p, uint32_t now) {
    for (unsigned i=0;i<32;i++) {
        const dup_entry_t *e=&c->entries[i];
        if (e->used && (uint32_t)(now-e->at)<1500 && e->type==p->type &&
            e->src==p->src && e->id==p->msg_id && e->frag==p->frag_idx) return true;
    }
    return false;
}
void dup_add(dup_cache_t *c, const pkt_t *p, uint32_t now) {
    c->entries[c->head]=(dup_entry_t){true,p->type,p->frag_idx,p->src,p->msg_id,now};
    c->head=(c->head+1)%32;
}

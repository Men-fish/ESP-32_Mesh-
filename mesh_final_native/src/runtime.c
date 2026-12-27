#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <errno.h>
#include "board_config.h"
#include "display_ui.h"
#include "message_store.h"
#include "mesh.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_ieee802154.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_partition.h"
#include "esp_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "nvs_flash.h"
#include "nvs.h"
#define VERSION "1.4.1"
#define DISPLAY_INFO "ST7789_240x240 ROTATION=180 BL_PIN=18"
typedef struct { uint8_t len; int8_t rssi; uint8_t data[116]; } rx_t;
typedef struct { char text[1024]; } cmd_t;
typedef struct { char text[2048]; } out_t;
typedef struct { uint8_t data[116],len; } tx_t;
static QueueHandle_t rxq,cmdq,outq;
static mesh_t mesh;
static tx_t txq[8]; static unsigned head,count,retries;
static uint8_t wire[128],sequence;
static bool busy,radio_ok,nvs_ok; static int txresult;
static uint32_t retry_at,overflow,output_drop,tx_fail,msg_until,relay_until;
static unsigned status_mode;
static uint32_t tx_ok,tx_drop;
static uint16_t node_id; static uint8_t ttl=6; static int8_t power=20; static nvs_handle_t nvs;
static uint8_t brightness=80;
static uint16_t latest_tx_peer;
static display_state_t screen;
static message_store_t history;
static nvs_handle_t history_nvs;
static bool history_nvs_ok;
static uint32_t history_seq,history_save_errors,history_bad_records;
static unsigned history_slot;
static uint32_t inbox_seq[10],receipt_due[10];
static unsigned inbox_slot[10];
static bool receipt_pending[10];
typedef struct {
    uint32_t magic, revision, order, id;
    uint16_t owner, dst, len;
    uint8_t status;
    char text[MSG_TEXT_MAX+1];
    uint32_t crc;
} sent_record_t;
static sent_record_t sent[10];
static const esp_partition_t *sent_partition;
static uint32_t sent_order;
static unsigned sent_selected;

/* The release partition table reserves spiffs, which this firmware does not mount.
 * Each history slot uses two sectors so a replacement survives interrupted writes. */
enum { SENT_MAGIC=0x534E5431, SENT_SECTOR=4096 };
static uint32_t sent_crc(const sent_record_t *r) {
    return esp_crc32_le(0,(const uint8_t *)r,offsetof(sent_record_t,crc));
}
static size_t sent_offset(unsigned slot,unsigned bank) {
    return (slot*2+bank)*SENT_SECTOR;
}
static bool newer(uint32_t a,uint32_t b) {return (int32_t)(a-b)>0;}
static bool save_sent(unsigned slot,sent_record_t *r) {
    r->magic=SENT_MAGIC;
    r->revision=sent[slot].revision+1;
    r->crc=sent_crc(r);
    size_t offset=sent_offset(slot,r->revision&1);
    if(!sent_partition || esp_partition_erase_range(sent_partition,offset,SENT_SECTOR)!=ESP_OK ||
       esp_partition_write(sent_partition,offset,r,sizeof(*r))!=ESP_OK) return false;
    sent[slot]=*r;
    return true;
}
static void restore_sent(void) {
    sent_partition=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,ESP_PARTITION_SUBTYPE_DATA_SPIFFS,"spiffs");
    if(!sent_partition || sent_partition->size<20*SENT_SECTOR){sent_partition=NULL;return;}
    bool found=false;
    for(unsigned slot=0;slot<10;slot++){
        for(unsigned bank=0;bank<2;bank++){
            sent_record_t r;
            if(esp_partition_read(sent_partition,sent_offset(slot,bank),&r,sizeof(r))!=ESP_OK ||
               r.magic!=SENT_MAGIC || !r.owner || !r.dst || !r.len || r.len>MSG_TEXT_MAX ||
               r.text[r.len]!=0 || r.status<TX_PENDING || r.status>TX_UNKNOWN || r.crc!=sent_crc(&r))continue;
            if(!sent[slot].magic || newer(r.revision,sent[slot].revision))sent[slot]=r;
        }
        if(sent[slot].magic){
            if(!found||newer(sent[slot].order,sent_order))sent_order=sent[slot].order;
            found=true;
            if(sent[slot].status==TX_PENDING)sent[slot].status=TX_UNKNOWN;
        }
    }
}
static unsigned sent_indices(unsigned slots[10]) {
    unsigned n=0;
    for(unsigned i=0;i<10;i++)if(sent[i].magic){
        unsigned pos=n++;
        while(pos && newer(sent[i].order,sent[slots[pos-1]].order)){slots[pos]=slots[pos-1];pos--;}
        slots[pos]=i;
    }
    return n;
}
static int find_sent(uint16_t owner,uint16_t dst,uint32_t id) {
    for(unsigned i=0;i<10;i++)if(sent[i].magic&&sent[i].owner==owner&&sent[i].dst==dst&&sent[i].id==id)return (int)i;
    return -1;
}
static void show_sent(void) {
    unsigned slots[10], n=sent_indices(slots);
    screen.sent_count=n;
    if(!n)return;
    sent_selected%=n;
    const sent_record_t *r=&sent[slots[sent_selected]];
    screen.sent_index=sent_selected+1;
    screen.sent_id=r->id;screen.sent_owner=r->owner;screen.sent_to=r->dst;screen.sent_status=r->status;
    memcpy(screen.sent_text,r->text,r->len+1);
}
static bool write_inbox(const message_record_t *r,uint32_t seq,unsigned slot) {
    uint8_t blob[MESSAGE_RECORD_BYTES_MAX];char key[8];snprintf(key,sizeof(key),"h%u",slot);
    size_t n=message_record_encode(r,seq,blob,sizeof(blob));
    return history_nvs_ok&&n&&nvs_set_blob(history_nvs,key,blob,n)==ESP_OK&&nvs_commit(history_nvs)==ESP_OK;
}
static bool persist_record(const message_record_t *r){
    unsigned i=(unsigned)(r-history.records);
    uint32_t seq=history_seq+1;
    receipt_pending[i]=false;inbox_seq[i]=0;
    if(!write_inbox(r,seq,history_slot)){history_save_errors++;return false;}
    inbox_seq[i]=seq;inbox_slot[i]=history_slot;
    history_seq=seq;history_slot=(history_slot+1)%10;return true;
}
static void restore_history(void){
    typedef struct {message_record_t record;uint32_t seq;unsigned slot;} saved_t;
    saved_t *saved=calloc(10,sizeof(*saved));if(!saved){history_save_errors++;return;}
    unsigned count=0;uint8_t blob[MESSAGE_RECORD_BYTES_MAX];
    for(unsigned i=0;i<10;i++){
        char key[8];snprintf(key,sizeof(key),"h%u",i);size_t n=sizeof(blob);esp_err_t e=nvs_get_blob(history_nvs,key,blob,&n);
        if(e==ESP_ERR_NVS_NOT_FOUND)continue;
        if(e!=ESP_OK||!message_record_decode(blob,n,&saved[count].record,&saved[count].seq)){history_bad_records++;continue;}
        saved[count].slot=i;
        count++;
    }
    for(unsigned i=1;i<count;i++){saved_t tmp=saved[i];unsigned j=i;while(j&&(int32_t)(saved[j-1].seq-tmp.seq)>0){saved[j]=saved[j-1];j--;}saved[j]=tmp;}
    for(unsigned i=0;i<count;i++){
        message_record_t *r=&saved[i].record;
        message_store_add(&history,r->from,r->id,r->at,r->rssi,(const uint8_t *)r->text,r->len);
        message_record_t *loaded=message_store_get(&history,0);
        loaded->restored=true;loaded->unread=r->unread;loaded->broadcast=r->broadcast;loaded->broadcast_known=r->broadcast_known;
        unsigned index=(unsigned)(loaded-history.records);
        inbox_seq[index]=saved[i].seq;inbox_slot[index]=saved[i].slot;
        receipt_pending[index]=!r->unread&&r->broadcast_known&&!r->broadcast;
        history_seq=saved[i].seq;history_slot=(saved[i].slot+1)%10;
    }
    free(saved);
}
static void show_history(void){
    message_record_t *r=message_store_get(&history,history.selected);
    screen.history_count=(uint8_t)history.count;screen.history_index=r?(uint8_t)(history.selected+1):0;
    screen.rx_serial++;
    if(!r){screen.text[0]=0;screen.from=0;screen.rssi=0;screen.rx_at=0;screen.unread=false;screen.rx_restored=false;screen.rx_broadcast=false;return;}
    memcpy(screen.text,r->text,r->len+1);screen.from=r->from;screen.inbox_id=r->id;screen.rssi=r->rssi;screen.rx_at=r->at;screen.unread=r->unread;screen.rx_restored=r->restored;screen.rx_broadcast=r->broadcast;
}
static uint8_t last_data[116],last_len;
static bool txload=false; static char log_level='I';
static void submit_ui(const char *line) { cmd_t c={0};snprintf(c.text,sizeof(c.text),"%s",line);xQueueSend(cmdq,&c,0); }
static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time()/1000); }
static bool due(uint32_t a,uint32_t b) { return (int32_t)(a-b)>=0; }
static void say(const char *fmt,...) {
    out_t o; va_list args; va_start(args,fmt); vsnprintf(o.text,sizeof(o.text),fmt,args); va_end(args);
    if (xQueueSend(outq,&o,0)!=pdTRUE) __atomic_fetch_add(&output_drop,1,__ATOMIC_RELAXED);
}
static uint32_t random_cb(void *ctx) { (void)ctx; return esp_random(); }
static bool tx_cb(void *ctx,const uint8_t *b,size_t n) {
    (void)ctx; if (!radio_ok || count==8 || n>116) return false;
    tx_t *t=&txq[(head+count)%8]; t->len=(uint8_t)n; memcpy(t->data,b,n); count++; return true;
}
static void report_sent(uint16_t owner,uint16_t dst,uint32_t id,unsigned status) {
    say("SENT OWNER=%u TO=%u ID=0x%08lX STATE=%u",owner,dst,(unsigned long)id,status);
}
static void report_inbox(const message_record_t *r) {
    char text[1800];size_t at=0;
    for(unsigned i=0;i<r->len;i++){
        uint8_t c=(uint8_t)r->text[i];
        if(c=='\n'||c=='\r'||c=='\\'){text[at++]='\\';text[at++]=c=='\n'?'n':c=='\r'?'r':'\\';}
        else text[at++]=c<32?'?':(char)c;
    }
    text[at]=0;
    say("RX%s FROM=%u RSSI=%d LEN=%u ID=0x%08lX READ=%u TEXT=%s",
        r->broadcast?" BCAST":"",r->from,r->rssi,r->len,(unsigned long)r->id,!r->broadcast&&!r->unread,text);
}
static void mark_read(uint16_t from,uint32_t id) {
    for(unsigned i=0;i<history.count;i++){
        message_record_t *r=message_store_get(&history,i);
        if(r->from!=from||r->id!=id)continue;
        if(r->broadcast)return;
        unsigned slot=(unsigned)(r-history.records);
        if(r->unread){
            r->unread=false;
            if(inbox_seq[slot] && !write_inbox(r,inbox_seq[slot],inbox_slot[slot])){
                history_save_errors++;say("ERR 7 HISTORY_NVS");
            }
            if(r->broadcast_known&&!r->broadcast){receipt_pending[slot]=true;receipt_due[slot]=now_ms();}
            if(i==history.selected)screen.unread=false;
        }
        say("INREAD FROM=%u ID=0x%08lX",from,(unsigned long)id);
        return;
    }
    say("READ_ERR FROM=%u ID=0x%08lX",from,(unsigned long)id);
}
static void tick_receipts(uint32_t now) {
    static uint32_t next;
    static unsigned cursor;
    if(!due(now,next))return;
    for(unsigned i=0;i<10;i++){
        unsigned slot=(cursor+i)%10;
        if(!receipt_pending[slot]||!due(now,receipt_due[slot]))continue;
        message_record_t *r=&history.records[slot];
        if(mesh_read_receipt(&mesh,r->from,r->id)){
            receipt_due[slot]=now+10000;cursor=(slot+1)%10;next=now+350;
        }
        return;
    }
}
static void event_cb(void *ctx,const char *event,uint16_t src,uint32_t id,const uint8_t *data,size_t n,int8_t rssi) {
    (void)ctx;
    if (!strncmp(event,"RX",2)) {
        if(message_store_add(&history,src,id,now_ms(),rssi,data,n)){
            message_record_t *record=message_store_get(&history,0);
            record->broadcast=!strcmp(event,"RX BCAST");
            show_history();
            if(!persist_record(record)){say("ERR 7 HISTORY_NVS");strcpy(screen.notice,"ОШИБКА СОХРАНЕНИЯ ИСТОРИИ");}
            report_inbox(record);
        }
        __atomic_store_n(&msg_until,now_ms()+200,__ATOMIC_RELAXED);
    }
    else if (!strcmp(event,"RELAY")) return;
    else if (!strcmp(event,"ID_CONFLICT")) { say("ERR ID_CONFLICT ID=%u",src);strcpy(screen.notice,"КОНФЛИКТ ID"); }
    else if(!strcmp(event,"READ_ACK")){
        for(unsigned i=0;i<10;i++)
            if(history.records[i].from==src&&history.records[i].id==id)receipt_pending[i]=false;
    }else{
        unsigned state=!strcmp(event,"READ")?TX_READ:!strcmp(event,"DELIVERY_FAILED")?TX_FAILED:
            !strcmp(event,"BROADCAST_SENT")?TX_BROADCAST:TX_DELIVERED;
        int slot=find_sent(node_id,src,id);
        if(slot>=0){
            if(sent[slot].status==TX_READ || (sent[slot].status==TX_DELIVERED&&state==TX_FAILED))return;
            if(sent[slot].status!=state){
                sent_record_t r=sent[slot];r.status=state;
                if(!save_sent(slot,&r)){sent[slot].status=state;say("WARN SENT_FLASH");}
                show_sent();
            }
        }
        if(id==screen.tx_id && src==latest_tx_peer && screen.tx_status!=TX_READ)screen.tx_status=state;
        report_sent(node_id,src,id,state);
        if(state==TX_BROADCAST)say("OK");
        else if(!strcmp(event,"DELIVERED")||state==TX_FAILED)say("%s ID=0x%08lX",event,(unsigned long)id);
    }
}
void IRAM_ATTR esp_ieee802154_receive_done(uint8_t *f,esp_ieee802154_frame_info_t *info) {
    BaseType_t wake=pdFALSE;
    if (f[0]>=25 && f[0]<=127 && f[1]==0x41 && f[2]==0x88 && f[4]==0x45 && f[5]==0x4d) {
        rx_t r; r.len=f[0]-11; r.rssi=info->rssi; memcpy(r.data,f+10,r.len);
        if (xQueueSendFromISR(rxq,&r,&wake)!=pdTRUE) __atomic_fetch_add(&overflow,1,__ATOMIC_RELAXED);
    }
    esp_ieee802154_receive_handle_done(f); if (wake) portYIELD_FROM_ISR();
}
void IRAM_ATTR esp_ieee802154_transmit_done(const uint8_t *f,const uint8_t *ack,esp_ieee802154_frame_info_t *info) {
    (void)f; (void)info; if (ack) esp_ieee802154_receive_handle_done(ack);
    __atomic_store_n(&txresult,1,__ATOMIC_RELEASE);
}
void IRAM_ATTR esp_ieee802154_transmit_failed(const uint8_t *f,esp_ieee802154_tx_error_t error) {
    (void)f; (void)error; __atomic_store_n(&txresult,-1,__ATOMIC_RELEASE);
}
static void pop(void) { head=(head+1)%8; count--; retries=0; }
static void completed(bool success,uint32_t now) {
    tx_t *t=&txq[head];
    if(success)tx_ok++;else tx_drop++;
    mesh_tx_complete(&mesh,t->data,t->len,success,now);
    pkt_t p;if(pkt_decode(t->data,t->len,&p)==PE_OK){
        if(success && p.type==PKT_DATA && p.src!=mesh.id)
            __atomic_store_n(&relay_until,now+100,__ATOMIC_RELAXED);
        if(success&&p.type==PKT_DATA&&p.src==mesh.id){memcpy(last_data,t->data,t->len);last_len=t->len;}
        if(log_level=='D')say("TX %s type=%u src=%u dst=%u id=0x%08lX frag=%u ttl=%u",success?"OK":"FAIL",p.type,p.src,p.dst,(unsigned long)p.msg_id,p.frag_idx,p.ttl);
    }
    pop();
}
static void pump(void) {
    int result=__atomic_exchange_n(&txresult,0,__ATOMIC_ACQUIRE); uint32_t now=now_ms();
    if (result && busy) {
        busy=false;
        if (result==1) completed(true,now);
        else { tx_fail++; if (++retries>4) completed(false,now); retry_at=now+2+esp_random()%9; }
    }
    if (!radio_ok || busy || !count || !due(now,retry_at)) return;
    tx_t *t=&txq[head]; wire[0]=t->len+11; wire[1]=0x41; wire[2]=0x88; wire[3]=sequence++;
    wire[4]=0x45; wire[5]=0x4d; wire[6]=wire[7]=0xff; wire[8]=(uint8_t)mesh.id; wire[9]=(uint8_t)(mesh.id>>8);
    memcpy(wire+10,t->data,t->len); wire[10+t->len]=wire[11+t->len]=0; busy=true;
    if (esp_ieee802154_transmit(wire,true)!=ESP_OK) {
        busy=false; tx_fail++; if (++retries>4) completed(false,now); retry_at=now+10;
    }
}
static bool save(void) {
    return nvs_ok && nvs_set_u16(nvs,"node_id",node_id)==ESP_OK && nvs_set_u8(nvs,"ttl",ttl)==ESP_OK &&
        nvs_set_i8(nvs,"txp",power)==ESP_OK && nvs_set_u8(nvs,"bl",brightness)==ESP_OK && nvs_set_u8(nvs,"ver",1)==ESP_OK && nvs_commit(nvs)==ESP_OK;
}
static bool number(const char *s,long min,long max,long *out) {
    if (!s || !*s) return false;
    errno=0; char *end; long v=strtol(s,&end,10); if (errno || *end || v<min || v>max) return false;
    *out=v; return true;
}
static unsigned nodes(void) { unsigned n=0; for (unsigned i=0;i<16;i++) n+=mesh.nodes[i].used; return n; }
static bool message_key(const char *text,unsigned *peer,unsigned long *id) {
    char tail;
    return sscanf(text,"%u %lx %c",peer,id,&tail)==2 && *peer>0 && *peer<=65535;
}
static void retry_sent(unsigned dst,uint32_t id) {
    int slot=find_sent(node_id,dst,id);
    if(slot<0 || (sent[slot].status!=TX_FAILED&&sent[slot].status!=TX_UNKNOWN)){
        strcpy(screen.notice,"ПОВТОР НЕДОСТУПЕН");return;
    }
    if(!radio_ok||mesh.count==4||dst==node_id){strcpy(screen.notice,"ПОВТОР НЕДОСТУПЕН");return;}
    sent_record_t r=sent[slot];r.status=TX_PENDING;
    if(!save_sent(slot,&r)){strcpy(screen.notice,"ОШИБКА FLASH");return;}
    mesh_send_id(&mesh,r.dst,(const uint8_t *)r.text,r.len,r.id);
    screen.tx_id=id;screen.tx_status=TX_PENDING;latest_tx_peer=r.dst;
    show_sent();report_sent(node_id,r.dst,id,TX_PENDING);
}
static void command(char *line) {
    if(!strcmp(line,"UI STATUS")){uint32_t s=display_game_state();say("UI MENU=%u GAME=%u PAUSED=%u OVER=%u SCORE=%lu",display_menu_active(),(s&1)!=0,(s&2)!=0,(s&4)!=0,(unsigned long)(s>>16));return;}
    if(!strncmp(line,"TEST KEY ",9)){
        unsigned id=0,act=0;const char *k=line+9;
        if(!strcmp(k,"UP"))id=1;else if(!strcmp(k,"DOWN"))id=0;else if(!strcmp(k,"OK"))id=2;else if(!strcmp(k,"OKLONG")){id=2;act=1;}else{say("ERR 2 RANGE");return;}
        display_button(id,4);display_button(id,act);display_button(id,3);say("OK");return;
    }
    if(!strncmp(line,"READ ",5)||!strncmp(line,"UI READ ",8)||!strncmp(line,"UI PREV ",8)){
        bool previous=!strncmp(line,"UI PREV ",8);
        unsigned peer;unsigned long id;
        if(message_key(line+(line[0]=='U'?8:5),&peer,&id)){
            bool selected=screen.from==peer&&screen.inbox_id==id;
            mark_read(peer,(uint32_t)id);
            if(previous&&selected&&history.count){history.selected=(history.selected+1)%history.count;show_history();}
        }
        return;
    }
    if(!strcmp(line,"SENT")){
        for(unsigned i=0;i<10;i++)if(sent[i].magic)
            report_sent(sent[i].owner,sent[i].dst,sent[i].id,sent[i].status);
        return;
    }
    if(!strcmp(line,"INBOX")){
        for(unsigned i=history.count;i>0;i--)report_inbox(message_store_get(&history,i-1));
        return;
    }
    if(!strcmp(line,"UI SENT")||!strcmp(line,"UI SENT NEXT")){
        sent_selected=!strcmp(line,"UI SENT")?0:sent_selected+1;show_sent();return;
    }
    if(!strncmp(line,"UI RETRY ",9)){
        unsigned peer;unsigned long id;
        if(message_key(line+9,&peer,&id))retry_sent(peer,(uint32_t)id);
        return;
    }
    if(!strcmp(line,"CLEAR")){
        if(!history_nvs_ok||nvs_erase_all(history_nvs)!=ESP_OK||nvs_commit(history_nvs)!=ESP_OK){say("ERR 7 HISTORY_NVS");return;}
        history_seq=0;memset(receipt_pending,0,sizeof(receipt_pending));message_store_clear(&history);show_history();say("OK");return;
    }
    if(!strcmp(line,"HISTORY STATS")){say("HISTORY FLASH=%s COUNT=%u WRITE_ERRORS=%lu BAD_RECORDS=%lu",history_nvs_ok?"OK":"ERROR",history.count,(unsigned long)history_save_errors,(unsigned long)history_bad_records);return;}
    if(!strcmp(line,"HISTORY")){
        for(unsigned i=0;i<history.count;i++){message_record_t *r=message_store_get(&history,i);if(r->restored)say("HISTORY N=%u FROM=%u ID=0x%08lX LEN=%u RESTORED=1 AGE=UNKNOWN",i+1,r->from,(unsigned long)r->id,r->len);else say("HISTORY N=%u FROM=%u ID=0x%08lX LEN=%u RESTORED=0 AGE=%lu",i+1,r->from,(unsigned long)r->id,r->len,(unsigned long)(now_ms()-r->at));}
        say("OK N=%u SELECTED=%u",history.count,history.count?history.selected+1:0);return;
    }
    if(!strncmp(line,"HISTORY ",8)){
        long index;char *end;index=strtol(line+8,&end,10);
        if(!line[8]||*end||index<1||index>(long)history.count){say("ERR 2 RANGE");return;}
        history.selected=(unsigned)index-1;message_record_t *r=message_store_get(&history,history.selected);mark_read(r->from,r->id);show_history();
        say("HISTORY N=%ld FROM=%u TYPE=%s TEXT=%s",index,r->from,!r->broadcast_known?"UNKNOWN":r->broadcast?"BCAST":"DIRECT",r->text);return;
    }
    if(!strcmp(line,"LCD TEST")){display_test(true);say("OK");return;}
    if(!strcmp(line,"LCD NORMAL")){display_test(false);say("OK");return;}
    if(!strncmp(line,"LOG ",4)){if(strlen(line)==5&&strchr("EWID",line[4])){log_level=line[4];say("OK");}else say("ERR 2 RANGE");return;}
    if(!strcmp(line,"TEST DUP")){if(!last_len)say("ERR 8 NO_DATA");else say(tx_cb(NULL,last_data,last_len)?"OK":"ERR 4 BUSY");return;}
    if(!strcmp(line,"TEST TXLOAD")){txload=!txload;say("OK TXLOAD=%u",txload);return;}
    if(!strcmp(line,"STATS")){say("rx_ok=%lu rx_invalid=%lu rx_dup=%lu rx_own=%lu rx_overflow=%lu tx_ok=%lu tx_fail=%lu tx_drop=%lu fwd_sched=%lu fwd_cancel=%lu fwd_drop=%lu reasm_timeout=%lu reasm_reject=%lu ack_late=%lu",(unsigned long)mesh.rx_ok,(unsigned long)mesh.rx_bad,(unsigned long)mesh.rx_dup,(unsigned long)mesh.rx_own,(unsigned long)overflow,(unsigned long)tx_ok,(unsigned long)tx_fail,(unsigned long)tx_drop,(unsigned long)mesh.fwd_sched,(unsigned long)mesh.fwd_cancel,(unsigned long)mesh.fwd_drop,(unsigned long)mesh.reasm_timeout,(unsigned long)mesh.reasm_reject,(unsigned long)mesh.ack_late);return;}
    if (!strcmp(line,"HELP")) { say("HELP STATUS INFO STATS NODES HISTORY [1..10] SEND <id> <text> BROADCAST <text> SET ID|TTL|TXP|BL <n> SAVE CLEAR LOG <E/W/I/D> LCD TEST LCD NORMAL BUTTONS LEDTEST REBOOT TEST DROPACK <n> TEST DUP TEST TXLOAD"); return; }
    if (!strcmp(line,"STATUS")) { say("STATUS ID=%u TTL=%u ONLINE=%u NET=%s TXP=%d UP=%lus",mesh.id,mesh.ttl,nodes(),!radio_ok?"ERROR":mesh.conflict?"CONFLICT":nodes()?"OK":"ALONE",power,(unsigned long)(now_ms()/1000)); return; }
    if (!strcmp(line,"INFO")) { uint8_t mac[8];esp_read_mac(mac,ESP_MAC_IEEE802154);say("FW=" VERSION " DISPLAY=" DISPLAY_INFO " BL=%u CHANNEL=25 PAN=0x4D45 RAM=%lu RX=%lu INVALID=%lu DUP=%lu TX=%lu TXFAIL=%lu RXOVER=%lu OUTDROP=%lu FWDDROP=%lu MAC=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X",brightness,(unsigned long)esp_get_free_heap_size(),(unsigned long)mesh.rx_ok,(unsigned long)mesh.rx_bad,(unsigned long)mesh.rx_dup,(unsigned long)mesh.tx_frames,(unsigned long)tx_fail,(unsigned long)__atomic_load_n(&overflow,__ATOMIC_RELAXED),(unsigned long)__atomic_load_n(&output_drop,__ATOMIC_RELAXED),(unsigned long)mesh.fwd_drop,mac[0],mac[1],mac[2],mac[3],mac[4],mac[5],mac[6],mac[7]); command("STATS"); return; }
    if (!strcmp(line,"NODES")) {
        for (unsigned i=0;i<16;i++) if (mesh.nodes[i].used) say("NODE ID=%u RSSI=%d LAST=%lu",mesh.nodes[i].id,mesh.nodes[i].rssi,(unsigned long)(now_ms()-mesh.nodes[i].last));
        say("OK N=%u",nodes()); return;
    }
    if (!strcmp(line,"BUTTONS")) {
        say("DOWN=%d UP=%d OK=%d",gpio_get_level(0),gpio_get_level(1),gpio_get_level(2));
        return;
    }
    if (!strcmp(line,"LEDTEST")) {
        uint32_t until=now_ms()+1000;
        __atomic_store_n(&msg_until,until,__ATOMIC_RELAXED);
        say("OK");
        return;
    }
    if (!strcmp(line,"SAVE")) { bool ok=save();say(ok?"OK":"ERR 7 NVS");snprintf(screen.notice,sizeof(screen.notice),"%s",ok?"СОХРАНЕНО":"ОШИБКА NVS"); return; }
    if (!strcmp(line,"REBOOT")) { say("OK"); vTaskDelay(pdMS_TO_TICKS(150)); esp_restart(); }
    long v;
    if (!strncmp(line,"TEST DROPACK ",13)) { if (!number(line+13,0,100,&v)) say("ERR 2 RANGE"); else { mesh.dropacks=(unsigned)v; say("OK"); } return; }
    if (!strncmp(line,"SET ",4)) {
        char *name=line+4,*value=strchr(name,' '); if (!value) { say("ERR 1 SYNTAX"); return; } *value++=0;
        if (!strcmp(name,"ID")) {
            if (!number(value,1,65534,&v)) { say("ERR 2 RANGE");strcpy(screen.notice,"НЕДОПУСТИМЫЙ ID"); return; }
            for (unsigned i=0;i<16;i++) if (mesh.nodes[i].used && mesh.nodes[i].id==v) { say("ERR 6 ID_IN_USE");strcpy(screen.notice,"ID ЗАНЯТ"); return; }
            uint16_t old=node_id; node_id=(uint16_t)v;
            if (!save()) { node_id=old; say("ERR 7 NVS"); return; }
            say("ID CHANGED OLD=%u NEW=%u",old,node_id); vTaskDelay(pdMS_TO_TICKS(150)); esp_restart();
        } else if (!strcmp(name,"TTL")) {
            if (!number(value,1,15,&v)) say("ERR 2 RANGE"); else { ttl=mesh.ttl=(uint8_t)v; say("OK"); }
        } else if (!strcmp(name,"BL")) {
            if(!number(value,10,100,&v))say("ERR 2 RANGE");else{brightness=(uint8_t)v;say("OK");}
        } else if (!strcmp(name,"TXP")) {
            if (!number(value,-15,20,&v)) say("ERR 2 RANGE");
            else if (esp_ieee802154_set_txpower((int8_t)v)!=ESP_OK) say("ERR 9 RADIO");
            else { power=(int8_t)v; say("OK"); }
        } else say("ERR 1 SYNTAX"); return;
    }
    uint16_t dst; char *text; uint32_t id=0;bool explicit_id=false;
    if (!strncmp(line,"BROADCAST ",10)) { dst=ADDR_BROADCAST; text=line+10; }
    else if (!strncmp(line,"SEND ",5)||!strncmp(line,"TXSEND ",7)) {
        explicit_id=line[0]=='T';
        char *address=line+(explicit_id?7:5); text=strchr(address,' '); if (!text) { say("ERR 1 SYNTAX"); return; } *text++=0;
        if (!number(address,1,explicit_id?65535:65534,&v)) { say("ERR 2 RANGE"); return; } dst=(uint16_t)v;
        if(explicit_id){
            char *end,*space=strchr(text,' ');
            if(!space){say("ERR 1 SYNTAX");return;}
            *space=0;errno=0;unsigned long val=strtoul(text,&end,16);
            if(errno||*end||strlen(text)!=8||!val){say("ERR 2 RANGE");return;}
            id=(uint32_t)val;text=space+1;
        }
    } else { say("ERR 1 SYNTAX"); return; }
    if (dst==mesh.id) { say("ERR 5 SELF"); return; }
    if (!*text || strlen(text)>MSG_TEXT_MAX) { say("ERR 3 TOO_LONG"); return; }
    if (!radio_ok) { say("ERR 9 RADIO"); return; }
    if(mesh.count==4){say("ERR 4 BUSY");return;}
    if(!explicit_id)id=++mesh.seq;
    for(unsigned i=0;i<10;i++)if(sent[i].magic&&sent[i].owner==node_id&&sent[i].id==id){
        say("ERR 6 MESSAGE_ID_IN_USE");return;
    }
    unsigned slots[10],n=sent_indices(slots),slot=0;
    if(n==10)slot=slots[9];
    else while(sent[slot].magic)slot++;
    sent_record_t r={.order=sent_order+1,.id=id,.owner=node_id,.dst=dst,.len=(uint16_t)strlen(text),.status=TX_PENDING};
    memcpy(r.text,text,r.len+1);
    if(!save_sent(slot,&r)){say("ERR 7 SENT_FLASH");return;}
    sent_order=r.order;
    mesh_send_id(&mesh,dst,(const uint8_t *)text,r.len,id);
    screen.tx_id=id;screen.tx_status=TX_PENDING;latest_tx_peer=dst;show_sent();
    say("TX ID=0x%08lX",(unsigned long)id);
}
static void net_task(void *arg) {
    (void)arg; esp_err_t e=esp_ieee802154_enable();
    if (e==ESP_OK) e=esp_ieee802154_set_promiscuous(true);
    if (e==ESP_OK) e=esp_ieee802154_set_rx_when_idle(true);
    if (e==ESP_OK) e=esp_ieee802154_set_channel(25);
    if (e==ESP_OK) e=esp_ieee802154_set_panid(0x4d45);
    if (e==ESP_OK) e=esp_ieee802154_set_short_address(node_id);
    if (e==ESP_OK) e=esp_ieee802154_set_txpower(power);
    if (e==ESP_OK) e=esp_ieee802154_receive(); radio_ok=e==ESP_OK;
    mesh_init(&mesh,node_id,esp_random(),now_ms(),tx_cb,event_cb,random_cb,NULL); mesh.ttl=ttl;mesh.async_tx=true;
    for(unsigned i=history.count;i>0;i--){
        message_record_t *r=message_store_get(&history,i-1);
        if(r->broadcast_known&&!r->broadcast)mesh_remember_delivery(&mesh,r->from,r->id,now_ms());
    }
    uint32_t last=now_ms();
    for (;;) {
        rx_t r; for (unsigned i=0;i<24 && xQueueReceive(rxq,&r,0)==pdTRUE;i++) {mesh_rx(&mesh,r.data,r.len,r.rssi,now_ms());if(log_level=='D')say("RX len=%u RSSI=%d",r.len,r.rssi);}
        cmd_t c; if (xQueueReceive(cmdq,&c,0)==pdTRUE) command(c.text);
        mesh.usb=usb_serial_jtag_is_connected();
        if(radio_ok){mesh_tick(&mesh,now_ms());tick_receipts(now_ms());}
        pump();
        if(txload&&radio_ok&&count<2){uint8_t data[102]={0};pkt_t p={.version=1,.type=PKT_DATA,.src=mesh.id,.dst=65535,.msg_id=++mesh.seq,.frag_cnt=1,.ttl=1,.len=102,.payload=data};uint8_t b[116];size_t n=pkt_encode(&p,b,sizeof(b));tx_cb(NULL,b,n);}
        __atomic_store_n(&status_mode,!radio_ok?3:mesh.conflict?2:mesh.usb?1:0,__ATOMIC_RELAXED);
        screen.id=node_id;screen.ttl=ttl;screen.power=power;screen.brightness=brightness;screen.neighbors=(uint8_t)nodes();screen.radio=radio_ok;screen.conflict=mesh.conflict;screen.usb=mesh.usb;display_update(&screen);
        if ((uint32_t)(now_ms()-last)>=10000) { last=now_ms(); say("READY FW=" VERSION " ID=%u RADIO=%s TYPE HELP",node_id,radio_ok?"OK":"ERROR"); }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
static void console_task(void *arg) {
    (void)arg; cmd_t c; size_t used=0; bool too_long=false;
    for (;;) {
        out_t o;
        for (unsigned i=0;i<4 && xQueueReceive(outq,&o,0)==pdTRUE;i++) {
            usb_serial_jtag_write_bytes(o.text,strlen(o.text),pdMS_TO_TICKS(20)); usb_serial_jtag_write_bytes("\r\n",2,pdMS_TO_TICKS(20));
        }
        uint8_t ch; if (usb_serial_jtag_read_bytes(&ch,1,pdMS_TO_TICKS(5))!=1) continue;
        if (ch=='\r' || ch=='\n') {
            if (too_long) say("ERR 3 TOO_LONG"); else if (used) { c.text[used]=0;
                if (xQueueSend(cmdq,&c,0)!=pdTRUE) say("ERR 4 BUSY"); }
            used=0; too_long=false;
        } else if (ch==8 || ch==127) { if (used && !too_long) used--; }
        else if (!too_long) { if (used<sizeof(c.text)-1) c.text[used++]=(char)ch; else too_long=true; }
    }
}
static void ui_task(void *arg) {
    (void)arg; int stable[3]={1,1,1},candidate[3]={1,1,1},n[3]={0};
    uint32_t pressed[3]={0},repeat[3]={0};bool long_sent[3]={false};
    for (;;) {
        uint32_t now=now_ms();
        for (int i=0;i<3;i++) {
            int v=gpio_get_level(i);
             if (v!=candidate[i]) { candidate[i]=v; n[i]=1; } else if (n[i]<4) n[i]++;
            if (n[i]==4 && stable[i]!=v) { stable[i]=v; say("BTN %s %s",i==0?"DOWN":i==1?"UP":"OK",v?"RELEASE":"PRESS");
                if(!v){pressed[i]=now;repeat[i]=now+500;long_sent[i]=false;display_button((unsigned)i,4);}
                else{if(!long_sent[i])display_button((unsigned)i,0);display_button((unsigned)i,3);}
            }
            if(!stable[i]){
                if(i==2&&!long_sent[i]&&now-pressed[i]>=3000){long_sent[i]=true;display_button(2,1);}
                if(i!=2&&due(now,repeat[i])){display_button((unsigned)i,2);repeat[i]=now+150;long_sent[i]=true;}
            }
        }
        bool msg=!due(now,__atomic_load_n(&msg_until,__ATOMIC_RELAXED));
        bool relay=!due(now,__atomic_load_n(&relay_until,__ATOMIC_RELAXED));
        unsigned mode=__atomic_load_n(&status_mode,__ATOMIC_RELAXED);
        const uint16_t patterns[]={0x8000,0xa000,0xa800,0xaaaa};
        bool status=(mode<2&&display_menu_active())?1:(patterns[mode]>>(15-(now/100)%16))&1;
        gpio_set_level(3,msg);gpio_set_level(4,relay);gpio_set_level(5,status);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
void mesh_app_start(void) {
    rxq=xQueueCreate(24,sizeof(rx_t)); cmdq=xQueueCreate(4,sizeof(cmd_t)); outq=xQueueCreate(16,sizeof(out_t)); configASSERT(rxq && cmdq && outq);
    esp_err_t e=nvs_flash_init();
    if (e==ESP_ERR_NVS_NO_FREE_PAGES || e==ESP_ERR_NVS_NEW_VERSION_FOUND) { ESP_ERROR_CHECK(nvs_flash_erase()); e=nvs_flash_init(); }
    nvs_ok=e==ESP_OK && nvs_open("mesh",NVS_READWRITE,&nvs)==ESP_OK;
    history_nvs_ok=e==ESP_OK&&nvs_open("history",NVS_READWRITE,&history_nvs)==ESP_OK;
    if(history_nvs_ok)restore_history();
    show_history();
    restore_sent();show_sent();
    uint8_t mac[8]; ESP_ERROR_CHECK(esp_read_mac(mac,ESP_MAC_IEEE802154)); uint16_t crc=0xffff;
    for (unsigned i=0;i<8;i++) { crc^=(uint16_t)mac[i]<<8; for (int j=0;j<8;j++) crc=crc&0x8000?(uint16_t)((crc<<1)^0x1021):(uint16_t)(crc<<1); }
    node_id=(uint16_t)(crc%65534+1);
    if (nvs_ok) { nvs_get_u16(nvs,"node_id",&node_id); nvs_get_u8(nvs,"ttl",&ttl); nvs_get_i8(nvs,"txp",&power);nvs_get_u8(nvs,"bl",&brightness); }
    if (!node_id || node_id==65535) node_id=1;
    if (!ttl || ttl>15) ttl=6;
    if (power<-15 || power>20) power=20;
    if(brightness<10||brightness>100)brightness=80;
    for (int i=0;i<3;i++) {
        gpio_config_t in={.pin_bit_mask=1ULL<<i,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE};
        gpio_config_t out={.pin_bit_mask=1ULL<<(i+3),.mode=GPIO_MODE_OUTPUT};
        ESP_ERROR_CHECK(gpio_config(&in)); ESP_ERROR_CHECK(gpio_config(&out)); gpio_set_level(i+3,0);
    }
    usb_serial_jtag_driver_config_t usb={.rx_buffer_size=2048,.tx_buffer_size=2048}; ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    display_start(submit_ui);
    configASSERT(xTaskCreate(net_task,"net",10240,NULL,6,NULL)==pdPASS);
    configASSERT(xTaskCreate(console_task,"console",6144,NULL,3,NULL)==pdPASS);
    configASSERT(xTaskCreate(ui_task,"ui",4096,NULL,4,NULL)==pdPASS);
}


#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#define min(a,b) ((a)<(b)?(a):(b))
#define max(a,b) ((a)>(b)?(a):(b))
#define constrain(v,lo,hi) max((lo),min((v),(hi)))
static uint32_t millis(void){return (uint32_t)(esp_timer_get_time()/1000);}
#define delay(ms) vTaskDelay(pdMS_TO_TICKS(ms))


#include "display_ui.h"
#include "snake.h"
#include "esp_random.h"
#include "board_config.h"
#include "font8x16.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
static spi_device_handle_t lcd;
static uint16_t fb[240*240];
#define clear_frame() memset(fb,0,sizeof(fb))
static SemaphoreHandle_t lock;
static QueueHandle_t keys;
static display_state_t shared,view;
static display_command_fn submit;
static bool testMode,menuFlag;
static unsigned testRequest;
static unsigned menu=0,selected=0,digit=0,page=0;
static int value;
static uint32_t activity=0,seen=0,noticeUntil=0;
static unsigned fade=0;
static char menuError[64];
static uint8_t brightness=80;
static bool sleeping=false,dirty=true;
static int wakeKey=-1;
static snake_t snake;
static snake_code_t secret;
static bool gameActive;
static int gameWakeKey=-1;
static uint32_t gameState;
typedef struct { unsigned id,act; } Key;
static uint32_t lines[128][30]; static unsigned lineCount;
static const uint16_t BLACK=0,WHITE=0xffff,CYAN=0x07ff,GREEN=0x07e0,RED=0xf800,YELLOW=0xffe0,GRAY=0x8410;
static void cmd(uint8_t c,const uint8_t *b,size_t n) {
 spi_transaction_t t={0};t.length=8;t.tx_buffer=&c;
 gpio_set_level(LCD_DC_GPIO,0);ESP_ERROR_CHECK(spi_device_polling_transmit(lcd,&t));
 gpio_set_level(LCD_DC_GPIO,1);
 if(n){memset(&t,0,sizeof(t));t.length=n*8;t.tx_buffer=b;ESP_ERROR_CHECK(spi_device_polling_transmit(lcd,&t));}
}
#define CMD(c) cmd(c,NULL,0)
static void initLCD() {
 gpio_set_direction(LCD_RST_GPIO,GPIO_MODE_OUTPUT);gpio_set_direction(LCD_DC_GPIO,GPIO_MODE_OUTPUT);
 gpio_set_level(LCD_RST_GPIO,1); delay(20); gpio_set_level(LCD_RST_GPIO,0); delay(20); gpio_set_level(LCD_RST_GPIO,1); delay(150);
 CMD(1); delay(150); CMD(0x11); delay(150); uint8_t v=0x55; cmd(0x3a,&v,1);
 v=0; cmd(0x36,&v,1); // 180 degrees from working test: MX/MY off, row offset 0
 CMD(0x21); CMD(0x13); CMD(0x29); delay(120);
}
static void fill(int x,int y,int w,int h,uint16_t c) {
 for(int j=max(0,y);j<min(240,y+h);j++) for(int i=max(0,x);i<min(240,x+w);i++) fb[j*240+i]=c;
}
static uint32_t next(const char **pp) {
 const uint8_t *p=(const uint8_t *)*pp;uint8_t a=*p++;*pp=(const char *)p;
 if(a<128)return a;
 unsigned n=a>=0xc2&&a<=0xdf?1:a>=0xe0&&a<=0xef?2:a>=0xf0&&a<=0xf4?3:0;
 if(!n)return '?';uint32_t v=a&((1u<<(6-n))-1);
 for(unsigned i=0;i<n;i++){uint8_t b=p[i];if(!b||(b&0xc0)!=0x80)return '?';v=(v<<6)|(b&63);}
 *pp=(const char *)(p+n);
 if((n==1&&v<128)||(n==2&&v<2048)||(n==3&&v<65536)||v>0x10ffff||(v>=0xd800&&v<=0xdfff))return '?';
 return v;
}
static void glyph(int x,int y,uint32_t cp,uint16_t fg) {
 const Glyph *g=NULL;
 for(unsigned i=0;i<sizeof(font)/sizeof(font[0]);i++) if(font[i].cp==cp) {g=&font[i];break;}
 if(!g) for(unsigned i=0;i<sizeof(font)/sizeof(font[0]);i++) if(font[i].cp=='?') {g=&font[i];break;}
 for(int j=0;j<16;j++) for(int i=0;i<8;i++) if(g->rows[j]&(1<<(7-i))) fill(x+i,y+j,1,1,fg);
}
static void text(int x,int y,const char *s,uint16_t c) {
 while(*s && x<=232) { glyph(x,y,next(&s),c); x+=8; }
}
static void wrap(const char *p) {
 memset(lines,0,sizeof(lines)); lineCount=1; unsigned col=0;
 while(*p && lineCount<=128) {
  uint32_t cp=next(&p); if(cp=='\r') continue;
  if(cp=='\n') { if(lineCount==128)break; lineCount++; col=0; continue; }
  if(col==30) {
   if(lineCount==128)break;
   unsigned split=30;
   for(unsigned j=30;j>0;j--) if(lines[lineCount-1][j-1]==' ') {split=j;break;}
   unsigned moved=30-split;
   for(unsigned j=0;j<moved;j++){lines[lineCount][j]=lines[lineCount-1][split+j];lines[lineCount-1][split+j]=0;}
   lineCount++; col=moved;
  }
  lines[lineCount-1][col++]=cp;
 }
}
static void flush() {
 uint8_t window[]={0,0,0,239}; cmd(0x2a,window,4); cmd(0x2b,window,4);CMD(0x2c);
 uint8_t row[480];
 for(int y=0;y<240;y++){
  for(int x=0;x<240;x++){uint16_t c=fb[y*240+x];row[2*x]=c>>8;row[2*x+1]=c;}
  spi_transaction_t t={0};t.length=sizeof(row)*8;t.tx_buffer=row;ESP_ERROR_CHECK(spi_device_polling_transmit(lcd,&t));
 }
}
static unsigned render_message(unsigned rows,int y) {
 unsigned pages=max(1,(lineCount+rows-1)/rows);
 if(page>=pages)page=pages-1;
 for(unsigned j=0;j<rows&&page*rows+j<lineCount;j++)
  for(unsigned i=0;i<30;i++)if(lines[page*rows+j][i])glyph(i*8,y+j*16,lines[page*rows+j][i],WHITE);
 return pages;
}
static bool can_retry(void) {
 return view.sent_owner==view.id&&(view.sent_status==TX_FAILED||view.sent_status==TX_UNKNOWN);
}
static void render() {
 clear_frame(); char b[96];
 if(gameActive){
  snprintf(b,sizeof(b),"ЗМЕЙКА      СЧЁТ: %u",snake.score);text(0,0,b,CYAN);
  fill(0,22,240,1,GRAY);fill(0,216,240,1,GRAY);
  for(unsigned i=0;i<snake.length;i++){unsigned cell=snake.body[i];fill((cell%SNAKE_WIDTH)*12+1,24+(cell/SNAKE_WIDTH)*12+1,10,10,i?GREEN:CYAN);}
  if(!snake.won)fill((snake.food%SNAKE_WIDTH)*12+2,24+(snake.food/SNAKE_WIDTH)*12+2,8,8,RED);
  if(snake.paused||snake.over){
   fill(12,90,216,64,BLACK);text(24,96,snake.over?(snake.won?"ПОБЕДА!":"ИГРА ОКОНЧЕНА"):"ПАУЗА",snake.won?GREEN:YELLOW);
   text(24,122,snake.over?"OK - новая игра":"OK - продолжить",WHITE);
  }
  text(0,222,"UP/DN: поворот  OK: пауза",GRAY);
 } else if(testMode) {
  const uint16_t colors[]={RED,GREEN,0x001f,WHITE};
  for(int i=0;i<4;i++)fill(8+i*56,30,52,100,colors[i]);
  for(int i=0;i<16;i++)fill(8+i*14,160,14,30,((i*31/15)<<11)|((i*63/15)<<5)|(i*31/15));
  text(8,5,"ST7789 240x240 TEST",CYAN); text(8,210,"OK - выход",WHITE);
  fill(0,0,240,1,WHITE);fill(0,239,240,1,WHITE);fill(0,0,1,240,WHITE);fill(239,0,1,240,WHITE);
 } else if(menu==4) {
  text(0,0,"ОТПРАВЛЕННЫЕ",CYAN);
  if(!view.sent_count)text(0,43,"Сообщений пока нет",WHITE);
  else{
   snprintf(b,sizeof(b),"КУДА: %u   %u/%u",view.sent_to,view.sent_index,view.sent_count);
   text(0,22,view.sent_to==65535?"КУДА: ВСЕМ":b,CYAN);
   const char *states[]={"","ОЖИДАНИЕ","ДОСТАВЛЕНО","НЕ ДОСТАВЛЕНО","ПЕРЕДАНО БЕЗ ACK","ПРОЧИТАНО","НЕТ ПОДТВЕРЖДЕНИЯ"};
   text(0,42,states[view.sent_status],view.sent_status==TX_FAILED?RED:GREEN);
   unsigned pages=render_message(8,60);
   snprintf(b,sizeof(b),"%u/%u  %s",page+1,pages,can_retry()?"OK - ПОВТОР":"OK - СЛЕДУЮЩЕЕ");text(0,190,b,YELLOW);
   text(0,207,"UP НА СТР. 1 - СЛЕДУЮЩЕЕ",GRAY);
  }
  text(0,224,"ДОЛГОЕ OK - НАЗАД",GRAY);
 } else if(menu) {
  text(0,0,"НАСТРОЙКИ",CYAN);
  const char *names[]={"NODE ID","TTL","ЯРКОСТЬ","МОЩНОСТЬ","ОТПРАВЛЕННЫЕ","ВЫХОД"};
  if(menu==1) for(unsigned i=0;i<6;i++){
   if(i<4)snprintf(b,sizeof(b),"%c %-10s %d",i==selected?'>':' ',names[i],i==0?view.id:i==1?view.ttl:i==2?view.brightness:view.power);
   else snprintf(b,sizeof(b),"%c %s",i==selected?'>':' ',names[i]);
   text(0,40+i*24,b,i==selected?CYAN:WHITE);
  } else {
   text(0,45,names[selected],WHITE); snprintf(b,sizeof(b),selected==0?"%05d":"%d",value); text(8,80,b,CYAN);
   if(selected==0 && menu==2)fill(8+digit*8,97,8,2,YELLOW);
   text(0,130,menu==3?"СОХРАНИТЬ ID?":"UP/DOWN - изменить",WHITE);
   text(0,155,menu==3?"OK - да, UP/DOWN - нет":"OK - далее / сохранить",WHITE);
  }
  text(0,220,"Долгое OK - выход",GRAY);
 } else {
  fill(0,0,240,20,CYAN);snprintf(b,sizeof(b),"ID %u  ON %u",view.id,view.neighbors);text(0,2,b,BLACK);
  snprintf(b,sizeof(b),"%s TTL:%u RSSI:%d",!view.radio?"ОШИБКА":view.conflict?"КОНФЛИКТ":view.neighbors?"СЕТЬ OK":"ОДИН",view.ttl,view.rssi);text(0,24,b,view.conflict||!view.radio?RED:GRAY);
  snprintf(b,sizeof(b),"ОТ:%u %u/%u%s%s",view.from,view.history_index,view.history_count,view.rx_broadcast?" BCAST":"",view.unread&&!view.rx_broadcast?" НОВОЕ":"");text(0,44,view.from?b:"Сообщений пока нет",CYAN);
  unsigned pages=render_message(9,64);
  const char *statuses[]={"","ОЖИДАНИЕ","ДОСТАВЛЕНО","НЕ ДОСТАВЛЕНО","BROADCAST","ПРОЧИТАНО","НЕТ ПОДТВЕРЖДЕНИЯ"};
  snprintf(b,sizeof(b),"TX %s",statuses[view.tx_status]);text(0,210,b,view.tx_status==TX_FAILED?RED:view.tx_status==TX_DELIVERED||view.tx_status==TX_READ?GREEN:YELLOW);
  if(view.rx_restored)snprintf(b,sizeof(b),"ДО ПЕРЕЗАПУСКА  стр.%u/%u",page+1,pages);
  else snprintf(b,sizeof(b),"%02lu:%02lu   %u/%u",(unsigned long)(view.rx_at/3600000),(unsigned long)((view.rx_at/60000)%60),page+1,pages);
  text(0,226,b,GRAY);
 }
 if(!gameActive&&(view.notice[0]||menuError[0]) && (int32_t)(millis()-noticeUntil)<0){fill(0,112,240,32,BLACK);text(0,120,menuError[0]?menuError:view.notice,YELLOW);}
 flush();
}
static void key(Key k) {
 uint32_t now=millis();
 if(k.act==3){if(wakeKey==(int)k.id)wakeKey=-1;if(gameWakeKey==(int)k.id)gameWakeKey=-1;return;}
 bool wasOff=sleeping; activity=now; sleeping=false;
 if(wasOff){CMD(0x29);wakeKey=(int)k.id;return;}
 if(wakeKey==(int)k.id)return;
 if(gameActive){
  if(gameWakeKey==(int)k.id||k.act==2)return;
  if(k.act==4){if(k.id<2){snake_turn(&snake,k.id==1?-1:1);dirty=true;}return;}
  if(k.id==2&&k.act==1){gameActive=false;menu=1;snake_code_reset(&secret);dirty=true;return;}
  if(k.act==1)return;
  if(k.id==2){if(snake.over)snake_init(&snake,esp_random(),now);else snake_pause(&snake,now);}
  else return;
  dirty=true;return;
 }
 if(k.act==4){
  if(menu==1&&!testMode){
   if(snake_code_press(&secret,k.id,now)){gameActive=true;gameWakeKey=(int)k.id;snake_init(&snake,esp_random(),now);dirty=true;}
  }else snake_code_reset(&secret);
  return;
 }
 if(k.id==2 && k.act==1){
  if(menu==4){menu=1;page=0;wrap(view.text);}else menu=menu?0:1;
  digit=0;snake_code_reset(&secret);dirty=true;return;
 }
 if(k.act==1)return;
 if(testMode){if(k.id==2){testMode=false;dirty=true;}return;}
 char b[64];
 if(!menu){
  if(k.id==0)page++;
  if(k.id==1&&page)page--;
  if(view.from&&(k.id==2||(view.unread&&!view.rx_broadcast))){
   snprintf(b,sizeof(b),"UI %s %u %08lX",k.id==2?"PREV":"READ",view.from,(unsigned long)view.inbox_id);
   submit(b);
  }
  dirty=true;return;
 }
 if(menu==4){
  if(k.id==0)page++;
  else if(k.id==1&&page)page--;
  else if(k.act==0&&view.sent_count){
   if(k.id==2&&can_retry()){
    snprintf(b,sizeof(b),"UI RETRY %u %08lX",view.sent_to,(unsigned long)view.sent_id);submit(b);
   }else submit("UI SENT NEXT");
  }
  dirty=true;return;
 }
 if(menu==1){
  if(k.id!=2)selected=(selected+(k.id==0?1:5))%6;
  else if(selected==5)menu=0;
  else if(selected==4){menu=4;page=0;wrap(view.sent_text);submit("UI SENT");}
  else{value=selected==0?view.id:selected==1?view.ttl:selected==2?view.brightness:view.power;menu=2;digit=0;}
 }else if(menu==3){
  if(k.id==2 && value!=view.id){snprintf(b,sizeof(b),"SET ID %d",value);submit(b);}menu=1;
 }else if(k.id!=2){
  int delta=k.id==1?1:-1;
  if(selected==0){int power10=1;for(unsigned i=digit;i<4;i++)power10*=10;int old=(value/power10)%10;int n=(old+delta+10)%10;value+=(n-old)*power10;}
  else{int lo=selected==1?1:selected==2?10:-15,hi=selected==1?15:selected==2?100:20;value=constrain(value+delta,lo,hi);}
 }else if(selected==0){
  if(++digit==5){if(value<1||value>65534){digit=0;strcpy(menuError,"НЕДОПУСТИМЫЙ ID");noticeUntil=now+1500;}else menu=3;}
 }else{snprintf(b,sizeof(b),"SET %s %d",selected==1?"TTL":selected==2?"BL":"TXP",value);submit(b);submit("SAVE");menu=1;}
 dirty=true;
}
static void task(void *arg) {
 (void)arg;
 spi_bus_config_t bus={.mosi_io_num=LCD_MOSI_GPIO,.miso_io_num=-1,.sclk_io_num=LCD_SCK_GPIO,.quadwp_io_num=-1,.quadhd_io_num=-1,.max_transfer_sz=480};
 ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_CH_AUTO));
 spi_device_interface_config_t dev={.mode=3,.clock_speed_hz=10000000,.spics_io_num=-1,.queue_size=1};
 ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST,&dev,&lcd));initLCD();
 ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,.duty_resolution=LEDC_TIMER_10_BIT,.timer_num=LEDC_TIMER_0,.freq_hz=5000,.clk_cfg=LEDC_AUTO_CLK};
 ESP_ERROR_CHECK(ledc_timer_config(&timer));
 ledc_channel_config_t channel={.gpio_num=LCD_BL_GPIO,.speed_mode=LEDC_LOW_SPEED_MODE,.channel=LEDC_CHANNEL_0,.timer_sel=LEDC_TIMER_0,.duty=818};
 ESP_ERROR_CHECK(ledc_channel_config(&channel));
 clear_frame();text(8,70,"ESP32-C6 MESH",CYAN);text(8,100,"FW 1.4.1",WHITE);flush();delay(1000);
 if(gpio_get_level(BTN_UP_GPIO)==0)testMode=true;
 activity=millis(); uint32_t lastDraw=0;
 for(;;){
  unsigned request=__atomic_exchange_n(&testRequest,0,__ATOMIC_ACQUIRE);
  if(request){testMode=request==1;gameActive=false;snake_code_reset(&secret);dirty=true;activity=millis();sleeping=false;CMD(0x29);}
  display_state_t s;xSemaphoreTake(lock,portMAX_DELAY);s=shared;xSemaphoreGive(lock);
  if(memcmp(&s,&view,sizeof(s))){
   if(s.rx_serial!=seen){seen=s.rx_serial;activity=millis();sleeping=false;CMD(0x29);if(menu!=4){page=0;wrap(s.text);}}
   if(menu==4&&(s.sent_id!=view.sent_id||s.sent_index!=view.sent_index)){page=0;wrap(s.sent_text);}
   if(strcmp(s.notice,view.notice)){noticeUntil=millis()+2000;}
   if(s.conflict&&!view.conflict){activity=millis();sleeping=false;CMD(0x29);}
   view=s;dirty=true;
  }
  Key k;while(xQueueReceive(keys,&k,0)==pdTRUE)key(k);
  if(gameActive&&snake_tick(&snake,millis())){dirty=true;activity=millis();}
  if(menu&&!gameActive&&millis()-activity>=30000){if(menu==4){page=0;wrap(view.text);}menu=0;snake_code_reset(&secret);dirty=true;}
  if((int32_t)(millis()-noticeUntil)>=0)menuError[0]=0;
  __atomic_store_n(&menuFlag,menu!=0,__ATOMIC_RELAXED);
  __atomic_store_n(&gameState,(gameActive?1u:0)|(snake.paused?2u:0)|(snake.over?4u:0)|((uint32_t)snake.score<<16),__ATOMIC_RELAXED);
  unsigned target=millis()-activity>=60000?0:view.brightness;
  unsigned targetDuty=target*1023/100;
  if(fade<targetDuty)fade=min(fade+21,targetDuty);else if(fade>targetDuty)fade=fade>21?max(fade-21,targetDuty):targetDuty;
  ledc_set_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,fade);ledc_update_duty(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0);
  if(!target && !sleeping && !fade){CMD(0x28);sleeping=true;}
  if((dirty || millis()-lastDraw>=1000)&&!sleeping){render();dirty=false;lastDraw=millis();}
  vTaskDelay(pdMS_TO_TICKS(10));
 }
}
void display_start(display_command_fn fn){
submit=fn;shared.brightness=80;lock=xSemaphoreCreateMutex();keys=xQueueCreate(16,sizeof(Key));configASSERT(lock&&keys);configASSERT(xTaskCreate(task,"display",8192,NULL,2,NULL)==pdPASS);}
void display_update(const display_state_t *s){xSemaphoreTake(lock,portMAX_DELAY);shared=*s;xSemaphoreGive(lock);}
void display_button(unsigned id,unsigned act){Key k={id,act};xQueueSend(keys,&k,0);}
void display_test(bool on){__atomic_store_n(&testRequest,on?1u:2u,__ATOMIC_RELEASE);}
bool display_menu_active(){return __atomic_load_n(&menuFlag,__ATOMIC_RELAXED);}
uint32_t display_game_state(void){return __atomic_load_n(&gameState,__ATOMIC_RELAXED);}

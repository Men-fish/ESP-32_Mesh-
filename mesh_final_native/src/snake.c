#include "snake.h"
#include <string.h>
static uint32_t random_next(snake_t *s){uint32_t x=s->random;x^=x<<13;x^=x>>17;x^=x<<5;return s->random=x;}
static bool occupied(const snake_t *s,uint16_t cell){for(unsigned i=0;i<s->length;i++)if(s->body[i]==cell)return true;return false;}
static void place_food(snake_t *s){
 if(s->length==SNAKE_CELLS){s->over=true;s->won=true;return;}
 unsigned start=random_next(s)%SNAKE_CELLS;
 for(unsigned i=0;i<SNAKE_CELLS;i++){uint16_t cell=(uint16_t)((start+i)%SNAKE_CELLS);if(!occupied(s,cell)){s->food=cell;return;}}
}
static unsigned interval(const snake_t *s){unsigned reduction=(s->score/3)*10;return reduction>=130?90:220-reduction;}
void snake_init(snake_t *s,uint32_t seed,uint32_t now){
 memset(s,0,sizeof(*s));s->length=4;s->random=seed?seed:0x6c6f6361;
 for(unsigned i=0;i<4;i++)s->body[i]=(SNAKE_HEIGHT/2)*SNAKE_WIDTH+SNAKE_WIDTH/2-i;
 s->next_step=now+220;place_food(s);
}
void snake_turn(snake_t *s,int relative){
 if(s->over||s->paused||s->turned||!relative)return;
 s->direction=(uint8_t)((s->direction+(relative>0?1:3))%4);s->turned=true;
}
void snake_pause(snake_t *s,uint32_t now){if(!s->over){s->paused=!s->paused;s->next_step=now+interval(s);}}
bool snake_tick(snake_t *s,uint32_t now){
 if(s->over||s->paused||(int32_t)(now-s->next_step)<0)return false;
 s->next_step=now+interval(s);s->turned=false;
 int x=s->body[0]%SNAKE_WIDTH,y=s->body[0]/SNAKE_WIDTH;
 const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};x+=dx[s->direction];y+=dy[s->direction];
 if(x<0||x>=SNAKE_WIDTH||y<0||y>=SNAKE_HEIGHT){s->over=true;return true;}
 uint16_t head=(uint16_t)(y*SNAKE_WIDTH+x);bool eat=head==s->food;
 unsigned check=s->length-(eat?0:1);
 for(unsigned i=0;i<check;i++)if(s->body[i]==head){s->over=true;return true;}
 unsigned length=s->length+(eat?1:0);
 memmove(s->body+1,s->body,(length-1)*sizeof(s->body[0]));s->body[0]=head;s->length=(uint16_t)length;
 if(eat){s->score++;place_food(s);}return true;
}
void snake_code_reset(snake_code_t *s){memset(s,0,sizeof(*s));}
bool snake_code_press(snake_code_t *s,unsigned key,uint32_t now){
 if(key>1){snake_code_reset(s);return false;}
 if(s->count&&(uint32_t)(now-s->last)>2500)s->count=0;
 s->last=now;
 if(s->count==5){memmove(s->keys,s->keys+1,4);s->count=4;}
 s->keys[s->count++]=(uint8_t)key;
 static const uint8_t pattern[]={1,1,0,0,1};
 if(s->count==5&&!memcmp(s->keys,pattern,5)){snake_code_reset(s);return true;}return false;
}

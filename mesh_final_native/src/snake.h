#ifndef SNAKE_H
#define SNAKE_H
#include <stdint.h>
#include <stdbool.h>
#define SNAKE_WIDTH 20
#define SNAKE_HEIGHT 16
#define SNAKE_CELLS (SNAKE_WIDTH*SNAKE_HEIGHT)
typedef struct {
 uint16_t body[SNAKE_CELLS],length,food,score;
 uint8_t direction;
 bool paused,over,won,turned;
 uint32_t random,next_step;
} snake_t;
typedef struct { uint8_t keys[5],count;uint32_t last; } snake_code_t;
void snake_init(snake_t *,uint32_t,uint32_t);
void snake_turn(snake_t *,int);
void snake_pause(snake_t *,uint32_t);
bool snake_tick(snake_t *,uint32_t);
void snake_code_reset(snake_code_t *);
bool snake_code_press(snake_code_t *,unsigned,uint32_t);
#endif

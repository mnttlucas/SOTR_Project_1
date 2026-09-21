#ifndef CAB_H
#define CAB_H

#include <stdint.h>
#include <pthread.h>

#define CAB_BUFFER_MAX 5
#define CAB_BUFFER_SIZE 4096
#define CAB_BUFFER_TYPE uint8_t

typedef struct buf
{
	uint8_t use;
	CAB_BUFFER_TYPE *data;
} buf;

typedef struct cab
{
	pthread_mutex_t lock;
	buf bufs[CAB_BUFFER_MAX];
	uint8_t mrb;
} cab;

uint8_t find_read(cab *c);
void finish_read(cab *c, uint8_t i);
uint8_t find_write(cab *c);
void finish_write(cab *c, uint8_t i);
cab *init_cab();
void free_cab(cab *c);

#endif /* CAB_H */
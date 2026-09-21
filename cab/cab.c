#include <stdlib.h>
#include <string.h>

#include "cab.h"

uint8_t find_read(cab *c)
{
	pthread_mutex_lock(&c->lock);
	uint8_t i = c -> mrb;
	(c -> bufs)[i].use++;
	pthread_mutex_unlock(&c->lock);
	return(i);
}

void finish_read(cab *c, uint8_t i)
{
	pthread_mutex_lock(&c->lock);
	(c -> bufs)[i].use--;
	pthread_mutex_unlock(&c->lock);
}

uint8_t find_write(cab *c)
{
	pthread_mutex_lock(&c->lock);
	uint8_t i = c -> mrb;
	do
	{
		i = (i + 1) % CAB_BUFFER_MAX;
	}
	while((c -> bufs)[i].use);
	(c -> bufs)[i].use = 1;
	pthread_mutex_unlock(&c->lock);
	return(i);
}

void finish_write(cab *c, uint8_t i)
{
	pthread_mutex_lock(&c->lock);
	c -> mrb = i;
	(c -> bufs)[i].use = 0;
	pthread_mutex_unlock(&c->lock);
}

cab *init_cab()
{
	cab *c = malloc(sizeof(cab));
	c -> mrb = 0;
	pthread_mutex_init(&(c->lock), NULL);
	for(uint8_t i = 0; i < CAB_BUFFER_MAX; i++)
	{
		c -> bufs[i].data = malloc(sizeof(CAB_BUFFER_TYPE) * CAB_BUFFER_SIZE); // The parenthesis () were making a segfault for some reason (wtf?)
		c -> bufs[i].use = 0;	
	}
	return(c);
}

void free_cab(cab *c)
{
	pthread_mutex_lock(&c->lock);	// Ensure we only delete the cab once nobody is using it
	for(uint8_t i = 0; i < CAB_BUFFER_MAX; i++)
	{
		free((c -> bufs)[i].data);
	}
	free(c);
}
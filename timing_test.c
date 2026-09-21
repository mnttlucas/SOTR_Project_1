/* TODO 
 *
 * T1 : record audio samples + low-pass filter
 *
 * T2 : fft 		(save result in another cab?)
 * T3 : accelerating vs decelerating
 * T4 : speed			(need fft)
 * T5 : bearing issues	(need fft)
 *  the state of the system
 * 
 * T6 : displaying database > set of variables that represent
 */

#define _GNU_SOURCE /* Must precede #include <sched.h> for sched_setaffinity */

#include <stdio.h>
#include <pthread.h>
#include <sys/mman.h>
#include <time.h>
#include <SDL2/SDL.h>
#include <stdio.h>
#include <math.h>
#include <complex.h>
#include <signal.h>

#include "main.h"
#include "./cab/cab.h"
#include "./fft/fft.h"

cab cab_audio, cab_fft;
rtdb db;

CAB_BUFFER_TYPE samples[CAB_BUFFER_SIZE];
int samples_index = 0;

volatile sig_atomic_t running = 1;

int display_fft = 1;
int display_db = 1;
int display_period = PERIOD_DISPLAY_MS;

pthread_mutex_t lock_record;
pthread_cond_t cond_record;

/*
	Helper functions
*/

void sigint_handler(int sig) {
    running = 0;
}

void sleep_ms(int ms)
{
	struct timespec ts;
	ts.tv_sec = ms / 1000;
	ts.tv_nsec = (ms % 1000) * 1000000;
	nanosleep(&ts, NULL);
}

void audioCaptureCallback(void* userdata, Uint8* stream, int len) {
    if (samples_index + len / sizeof(CAB_BUFFER_TYPE) < CAB_BUFFER_SIZE) {
        memcpy(&samples[samples_index], stream, len);
        samples_index += len / sizeof(CAB_BUFFER_TYPE);
    } else {
        pthread_mutex_lock(&lock_record);
		memcpy(&samples[samples_index], stream, CAB_BUFFER_SIZE - samples_index);
        uint8_t buf = find_write(&cab_audio);
        memcpy(cab_audio.bufs[buf].data, samples, CAB_BUFFER_SIZE);
        samples_index = 0;
        finish_write(&cab_audio, buf);
        pthread_cond_broadcast(&cond_record);
        pthread_mutex_unlock(&lock_record);
    }
}

struct timespec TsAdd(struct timespec ts, struct timespec tp)
{
    ts.tv_sec += tp.tv_sec;
    ts.tv_nsec += tp.tv_nsec;

    if (ts.tv_nsec >= 1000000000) // Handle overflow
    {
        ts.tv_nsec -= 1000000000;
        ts.tv_sec++;
    }

    return ts;
}


void *task_record_samples(void *arg)
{
    if(SDL_Init(SDL_INIT_AUDIO) < 0)
    {
        fprintf(stderr, "Could not initialize SDL, %s\n", SDL_GetError());
        return (void *)-1;
    }

    SDL_AudioSpec record, obtainedRecord;
    SDL_zero(record);
    record.freq = AUDIO_SAMPLE_RATE;
    record.format = AUDIO_FORMAT;
    record.channels = AUDIO_CHANNELS;
    record.samples = 1024;
    record.callback = audioCaptureCallback;

    SDL_AudioDeviceID recordDevice = SDL_OpenAudioDevice(NULL, 1, &record, &obtainedRecord, 0 /*Dont allow format changes since we expect only uint16*/);
    if(!recordDevice)
    {
        fprintf(stderr, "Failed to open audio capture device, %s\n", SDL_GetError());
        SDL_Quit();
        return (void *)-1;
    }
    printf("Successfully opened audio device\n");

	// thread next activation time (absolute) and thread period
	struct timespec ts, tp; 

    // Set thread period
    tp.tv_sec = 0;
    tp.tv_nsec = 1000 * 1000 * PERIOD_RECORD_MS;

    // Set absolute activation time of first instance 
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);
struct timespec begin, end;
    double elapsed1, elapsed2;
	while (running)
    {
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

		// Record audio samples and put it in cab
        clock_gettime(CLOCK_REALTIME, &begin);
        SDL_PauseAudioDevice(recordDevice, 0);
        clock_gettime(CLOCK_REALTIME, &end);
        elapsed1 = (end.tv_sec - begin.tv_sec) * 1e9 + (end.tv_nsec - begin.tv_nsec);


        sleep_ms(100);

        clock_gettime(CLOCK_REALTIME, &begin);
        SDL_PauseAudioDevice(recordDevice, 1);
        clock_gettime(CLOCK_REALTIME, &end);
        elapsed2 = (end.tv_sec - begin.tv_sec) * 1e9 + (end.tv_nsec - begin.tv_nsec);
        printf("time: %f\n", elapsed1 + elapsed2);

	}
    return(NULL);
}


/*
	Main
*/

int main(int argc, char **argv)
{
	cab_audio = *init_cab();
    cab_fft = *init_cab();
	printf("Starting...\n");

	// Create Tasks
    pthread_t rec_id, fft_id, accel_id, speed_id, bearing_id, display_id;
    struct sched_param rec_parm, fft_parm, accel_parm, speed_parm, bearing_parm, display_parm;
    pthread_attr_t rec_attr, fft_attr, accel_attr, speed_attr, bearing_attr, display_attr;

    // Lock memory 
    mlockall(MCL_CURRENT | MCL_FUTURE);

    // Create rec task
    pthread_attr_init(&rec_attr);
    pthread_attr_setinheritsched(&rec_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&rec_attr, SCHED_FIFO);
    rec_parm.sched_priority = PRIO_RECORD;
    pthread_attr_setschedparam(&rec_attr, &rec_parm);
    pthread_create(&rec_id, &rec_attr, task_record_samples, NULL);

    // Set up signal handler for killing the program
    struct sigaction sa;
    sa.sa_handler = sigint_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);

    pthread_join(rec_id, NULL);

	return(0);
}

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

// Function to reconstruct float array from uint8 buffer
void reconstructAmplitudes(uint8_t* buffer, float* Ak) {

    // Reconstruct each float value from 4 consecutive bytes
    for(int i = 0; i < CAB_BUFFER_SIZE/4; i++) {
        // Create a float pointer that points to where we want to store the result
        float *amp = &Ak[i];
        
        // Create a pointer to treat this float memory as bytes
        uint8_t *bytes = (uint8_t*)amp;
        
        // Copy the 4 bytes from the buffer into the float memory
        // Assuming little-endian architecture
        int base_idx = i * 4;
        bytes[0] = buffer[base_idx];
        bytes[1] = buffer[base_idx + 1];
        bytes[2] = buffer[base_idx + 2];
        bytes[3] = buffer[base_idx + 3];
    }
}

void display_fft_results(float *fk, float *Ak, int N) {
    float freq_resolution = fk[1] - fk[0];
    float nyquist_freq = fk[N/2];
    // Calculate number of bins
    int num_bins = ceil(BINS_PER_OCTAVE * log2(MAX_FREQ / MIN_FREQ));
    float *bin_sum = (float *)calloc(num_bins, sizeof(float));
    int *bin_count = (int *)calloc(num_bins, sizeof(float));
    
    if (bin_sum == NULL || bin_count == NULL) {
        fprintf(stderr, "Memory allocation failed\n");
        free(bin_sum);
        free(bin_count);
        return;
    }

    // Populate bins
    for (int k = 0; k <= N/2; k++) {
        float freq = fk[k];
        if (freq < MIN_FREQ || freq > MAX_FREQ) continue;
        int bin_index = floor(BINS_PER_OCTAVE * log2(freq / MIN_FREQ));
        if (bin_index >= 0 && bin_index < num_bins) {
            bin_sum[bin_index] += Ak[k];
            bin_count[bin_index]++;
        }
    }

    // Find maximum dB value for scaling
    float max_db = 60;
    float min_db = 0;  // Set minimum dB threshold
    const int BAR_WIDTH = 80;  // Maximum width of visualization bar
    
    // First pass to find max dB
    for (int i = 0; i < num_bins; i++) {
        if (bin_count[i] > 0) {
            float avg_amplitude = bin_sum[i] / bin_count[i];
            float db = 20 * log10(avg_amplitude);
            if (db > max_db) max_db = db;
        }
    }

    // Display results with bar visualization
    for (int i = 0; i < num_bins; i++) {
        if (bin_count[i] > 0) {
            float avg_amplitude = bin_sum[i] / bin_count[i];
            float db = 20 * log10(avg_amplitude);
            float lower_freq = MIN_FREQ * pow(2, (float)i / BINS_PER_OCTAVE);
            float upper_freq = MIN_FREQ * pow(2, (float)(i+1) / BINS_PER_OCTAVE);
            float center_freq = sqrt(lower_freq * upper_freq);
            
            // Calculate bar length (scale db to 0-BAR_WIDTH range)
            int bar_length = (int)((db - min_db) / (max_db - min_db) * BAR_WIDTH);
            if (bar_length < 0) bar_length = 0;
            if (bar_length > BAR_WIDTH) bar_length = BAR_WIDTH;
            
            // Print frequency, dB value, and bar
            printf("Freq: %6.1f Hz | %6.1f dB |", center_freq, db);
            for (int j = 0; j < bar_length; j++) {
                printf("█");
            }
            printf("\n");
        }
    }

    free(bin_sum);
    free(bin_count);
}

int is_number(const char* str) {
    while (*str) {
        if (*str < '0' || *str > '9')
            return 0;
        str++;
    }
    return 1;
}

/*
	Tasks
*/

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

	while (running)
    {
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

		// Record audio samples and put it in cab
        SDL_PauseAudioDevice(recordDevice, 0);
        sleep_ms(100);
        SDL_PauseAudioDevice(recordDevice, 1);

	}
    return(NULL);
}

void *task_fft(void *arg)
{
	// thread next activation time (absolute) and thread period
	struct timespec ts, tp; 

    // Set thread period
    tp.tv_sec = 0;
    tp.tv_nsec = 1000 * 1000 * PERIOD_FFT_MS;

    // Set absolute activation time of first instance 
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);

	while (running)
    {
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

        //printf("Computing fft...");

        int N=0;	// Number of samples to take
		int k=0; 	// General counter
		float * fk; /* Pointer to array with frequencies */
		float * Ak; /* Pointer to array with amplitude for frequency fk[i] */
		complex double * x; /* Pointer to array of complex values for samples and FFT */

        uint8_t buf_audio = find_read(&cab_audio);
		uint16_t * sampleVector = (uint16_t *)cab_audio.bufs[buf_audio].data; // Vector of samples 
	
		/* Get the vector size, making sure it is a power of two */
		for(N=1; pow(2,N) < CAB_BUFFER_SIZE; N++);
		N--;
		N=(int)pow(2,N);
		
		/* Allocate memory for  samples, frequency and amplitude vectors */
		x = (complex double *)malloc(N * sizeof(complex double)); /* Array for samples and FFT output */
		fk = (float *)malloc(N * sizeof(float)); 	/* Array with frequencies */
		Ak = (float *)malloc(N * sizeof(float)); 	/* Array with amplitude for frequency fk[i] */
				
		/* Copy samples to complex input vector */
		for(k=0; k<N;k++) {
			x[k] = sampleVector[k] - pow(2,15); // COnvert from uint16 to double, we need to subtrat 2^5
		}

        finish_read(&cab_audio, buf_audio);
				
		/* Compute FFT and the amplitude at each frequency*/
		fftCompute(x, N);
		fftGetAmplitude(x,N,AUDIO_SAMPLE_RATE, fk, Ak);

        //display_fft_results(fk, Ak, N);
        
		// Make the result available to other tasks through a cab (we store the floats in the uint8 buffer)
        uint8_t buf_fft = find_write(&cab_fft);

        // We have N/2 + 1 amplitude values (including DC component)
        // Each float (4 bytes) will be split into 4 uint8_t values
        for(int i = 0; i <= N/2; i++) {
            // Get the float value
            float amp = Ak[i];
            
            // Create a pointer to treat the float as an array of bytes
            uint8_t *bytes = (uint8_t*)&amp;
            
            // Copy the 4 bytes of the float into the buffer
            // Assuming little-endian architecture
            int base_idx = i * 4;  // Each float takes 4 positions in the buffer
            if(base_idx + 3 < CAB_BUFFER_SIZE) {  // Make sure we don't overflow
                cab_fft.bufs[buf_fft].data[base_idx]     = bytes[0];
                cab_fft.bufs[buf_fft].data[base_idx + 1] = bytes[1];
                cab_fft.bufs[buf_fft].data[base_idx + 2] = bytes[2];
                cab_fft.bufs[buf_fft].data[base_idx + 3] = bytes[3];
            }
        }

        // Fill remaining buffer space with zeros if any
        for(int i = ((N/2 + 1) * 4); i < CAB_BUFFER_SIZE; i++) {
            cab_fft.bufs[buf_fft].data[i] = 0;
        }
    
        finish_write(&cab_fft, buf_fft);
	}
}

void *task_accel(void *arg)
{
    struct timespec ts, tp;
    tp.tv_sec = 0;
    tp.tv_nsec = 1000 * 1000 * PERIOD_ACCEL_MS;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);

    // Circular buffer to store the power values
    double power_history[POWER_HISTORY_SIZE] = {0};
    int power_index = 0;

    while (running)
    {
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

        uint8_t cab_buffer_idx = find_read(&cab_audio);
        uint16_t *sampleVector = (uint16_t *)cab_audio.bufs[cab_buffer_idx].data;
        double total_power = 0;
        int numSamples = CAB_BUFFER_SIZE / sizeof(uint16_t);

        // Calculate power for the whole buffer
        for(int i = 0; i < numSamples; i++) {
            int16_t signedSample = (int16_t)(sampleVector[i] - 32768);
            total_power += (double)(signedSample * signedSample);
        }

        // Store the calculated power in the circular buffer
        power_history[power_index] = total_power;
        power_index = (power_index + 1) % POWER_HISTORY_SIZE;

        finish_read(&cab_audio, cab_buffer_idx);

        // Calculate averages only when we have filled the buffer
        if (power_history[POWER_HISTORY_SIZE - 1] != 0) {
            double avg_recent = 0, avg_older = 0;
            int half_size = POWER_HISTORY_SIZE / 2;

            // Calculate average of the most recent half
            for (int i = 0; i < half_size; i++) {
                avg_recent += power_history[(power_index - 1 - i + POWER_HISTORY_SIZE) % POWER_HISTORY_SIZE];
            }
            avg_recent /= half_size;

            // Calculate average of the older half
            for (int i = half_size; i < POWER_HISTORY_SIZE; i++) {
                avg_older += power_history[(power_index - 1 - i + POWER_HISTORY_SIZE) % POWER_HISTORY_SIZE];
            }
            avg_older /= half_size;

            float threshold = 2;
            if(avg_recent > avg_older * threshold) {
                //printf("Motor is accelerating (Avg Power: %.2f -> %.2f)\n", avg_older, avg_recent);
                db.accel = 1; // Atomic operation, no need for a mutex
            } else if(avg_older > avg_recent * threshold) {
                //printf("Motor is decelerating (Avg Power: %.2f -> %.2f)\n", avg_older, avg_recent);
                db.accel = -1;
            } else {
                //printf("Motor speed stable (Avg Power: %.2f -> %.2f)\n", avg_older, avg_recent);
                db.accel = 0;
            }
        }
    }
    return NULL;
}

void *task_speed(void *arg)
{
	// thread next activation time (absolute) and thread period
	struct timespec ts, tp; 

    // Set thread period
    tp.tv_sec = 0;
    tp.tv_nsec = 1000 * 1000 * PERIOD_SPEED_MS;

    // Set absolute activation time of first instance 
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);

	while (running)
    {
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

		//printf("Calculating motor speed...\n");

        // Get fft data:
        float *Ak = (float *)malloc(CAB_BUFFER_SIZE); 

        uint8_t buf_fft = find_read(&cab_fft);
        reconstructAmplitudes(cab_fft.bufs[buf_fft].data, Ak);
        finish_read(&cab_fft, buf_fft);

        // Find the peak frequency, withing the motor's operating range (2k-5kHz)
        float max_value = 0;
        uint16_t max_i;
        float frequency_step = 2*AUDIO_SAMPLE_RATE/CAB_BUFFER_SIZE; 
        for(int i = 2000/frequency_step; i < 5000/frequency_step; i++){
            if(Ak[i] > max_value){
                max_value = Ak[i];
                max_i = i;
            }
        }
        float peak_frequency = max_i * frequency_step;
        db.speed = peak_frequency; // Atomic operation, we dont need a mutex (i think)
        //printf("Speed is %f\n", peak_frequency);
	}
}

void *task_bearing(void *arg)
{
	// thread next activation time (absolute) and thread period
	struct timespec ts, tp; 

    // Set thread period
    tp.tv_sec = 0;
    tp.tv_nsec = 1000 * 1000 * PERIOD_BEARING_MS;

    // Set absolute activation time of first instance 
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);

	while (running)
    {
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);

		//printf("Checking for bearing issues...\n");

        // Get fft data:
        float *Ak = (float *)malloc(CAB_BUFFER_SIZE); 

        uint8_t buf_fft = find_read(&cab_fft);
        reconstructAmplitudes(cab_fft.bufs[buf_fft].data, Ak);
        finish_read(&cab_fft, buf_fft);

        // Find the peak amplitude bellow 1000 hz
        float frequency_step = 2*AUDIO_SAMPLE_RATE/CAB_BUFFER_SIZE; 

        float max_value_low_freq = 0;
        for(int i = 0; i < 1000/frequency_step; i++){
            if(Ak[i] > max_value_low_freq){
                max_value_low_freq = Ak[i];
            }
        }

        float max_value_high_freq = 0;
        for(int i = 1000/frequency_step; i < CAB_BUFFER_SIZE/4; i++){
            if(Ak[i] > max_value_high_freq){
                max_value_high_freq = Ak[i];
            }
        }
        //printf("Low: %f, High: %f\n", max_value_low_freq, max_value_high_freq);
        if(max_value_low_freq > 100 && max_value_low_freq * 0.2 > max_value_high_freq){
            db.bearing_issue = 1;   
        } else {
            db.bearing_issue = 0;   
        }
	}
}

void *task_display(void *arg)
{
	// thread next activation time (absolute) and thread period
	struct timespec ts, tp; 

    // Set thread period
    tp.tv_sec = display_period / 1000;
    tp.tv_nsec = 1000 * 1000 * (display_period % 1000);

    // Set absolute activation time of first instance 
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts = TsAdd(ts, tp);
struct timespec begin, end;
    double elapsed;
	while (running)
    {
                
		// Wait until next cycle and update next activation time 
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        ts = TsAdd(ts, tp);
clock_gettime(CLOCK_REALTIME, &begin);
		// Do work...
		//printf("Displaying data...\n");

		float fk[CAB_BUFFER_SIZE/4]; /* Pointer to array with frequencies */
		float Ak[CAB_BUFFER_SIZE/4]; /* Pointer to array with amplitude for frequency fk[i] */

        uint8_t buf_fft = find_read(&cab_fft);
        reconstructAmplitudes(cab_fft.bufs[buf_fft].data, Ak);
        finish_read(&cab_fft, buf_fft);

        // Reconstruct the frequencies
        float frequency_step = 2*AUDIO_SAMPLE_RATE/CAB_BUFFER_SIZE; 
        for(int i = 0; i < CAB_BUFFER_SIZE/4; i++){
            fk[i] = i * frequency_step;
        }

        if(display_fft){
            display_fft_results(fk, Ak, CAB_BUFFER_SIZE/4);
        }

        if(display_db){
            printf("Motor speed: %d\n", db.speed);
            printf("Bearing state: %s\n", db.bearing_issue == 0 ? "Running fine" : "Issues detected!");
            if(db.accel == -1) printf("Motor is decelerating...\n");
            if(db.accel == 0) printf("Motor speed stable\n");
            if(db.accel == 1) printf("Motor is acceletaring...\n");
        }


        clock_gettime(CLOCK_REALTIME, &end);
        elapsed = (end.tv_sec - begin.tv_sec) * 1e9 + (end.tv_nsec - begin.tv_nsec);
        printf("time: %f\n", elapsed);
	}
}

/*
	Main
*/

int main(int argc, char **argv)
{
    if (argc > 1) {
        for (int i = 1; i < argc; i++) {
            if (!strcmp(argv[i], "--fft")) {
                display_db = 0;
            }
            else if (!strcmp(argv[i], "--db")) {
                display_fft = 0;
            }
            else if (is_number(argv[i])) {
                display_period = atoi(argv[i]);
            }
            else {
                printf("Usage: %s [--fft|--db] [display_period]\n", argv[0]);
                return 1;
            }
        }
    }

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

    // Create fft task
    pthread_attr_init(&fft_attr);
    pthread_attr_setinheritsched(&fft_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&fft_attr, SCHED_FIFO);
    fft_parm.sched_priority = PRIO_FFT;
    pthread_attr_setschedparam(&fft_attr, &fft_parm);
    pthread_create(&fft_id, &fft_attr, task_fft, NULL);

	// Create accel task
    pthread_attr_init(&accel_attr);
    pthread_attr_setinheritsched(&accel_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&accel_attr, SCHED_FIFO);
    accel_parm.sched_priority = PRIO_ACCEL;
    pthread_attr_setschedparam(&accel_attr, &accel_parm);
    pthread_create(&accel_id, &accel_attr, task_accel, NULL);

	// Create speed task
    pthread_attr_init(&speed_attr);
    pthread_attr_setinheritsched(&speed_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&speed_attr, SCHED_FIFO);
    speed_parm.sched_priority = PRIO_SPEED;
    pthread_attr_setschedparam(&speed_attr, &speed_parm);
    pthread_create(&speed_id, &speed_attr, task_speed, NULL);

	// Create bearing task
    pthread_attr_init(&bearing_attr);
    pthread_attr_setinheritsched(&bearing_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&bearing_attr, SCHED_FIFO);
    bearing_parm.sched_priority = PRIO_BEARING;
    pthread_attr_setschedparam(&bearing_attr, &bearing_parm);
    pthread_create(&bearing_id, &bearing_attr, task_bearing, NULL);

    // Create display task
    pthread_attr_init(&display_attr);
    pthread_attr_setinheritsched(&display_attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&display_attr, SCHED_FIFO);
    display_parm.sched_priority = PRIO_DISPLAY;
    pthread_attr_setschedparam(&display_attr, &display_parm);
    pthread_create(&display_id, &display_attr, task_display, NULL);

    // Set up signal handler for killing the program
    struct sigaction sa;
    sa.sa_handler = sigint_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);

    pthread_join(rec_id, NULL);
    pthread_join(fft_id, NULL);
    pthread_join(accel_id, NULL);
    pthread_join(speed_id, NULL);
    pthread_join(bearing_id, NULL);
    pthread_join(display_id, NULL);

	return(0);
}

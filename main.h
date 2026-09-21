#ifndef MAIN_H
#define MAIN_H

// Audio data
#define AUDIO_CHANNELS 1
#define AUDIO_FORMAT AUDIO_U16
#define AUDIO_SAMPLE_RATE 44100
#define AUDIO_DURATION_MS 100

// Task periods - adjust accordingly
#define PERIOD_RECORD_MS 120	
#define PERIOD_FFT_MS 240 
#define PERIOD_ACCEL_MS 120
#define PERIOD_SPEED_MS 240 
#define PERIOD_BEARING_MS 960
#define PERIOD_DISPLAY_MS 480 

// Task priorities - adjust accordingly
#define PRIO_RECORD 90
#define PRIO_FFT 80
#define PRIO_ACCEL 50
#define PRIO_SPEED 50
#define PRIO_BEARING 60
#define PRIO_DISPLAY 10

// Other
#define POWER_HISTORY_SIZE 8
#define MIN_FREQ 20.0  // Minimum frequency of interest (Hz)
#define MAX_FREQ 10000.0  // Maximum frequency of interest (Hz)
#define BINS_PER_OCTAVE 5  // Number of bins per octave

typedef struct rtdb {
	uint16_t speed;
	uint8_t bearing_issue;
	int8_t accel;
} rtdb;

#endif /* MAIN_H */
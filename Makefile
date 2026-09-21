# Get compile/link flags from sdl2-config to assure portability
SDL2_CONFIG = sdl2-config
CFLAGS = $(shell $(SDL2_CONFIG) --cflags)
LDFLAGS = $(shell $(SDL2_CONFIG) --libs)
# Add other flags if necessary
LDFLAGS += -lm -pthread
CFLAGS += -g

TARGET = main
OBJECTS = main.o fft/fft.o cab/cab.o

CC = gcc

all: $(TARGET)

$(TARGET): $(OBJECTS) 
	$(CC) -o $(TARGET) $(OBJECTS) $(LDFLAGS) 
	
main.o: main.c main.h cab/cab.h fft/fft.h
	$(CC) $(CFLAGS) -c main.c -o main.o

fft/fft.o: fft/fft.c fft/fft.h
	$(CC) $(CFLAGS) -c fft/fft.c -o fft/fft.o

cab/cab.o: cab/cab.c cab/cab.h
	$(CC) $(CFLAGS) -c cab/cab.c -o cab/cab.o

clean:
	rm -f main.o fft/fft.o cab/cab.o $(TARGET)

run: $(TARGET)
	clear
	sudo ./$(TARGET)
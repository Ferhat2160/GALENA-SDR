# Host tests of the neural noise reduction (NR Model NEURAL):   make -f Makefile.nr
# test_audio_proc needs the neural sources too, because audio_proc.c calls into them.
FT8 = ../third_party/ft8_lib
HN  = ../third_party/hamnoise
CC ?= cc
CFLAGS = -O2 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter -I../dsp -I../decoders -I$(FT8) -I$(HN)/include -DCOOEE_HN=1 -DCOOEE_CNR=1
NR_SRC = ../dsp/ap_hamnoise.c ../dsp/ap_hamnoise_net.c ../dsp/ap_cnr.c $(HN)/src/denoise_audio.c $(HN)/src/denoise_gru.c
FFT    = $(FT8)/fft/kiss_fft.c $(FT8)/fft/kiss_fftr.c
AP_SRC = ../dsp/audio_proc.c ../dsp/noise_blanker.c $(FFT) $(NR_SRC)

all: test
test: test_cnr test_neural test_audio_proc
	./test_cnr && ./test_neural && ./test_audio_proc
test_cnr: test_cnr.c cnr_golden.h ../dsp/ap_cnr.c ../dsp/ap_cnr.h ../dsp/ap_cnr_cfg.h ../dsp/ap_cnr_q8.h
	$(CC) $(CFLAGS) test_cnr.c ../dsp/ap_cnr.c $(FFT) -lm -o $@
test_neural: test_neural.c $(AP_SRC) ../dsp/ap_nr.c ../dsp/audio_proc.h
	$(CC) $(CFLAGS) test_neural.c $(AP_SRC) ../dsp/ap_nr.c -lm -o $@
test_audio_proc: test_audio_proc.c $(AP_SRC) ../dsp/ap_nr.c ../dsp/audio_proc.h ../dsp/noise_blanker.h
	$(CC) $(CFLAGS) test_audio_proc.c $(AP_SRC) -lm -o $@

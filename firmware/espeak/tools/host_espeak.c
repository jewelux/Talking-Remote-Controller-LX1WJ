/* PC check of EspeakTTS: speaks text with the library's sources and data, as the
 * firmware does, and writes a 22050 Hz WAV. Prints the time to the first audio.
 *   host_espeak OUT.wav RATE_WPM "text" */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "espeak-ng/espeak_ng.h"
#include "espeak-ng/speak_lib.h"
#include "espeak_data.h"

static FILE *g_out;
static long g_samples;
static double g_t0, g_first = -1;

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

static int on_synth(short *wav, int n, espeak_EVENT *ev) {
    (void)ev;
    if (wav && n > 0) {
        if (g_first < 0) g_first = now_ms() - g_t0;
        fwrite(wav, 2, n, g_out);
        g_samples += n;
    }
    return 0;
}

static void put32(FILE *f, uint32_t v) { fwrite(&v, 4, 1, f); }
static void put16(FILE *f, uint16_t v) { fwrite(&v, 2, 1, f); }

int main(int argc, char **argv) {
    if (argc != 4) { fprintf(stderr, "host_espeak OUT.wav RATE \"text\"\n"); return 2; }
    g_out = fopen(argv[1], "wb");
    fseek(g_out, 44, SEEK_SET);
    double t = now_ms();
    espk_vfs_set("/espeak", espeak_data_files, ESPEAK_DATA_FILES);
    espeak_ng_InitializePath("/espeak");
    espeak_ng_STATUS s = espeak_ng_Initialize(NULL);
    if (s != ENS_OK) { fprintf(stderr, "init %x\n", s); return 1; }
    s = espeak_ng_InitializeOutput(ENOUTPUT_MODE_SYNCHRONOUS, 10, NULL);
    if (s != ENS_OK) { fprintf(stderr, "output %x\n", s); return 1; }
    espeak_SetSynthCallback(on_synth);
    s = espeak_ng_SetVoiceByName("gmw/en-US");
    if (s != ENS_OK) { fprintf(stderr, "voice %x\n", s); return 1; }
    espeak_SetParameter(espeakRATE, atoi(argv[2]), 0);
    fprintf(stderr, "init %.1f ms\n", now_ms() - t);
    g_t0 = now_ms();
    espeak_Synth(argv[3], strlen(argv[3]) + 1, 0, POS_CHARACTER, 0, espeakCHARS_AUTO, NULL, NULL);
    fprintf(stderr, "first audio %.2f ms, all %.1f ms for %.2f s\n", g_first, now_ms() - g_t0, g_samples / 22050.0);
    fseek(g_out, 0, SEEK_SET);
    fwrite("RIFF", 1, 4, g_out); put32(g_out, 36 + g_samples * 2); fwrite("WAVEfmt ", 1, 8, g_out);
    put32(g_out, 16); put16(g_out, 1); put16(g_out, 1); put32(g_out, 22050); put32(g_out, 44100);
    put16(g_out, 2); put16(g_out, 16); fwrite("data", 1, 4, g_out); put32(g_out, g_samples * 2);
    fclose(g_out);
    return 0;
}

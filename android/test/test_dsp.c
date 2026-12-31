// Host check of the native DSP (no device):
//   J=$(dirname $(dirname $(readlink -f $(which javac))))/include
//   gcc -O2 -I test -I "$J" -I "$J/linux" test/test_dsp.c -lm -o /tmp/test_dsp && /tmp/test_dsp
#include <assert.h>
#include <stdio.h>
#include "../jni/soniccam_native.c"

typedef struct { void *p; } Arr;
static jbyte *get_bytes(JNIEnv *e, jbyteArray a, jboolean *c) { (void)e; (void)c; return ((Arr *)a)->p; }
static void rel_bytes(JNIEnv *e, jbyteArray a, jbyte *p, jint m) { (void)e; (void)a; (void)p; (void)m; }
static void set_floats(JNIEnv *e, jfloatArray a, jsize s, jsize n, const jfloat *v) {
    (void)e; memcpy((float *)((Arr *)a)->p + s, v, (size_t)n * sizeof(float));
}

#define FRAMES (NFFT * 6 + 4)
static uint8_t raw[FRAMES * FRAME_LEN];
static float heat[GRID_P], stats[6], spec[64];

static float band_lo, band_hi; // 0 = +-800 Hz around the tone

// Plane-ish wave from a point at (tx,ty)*z, plus independent noise per mic
static void run(float hz, float tx, float ty, float noise) {
    static const struct JNINativeInterface_ fn = {
        .GetByteArrayElements = get_bytes, .ReleaseByteArrayElements = rel_bytes,
        .SetFloatArrayRegion = set_floats };
    const struct JNINativeInterface_ *env = &fn;
    float z = 1.0f, c = 343.0f;
    srand(1);
    for (int n = 0; n < FRAMES; n++) {
        uint8_t *f = raw + n * FRAME_LEN;
        f[0] = 0xAA; f[1] = 0x55;
        for (int m = 0; m < 64; m++) {
            float dx = tx * z - MIC_X[m], dy = ty * z - MIC_Y[m];
            float d = sqrtf(dx * dx + dy * dy + z * z);
            double t = n / (double)FS_HZ - d / c;
            int v = (int)(4000.0 * sin(2 * M_PI * hz * t) + noise * (rand() / (double)RAND_MAX - 0.5));
            f[4 + 2 * m] = v & 0xFF; f[5 + 2 * m] = (v >> 8) & 0xFF;
        }
    }
    Arr r = { raw }, h = { heat }, s = { stats }, sp = { spec };
    Java_com_soniccam_app_SonicCamNative_dspConfigure((JNIEnv *)&env, NULL, band_lo ? band_lo : hz - 800, band_hi ? band_hi : hz + 800, z, c);
    memset(g_ema_heat, 0, sizeof(g_ema_heat));
    jboolean ok = Java_com_soniccam_app_SonicCamNative_dspProcessBytes((JNIEnv *)&env, NULL,
        (jbyteArray)&r, sizeof(raw), 6.0f, 9.0f, 3.5f, 0.0f, 1.0f,
        (jfloatArray)&h, (jfloatArray)&s, (jfloatArray)&sp);
    assert(ok);
    printf("%.0f Hz src(%.2f,%.2f) noise %.0f -> peak(%.2f,%.2f) level %.1f coh %.1f gate %.2f\n",
           hz, tx, ty, noise, stats[0], stats[1], stats[2], stats[3], stats[4]);
}

int main(void) {
    const float tx[] = { 0.0f, 0.18f, -0.36f }, ty[] = { 0.0f, -0.20f, 0.27f };
    for (int i = 0; i < 3; i++)
        for (int k = 0; k < 2; k++) {
            run(20000.0f, tx[i], ty[i], k ? 12000.0f : 200.0f);
            assert(fabsf(stats[0] - tx[i]) < 0.07f && fabsf(stats[1] - ty[i]) < 0.07f);
            assert(stats[4] > 0.9f); // squelch opens for a real source
        }
    // 50 % overlap over the whole buffer
    assert(stats[5] == NFFT + (MAX_BLK - 1) * NHOP);
    // every in-band bin is used: a tone between sub-band edges of the widest preset is still located
    band_lo = 22000.0f; band_hi = 44000.0f;
    run(30000.0f, 0.18f, -0.20f, 200.0f);
    assert(g_nsub == MAX_SUB && sub_start(0) == g_b0 && sub_start(g_nsub) == g_b0 + g_nbins);
    assert(fabsf(stats[0] - 0.18f) < 0.07f && fabsf(stats[1] + 0.20f) < 0.07f);
    // CIC droop at R=16: 40 kHz gain is about +1.9 dB
    init_fft_tables();
    float db = 20.0f * log10f(g_droop[(int)(40000 * NFFT / FS_HZ)]);
    assert(db > 1.7f && db < 2.1f);
    // UVC: an oversized frame is dropped whole, never emitted with holes
    static uint8_t chunk[4096];
    for (int i = 0; i <= UVC_MAX_JPEG / 4096; i++) uvc_append(chunk, sizeof(chunk));
    assert(g_uvc.frame_bad && g_uvc.frame_len <= UVC_MAX_JPEG);
    puts("OK");
    return 0;
}

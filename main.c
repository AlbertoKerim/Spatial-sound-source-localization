#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cyhal.h"
#include "cybsp.h"
#include "cy_retarget_io.h"

#define FRAME_SIZE            4096
#define MIC_DISTANCE_METERS   0.04f          
#define SAMPLE_RATE_HZ        10000.0f
#define SPEED_OF_SOUND        343.0f
#define FFT_LEN               (2 * FRAME_SIZE)
#define MAX_LAG               66                         
#define VOLUME_RATIO          (4 * FRAME_SIZE)
#define PI                    3.14159265358979323846f
#define AUDIO_SYS_CLOCK_HZ    98000000u

/*************************************************
 * Vlastita struktura za kompleksne brojeve
 *************************************************/
typedef struct {
    float re;
    float im;
} complex_t;

/*************************************************
 * Prototipovi vlastitih FFT/IFFT funkcija
 *************************************************/
static void fft_iterative(complex_t *buffer, int n);
static void ifft_iterative(complex_t *buffer, int n);

/*************************************************
 * Ostali prototipovi
 *************************************************/
static void init_hann_window(void);
static float compute_gcc_phat_delay(const float *mic1_buf, const float *mic2_buf);
static float delay_to_angle_deg(float frac_delay);
static float delay_to_angle_deg_alt(float frac_delay);

/*************************************************
 * Globalni podaci
 *************************************************/
static float hann_window[FRAME_SIZE];
static float mic1_f32[FRAME_SIZE];
static float mic2_f32[FRAME_SIZE];

// PDM/PCM konfiguracija
cyhal_pdm_pcm_t pdm_pcm;
cyhal_clock_t audio_clock;
cyhal_clock_t pll_clock;

// PDM buffer (interleaved 16-bit lijevo/desno)
int16_t stereo_frame[2 * FRAME_SIZE] = {0};
volatile bool pdm_pcm_flag = false;

/*************************************************
 * Funkcije za rad s PDM/PCM i ISR
 *************************************************/
void clock_init(void)
{
    cyhal_clock_reserve(&pll_clock, &CYHAL_CLOCK_PLL[0]);
    cyhal_clock_set_frequency(&pll_clock, AUDIO_SYS_CLOCK_HZ, NULL);
    cyhal_clock_set_enabled(&pll_clock, true, true);

    cyhal_clock_reserve(&audio_clock, &CYHAL_CLOCK_HF[1]);
    cyhal_clock_set_source(&audio_clock, &pll_clock);
    cyhal_clock_set_enabled(&audio_clock, true, true);
}

void pdm_pcm_isr_handler(void *arg, cyhal_pdm_pcm_event_t event)
{
    (void)arg; (void)event;
    pdm_pcm_flag = true;
}

/*************************************************
 * Glavna funkcija
 *************************************************/
int main(void)
{
    cy_rslt_t result;

    // 1) Inicijaliziraj razvojnu ploču i UART
    result = cybsp_init();
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }
    __enable_irq();
    cy_retarget_io_init(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX, 115200);

    printf("\x1b[2J\x1b[;H");
    printf("========== Sound Localization ==========\r\n");

    // 2) Inicijaliziraj Hann prozor i vlastiti FFT
    init_hann_window();    
    // nema posebnog init za vlastiti FFT - radi "in-place"

    // 3) Inicijaliziraj PDM/PCM i prekide
    clock_init();
    const cyhal_pdm_pcm_cfg_t pdm_cfg = {
        .sample_rate     = (uint32_t) SAMPLE_RATE_HZ,
        .decimation_rate = 128,
        .mode            = CYHAL_PDM_PCM_MODE_STEREO,
        .word_length     = 16,
        .left_gain       = 0,
        .right_gain      = 0
    };
    result = cyhal_pdm_pcm_init(&pdm_pcm, P10_5, P10_4, &audio_clock, &pdm_cfg);
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }
    cyhal_pdm_pcm_register_callback(&pdm_pcm, pdm_pcm_isr_handler, NULL);
    cyhal_pdm_pcm_enable_event(&pdm_pcm, CYHAL_PDM_PCM_ASYNC_COMPLETE,
                               CYHAL_ISR_PRIORITY_DEFAULT, true);
    cyhal_pdm_pcm_start(&pdm_pcm);

    // 4) Prvi asinkroni čitanje
    cyhal_pdm_pcm_read_async(&pdm_pcm, stereo_frame, 2 * FRAME_SIZE);

    for (;;)
    {
        
        if (pdm_pcm_flag)
        {
            printf("\x1b[2J\x1b[;H");
            printf("========== Sound Localization ==========\r\n");
            pdm_pcm_flag = false;

            // 5) Kopiraj interleaved int16 -> float + izračun volumena
            uint32_t volume1 = 0, volume2 = 0;
            for (uint32_t i = 0; i < FRAME_SIZE; i++)
            {
                int16_t s1 = stereo_frame[2 * i];
                int16_t s2 = stereo_frame[2 * i + 1];
                mic1_f32[i] = (float) s1;
                mic2_f32[i] = (float) s2;
                volume1 += (uint32_t)abs(s1);
                volume2 += (uint32_t)abs(s2);
            }

            // 6) Izračunaj sub-sample TDOA pomoću GCC-PHAT
            float frac_delay = compute_gcc_phat_delay(mic1_f32, mic2_f32);

            // 7) Konvertiraj odgodu u ugao
            float angle_deg = delay_to_angle_deg_alt(frac_delay);

            // 8) Prikaz rezultata na UART-u
            uint32_t b1 = volume1 / VOLUME_RATIO;
            uint32_t b2 = volume2 / VOLUME_RATIO;
            if(b1 >= 0 || b2 >= 0){
                printf("\r\Mic1 Vol: %ld", b1);
                //for (uint32_t i = 0; i < b1; i++) printf("-");
                printf("\r\nMic2 Vol: %ld", b2);
                //for (uint32_t i = 0; i < b2; i++) printf("+");
                printf("\r\nTDOA (samples): %+0.3f \r\n", frac_delay);
                printf("\nAngle: %+0.2f°\r\n", angle_deg);
            }
            // 9) LED indikator (lijevo/ desno)
            if (angle_deg > 15.0f) {
                cyhal_gpio_write(CYBSP_USER_LED, 1);
            } else if (angle_deg < -15.0f) {
                cyhal_gpio_write(CYBSP_USER_LED, 0);
            }

            // 10) Sljedeće asinkrono čitanje
            cyhal_pdm_pcm_read_async(&pdm_pcm, stereo_frame, 2 * FRAME_SIZE);
        }

        //cyhal_syspm_sleep();
    }

    // Nikada se ne dolazi ovamo
    return 0;
}

/*************************************************
 * Inicijalizacija Hann prozora dužine FRAME_SIZE
 *************************************************/
static void init_hann_window(void)
{
    // w[n] = 0.5 * (1 - cos(2π n / (N-1)))
    for (int n = 0; n < FRAME_SIZE; n++)
    {
        hann_window[n] = 0.5f * (1.0f - cosf((2.0f * PI * n) / (FRAME_SIZE - 1)));
    }
}

/*************************************************
 * Izračun GCC-PHAT odgode (frakcija uzorka) između
 * mic1_buf[] i mic2_buf[], dužine FRAME_SIZE.
 *************************************************/
static float compute_gcc_phat_delay(const float *mic1_buf, const float *mic2_buf)
{
    // 1) Pripremi ulazne signale + zero-pad do FFT_LEN, 
    //    te pohrani ih u lokalne komplekse nizove X i Y.
    static complex_t X[FFT_LEN];
    static complex_t Y[FFT_LEN];

    for (int i = 0; i < FRAME_SIZE; i++)
    {
        // Primijeni Hann prozor i pohrani u realni dio
        X[i].re = mic1_buf[i] * hann_window[i];
        X[i].im = 0.0f;
        Y[i].re = mic2_buf[i] * hann_window[i];
        Y[i].im = 0.0f;
    }
    // Zero-pad ostatak do FFT_LEN
    for (int i = FRAME_SIZE; i < FFT_LEN; i++)
    {
        X[i].re = 0.0f;
        X[i].im = 0.0f;
        Y[i].re = 0.0f;
        Y[i].im = 0.0f;
    }

    // 2) Izvrši FFT nad X[] i Y[] (in-place)
    fft_iterative(X, FFT_LEN);
    fft_iterative(Y, FFT_LEN);

    // 3) Formiraj cross-spektre: C[k] = X[k] * conj(Y[k])
    //    i odmah primijeni PHAT weighting: C[k] /= |C[k]|.
    //    Rezultat pohrani natrag u X[k] (može prepisati X).
    for (int k = 0; k < FFT_LEN; k++)
    {
        // conj(Y[k]) = (Y[k].re, -Y[k].im)
        float Yr_re =  Y[k].re;
        float Yr_im = -Y[k].im;

        // X * conj(Y): (a+jb)*(c+jd) = (ac - bd) + j(ad + bc)
        float a = X[k].re;
        float b = X[k].im;
        float c = Yr_re;
        float d = Yr_im;
        float Cre = a*c - b*d;
        float Cim = a*d + b*c;

        // Magnituda:
        float mag = sqrtf(Cre*Cre + Cim*Cim);
        if (mag < 1e-12f) {
            // Ako je C[ k ] ~0, postavi na 0
            X[k].re = 0.0f;
            X[k].im = 0.0f;
        } else {
            // PHAT weighting: normaliziraj
            X[k].re = Cre / mag;
            X[k].im = Cim / mag;
        }
    }

    // 4) Izdvori novi niz R[] = ifft(X) => time-domain cross-korelacija
    //    (in-place nad X => R)
    ifft_iterative(X, FFT_LEN);

    // 5) X sada sadrži realne i vremenske vrijednosti cross-korelacije:
    //    Indeksi [0 .. + (FRAME_SIZE-1)] -> lags [0 .. FRAME_SIZE-1]
    //    Indeksi [FFT_LEN - (FRAME_SIZE-1) .. FFT_LEN-1] -> lags [- (FRAME_SIZE-1) .. -1]
    //    Pretraži samo ±MAX_LAG kako bismo optimizirali.
    float best_val = -1e9f;
    int best_idx  = 0;
    int best_lag  = 0;

    // Pozitivni lags: 0 .. MAX_LAG
    for (int lag = 0; lag <= MAX_LAG; lag++)
    {
        float val = X[lag].re; 
        if (val > best_val) {
            best_val = val;
            best_idx = lag;
            best_lag =  lag;  // pozitivan lag
        }
    }
    // Negativni lags: FFT_LEN - k  (k = 1..MAX_LAG)
    for (int k = 1; k <= MAX_LAG; k++)
    {
        int idx = FFT_LEN - k;
        float val = X[idx].re;
        if (val > best_val) {
            best_val = val;
            best_idx = idx;
            best_lag = -k;   // negativan lag
        }
    }

    // 6) Parabolična interpolacija oko best_idx za sub-sample točnost
    //   y[-1] = X[m-1].re;  y[0] = X[m].re; y[+1] = X[m+1].re
    int m = best_idx;
    float y_m1, y_m, y_p1;
    if (m == 0) {
        y_m1 = X[FFT_LEN - 1].re;
        y_m  = X[0].re;
        y_p1 = X[1].re;
    } else if (m == (FFT_LEN - 1)) {
        y_m1 = X[FFT_LEN - 2].re;
        y_m  = X[FFT_LEN - 1].re;
        y_p1 = X[0].re;
    } else {
        y_m1 = X[m - 1].re;
        y_m  = X[m].re;
        y_p1 = X[m + 1].re;
    }
    float numerator   = (y_m1 - y_p1);
    float denominator = (y_m1 - 2.0f*y_m + y_p1);
    float delta = 0.0f;
    if (fabsf(denominator) > 1e-9f) {
        delta = 0.5f * (numerator / denominator);
        if      (delta >  0.5f) delta =  0.5f;
        else if (delta < -0.5f) delta = -0.5f;
    }

    float frac_lag = (float)best_lag + delta;
    return frac_lag;
}

/*************************************************
 * Pretvori frakcionalnu odgodu (uzorci) u kut (°)
 *************************************************/
static float delay_to_angle_deg(float frac_delay)
{
    float tau = frac_delay / SAMPLE_RATE_HZ;  
    float ratio = (SPEED_OF_SOUND * tau) / MIC_DISTANCE_METERS;
    if (ratio >  1.0f) ratio =  1.0f;
    if (ratio < -1.0f) ratio = -1.0f;
    float angle_rad = asinf(ratio);
    return angle_rad * (180.0f / PI);
}

static float delay_to_angle_deg_alt(float frac_delay_sec)
{

	if (frac_delay_sec <= -1.9f)
	        return -90.0f;  // Clamp to -90°

    if (frac_delay_sec >= 0.3f)
	        return 90.0f;   // Clamp to +90°

    if (frac_delay_sec <= -0.3f) {
        // Map [-1.9, -0.3] to [-90, 0]
        float t = (frac_delay_sec + 0.3f) / (-1.9f + 0.3f);  // t in [0, 1]
        return t * -90.0f;  // negative angle
    }
    else if (frac_delay_sec <= 0.3f) {
        // Map [-0.3, +0.3] to [0, +90]
        float t = (frac_delay_sec + 0.3f) / (0.3f + 0.3f);  // t in [0, 1]
        return t * 90.0f;
    }

    // Outside known range – clamp to 90°
    return 90.0f;
}


/*************************************************
 * Iterativni Cooley-Tukey radix-2 FFT (in-place).
 * Duljina n mora biti 2^k. Rezultat u buffer[].
 *************************************************/
static void fft_iterative(complex_t *buffer, int n)
{
    // 1) Bit-reversal permutacija
    int j = 0;
    for (int i = 0; i < n; i++)
    {
        if (i < j)
        {
            // zamijeni buffer[i] i buffer[j]
            complex_t tmp    = buffer[i];
            buffer[i]        = buffer[j];
            buffer[j]        = tmp;
        }
        int bit = n >> 1;  // n/2
        while (j & bit)
        {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
    }

    // 2) Glavna petlja: duljina pod-DFT-a = 2, 4, 8, ..., n
    for (int len = 2; len <= n; len <<= 1)
    {
        // e^{-j*2π/len} = wn
        float ang = -2.0f * PI / (float)len;
        float wlen_re = cosf(ang);
        float wlen_im = sinf(ang);

        for (int i = 0; i < n; i += len)
        {
            // w počinje kao 1 + j0
            float wr = 1.0f;
            float wi = 0.0f;
            int half = len >> 1;
            for (int k = 0; k < half; k++)
            {
                // u = buffer[i + k]
                float ur = buffer[i + k].re;
                float ui = buffer[i + k].im;
                // v = buffer[i + k + half] * w
                float vr = buffer[i + k + half].re;
                float vi = buffer[i + k + half].im;
                // pomnoži v * (wr + j wi)
                float tr = vr * wr - vi * wi;
                float ti = vr * wi + vi * wr;
                // buffer[i + k]     = u + v*w
                buffer[i + k].re       = ur + tr;
                buffer[i + k].im       = ui + ti;
                // buffer[i + k + half] = u - v*w
                buffer[i + k + half].re = ur - tr;
                buffer[i + k + half].im = ui - ti;
                // ažuriraj w = w * wlen
                float nxt_wr = wr * wlen_re - wi * wlen_im;
                float nxt_wi = wr * wlen_im + wi * wlen_re;
                wr = nxt_wr;
                wi = nxt_wi;
            }
        }
    }
}

/*************************************************
 * Iterativni IFFT (in-place), koristi FFT s konjugiranjem:
 *   ifft(x) = conj( fft( conj(x) ) ) / n
 *************************************************/
static void ifft_iterative(complex_t *buffer, int n)
{
    // 1) Konjugiraj ulazne vrijednosti
    for (int i = 0; i < n; i++)
    {
        buffer[i].im = -buffer[i].im;
    }
    // 2) Izvrši FFT nad konjugiranim vrijednostima
    fft_iterative(buffer, n);
    // 3) Konjugiraj rezultat i podijeli s n
    for (int i = 0; i < n; i++)
    {
        buffer[i].re =  buffer[i].re / (float)n;
        buffer[i].im = -buffer[i].im / (float)n;
    }
}
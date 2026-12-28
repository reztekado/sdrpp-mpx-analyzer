#pragma once
#include <dsp/filter/decimating_fir.h>
#include <dsp/multirate/polyphase_resampler.h>
#include <dsp/taps/low_pass.h>
#include <algorithm>
#include <mutex>
#include <vector>
#include <math.h>

// Stereo decoder for the scope and the demodulated L / R peaks, and the history the scope shows.
// MPX = M + S sin(2wt) + pilot sin(wt) (ITU-R BS.450). A PLL locks to the pilot; M = (L+R)/2 and S = (L-R)/2
// are filtered at 48kHz and upsampled x8, so that peaks between samples aren't missed. No de-emphasis
enum MPXScopeSignal { MPX_SCOPE_MPX, MPX_SCOPE_LEFT, MPX_SCOPE_RIGHT, MPX_SCOPE_MID, MPX_SCOPE_SIDE };

#define MPX_STEREO_DECIM    4
#define MPX_STEREO_UPSAMPLE 8
#define MPX_AUDIO_UP_RATE   (192000.0 / MPX_STEREO_DECIM * MPX_STEREO_UPSAMPLE)
#define MPX_SCOPE_SECONDS   0.25

class MPXStereo {
public:
    MPXStereo() {
        lpTaps = dsp::taps::lowPass(17200.0, 3000.0, 192000.0);  // Flat to 15kHz, pilot rejected
        lp.init(NULL, lpTaps, MPX_STEREO_DECIM);
        lp.out.free();
        upTaps = dsp::taps::lowPass(24000.0, 12000.0, MPX_AUDIO_UP_RATE);
        double sum = 0.0;
        for (int i = 0; i < upTaps.size; i++) { sum += upTaps.taps[i]; }
        for (int i = 0; i < upTaps.size; i++) { upTaps.taps[i] *= MPX_STEREO_UPSAMPLE / sum; }
        up.init(NULL, MPX_STEREO_UPSAMPLE, 1, upTaps);
        up.out.free();
        mix = dsp::buffer::alloc<dsp::complex_t>(STREAM_BUFFER_SIZE);
        base = dsp::buffer::alloc<dsp::complex_t>(STREAM_BUFFER_SIZE);
        high = dsp::buffer::alloc<dsp::complex_t>(STREAM_BUFFER_SIZE * MPX_STEREO_UPSAMPLE);
        mpxRing.resize((size_t)(MPX_SCOPE_SECONDS * 192000.0));
        msRing.resize((size_t)(MPX_SCOPE_SECONDS * MPX_AUDIO_UP_RATE));
    }

    ~MPXStereo() {
        dsp::taps::free(lpTaps);
        dsp::taps::free(upTaps);
        dsp::buffer::free(mix);
        dsp::buffer::free(base);
        dsp::buffer::free(high);
    }

    // DSP thread. `stereo` = there is a pilot (from the pilot measurement), otherwise S = 0
    void process(const float* mpx, int count, bool stereo) {
        const double nominal = 2.0 * M_PI * 19000.0 / 192000.0;
        const double range = 2.0 * M_PI * 50.0 / 192000.0;
        const double wn = 2.0 * M_PI * 10.0 / 192000.0;   // ~10Hz loop
        for (int i = 0; i < count; i++) {
            double x = mpx[i], s = sin(phase), c = cos(phase);
            ampI += (x * s - ampI) / 3840.0;              // ~20ms
            ampQ += (x * c - ampQ) / 3840.0;
            double err = x * c / std::max(sqrt(ampI * ampI + ampQ * ampQ), 1e-4);
            freq = std::clamp(freq + wn * wn * err, nominal - range, nominal + range);
            phase += freq + 1.414 * wn * err;
            if (phase > M_PI) { phase -= 2.0 * M_PI; }
            mix[i] = { (float)x, stereo ? (float)(4.0 * x * s * c) : 0.0f };
        }
        int n = lp.process(count, mix, base);
        n = up.process(n, base, high);
        for (int i = 0; i < n; i++) {
            peakL = std::max<float>(peakL, fabsf(high[i].re + high[i].im));
            peakR = std::max<float>(peakR, fabsf(high[i].re - high[i].im));
        }

        std::lock_guard<std::mutex> lck(mtx);
        for (int i = 0; i < count; i++) {
            mpxRing[mpxPos] = mpx[i];
            mpxPos = (mpxPos + 1) % mpxRing.size();
        }
        for (int i = 0; i < n; i++) {
            msRing[msPos] = high[i];
            msPos = (msPos + 1) % msRing.size();
        }
    }

    // Highest L and R since the last call. DSP thread
    void takePeaks(float& l, float& r) {
        l = peakL;
        r = peakR;
        peakL = peakR = 0.0f;
    }

    static double scopeRate(int signal) { return (signal == MPX_SCOPE_MPX) ? 192000.0 : MPX_AUDIO_UP_RATE; }

    // Newest out.size() samples of a signal, oldest first. Any thread
    void getScope(int signal, std::vector<float>& out) {
        std::lock_guard<std::mutex> lck(mtx);
        size_t len = (signal == MPX_SCOPE_MPX) ? mpxRing.size() : msRing.size();
        size_t pos = (signal == MPX_SCOPE_MPX) ? mpxPos : msPos;
        size_t n = std::min(out.size(), len);
        out.resize(n);
        for (size_t i = 0; i < n; i++) {
            size_t k = (pos + len - n + i) % len;
            if (signal == MPX_SCOPE_MPX) { out[i] = mpxRing[k]; continue; }
            float m = msRing[k].re, s = msRing[k].im;
            out[i] = (signal == MPX_SCOPE_LEFT) ? m + s : (signal == MPX_SCOPE_RIGHT) ? m - s : (signal == MPX_SCOPE_MID) ? m : s;
        }
    }

private:
    dsp::tap<float> lpTaps, upTaps;
    dsp::filter::DecimatingFIR<dsp::complex_t, float> lp;
    dsp::multirate::PolyphaseResampler<dsp::complex_t> up;
    dsp::complex_t* mix;
    dsp::complex_t* base;
    dsp::complex_t* high;
    double phase = 0.0, freq = 2.0 * M_PI * 19000.0 / 192000.0;
    double ampI = 0.0, ampQ = 0.0;
    float peakL = 0.0f, peakR = 0.0f;

    std::mutex mtx;
    std::vector<float> mpxRing;
    std::vector<dsp::complex_t> msRing;
    size_t mpxPos = 0, msPos = 0;
};

#pragma once
#include <dsp/processor.h>
#include <volk/volk.h>
#include <atomic>
#include <math.h>

// Carrier to noise ratio in the IF bandwidth, from the moments of the envelope (M2M4 estimator): FM has a
// constant envelope, so its variation is noise (or multipath and interference). Independent of modulation.
// Also the synchronous AM: the envelope variation that follows the instantaneous frequency (multipath). Noise
// averages out of the mean power per frequency bin, so it is not counted.
// Loud programme through the IF filter also varies the envelope and reads low, so the CNR shown is the highest
// 100ms value of the last 3s (the quietest moment), and no higher than MPX_CNR_CEILING.
// Sits between the equalizer and the demodulator and passes the IQ through unchanged
#define MPX_CNR_CEILING 45.0f   // dB: anything above is simply a good signal

class MPXCnrMeter : public dsp::Processor<dsp::complex_t, dsp::complex_t> {
    using base_type = dsp::Processor<dsp::complex_t, dsp::complex_t>;
public:
    MPXCnrMeter() { power = dsp::buffer::alloc<float>(STREAM_BUFFER_SIZE); }

    ~MPXCnrMeter() {
        if (base_type::_block_init) { base_type::stop(); }
        dsp::buffer::free(power);
    }

    // NAN until the first 100ms block. Any thread
    float getCnrDb() const { return cnrDb; }

    // RMS amplitude variation (fraction of the carrier) of the last 1s block
    float getSyncAm() const { return syncAm; }

    void measure(const dsp::complex_t* in, int count) {
        volk_32fc_magnitude_squared_32f(power, (const lv_32fc_t*)in, count);
        for (int i = 0; i < count; i++) {
            double p = power[i];
            sum2 += p;
            sum4 += p * p;
            if (++cnrSamples == CNR_BLOCK) { finishCnrBlock(); }
            if (!(i % AM_STEP) && i > 0) {
                // Instantaneous frequency from the phase step to the previous sample
                float re = in[i].re * in[i - 1].re + in[i].im * in[i - 1].im;
                float im = in[i].im * in[i - 1].re - in[i].re * in[i - 1].im;
                float hz = atan2f(im, re) * (MPX_IF_SAMPLERATE / (2.0f * FL_M_PI));
                int bin = std::clamp<int>((hz / AM_SPAN + 1.0f) * (AM_BINS / 2), 0, AM_BINS - 1);
                binPower[bin] += p;
                binCount[bin]++;
            }
            if (++samples == (int)MPX_IF_SAMPLERATE) { finishBlock(); }
        }
    }

    int run() {
        int count = base_type::_in->read();
        if (count < 0) { return -1; }
        measure(base_type::_in->readBuf, count);
        memcpy(base_type::out.writeBuf, base_type::_in->readBuf, count * sizeof(dsp::complex_t));
        base_type::_in->flush();
        if (!base_type::out.swap(count)) { return -1; }
        return count;
    }

private:
    void finishCnrBlock() {
        double m2 = sum2 / cnrSamples, m4 = sum4 / cnrSamples;
        double carrier = sqrt(std::max(0.0, 2.0 * m2 * m2 - m4));
        double noise = std::max(m2 - carrier, m2 * 1e-9);
        ring[ringPos] = 10.0 * log10(std::max(carrier, m2 * 1e-9) / noise);
        ringPos = (ringPos + 1) % CNR_HOLD;
        ringFill = std::min<int>(ringFill + 1, CNR_HOLD);
        cnrDb = std::min<float>(*std::max_element(ring, ring + ringFill), MPX_CNR_CEILING);
        sum2 = sum4 = 0.0;
        cnrSamples = 0;
    }

    // Every 1s
    void finishBlock() {
        finishSyncAm();
        samples = 0;
    }

    void finishSyncAm() {
        double total = 0.0, var = 0.0;
        int n = 0;
        for (int b = 0; b < AM_BINS; b++) {
            total += binPower[b];
            n += binCount[b];
        }
        double mean = total / std::max(n, 1);
        for (int b = 0; b < AM_BINS; b++) {
            if (binCount[b]) {
                double d = binPower[b] / binCount[b] / mean - 1.0;
                var += binCount[b] * d * d;
            }
            binPower[b] = 0.0;
            binCount[b] = 0;
        }
        syncAm = 0.5 * sqrt(var / std::max(n, 1));   // Power variation is twice the amplitude variation
    }

    static constexpr int CNR_BLOCK = (int)(MPX_IF_SAMPLERATE / 10);
    static constexpr int CNR_HOLD = 30;
    static constexpr int AM_STEP = 4;          // Every 4th sample is enough for the statistics
    static constexpr int AM_BINS = 32;
    static constexpr float AM_SPAN = 100000.0f; // Hz each side of the carrier

    float* power;
    double binPower[AM_BINS] = {};
    int binCount[AM_BINS] = {};
    std::atomic<float> syncAm = NAN;
    double sum2 = 0.0, sum4 = 0.0;
    float ring[CNR_HOLD];
    int ringPos = 0, ringFill = 0, cnrSamples = 0;
    int samples = 0;
    std::atomic<float> cnrDb = NAN;
};

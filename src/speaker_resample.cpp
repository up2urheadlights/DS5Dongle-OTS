//
// See speaker_resample.h.
//

#include "speaker_resample.h"

// A host test builds this file without the platform layer and defines the
// placement macro itself.
#ifndef PORT_FAST_FUNC
#include "port/port_mem.h"
#endif

namespace {

constexpr int kPhases = SpeakerResampler::kPhases;
constexpr int kInFrames = SpeakerResampler::kInFrames;
constexpr int kOutFrames = SpeakerResampler::kOutFrames;

// 16 input frames for every 15 output frames.
static_assert(kInFrames * kPhases == kOutFrames * (kPhases + 1), "the ratio must be 16 to 15");

} // namespace

void speaker_resample_init(SpeakerResampler &r) {
    for (int p = 0; p < kPhases; p++) {
        // As WDL forms them: the fraction, and one less the fraction.
        const double frac = p / static_cast<double>(kPhases);
        r.w0[p] = static_cast<float>(1.0 - frac);
        r.w1[p] = static_cast<float>(frac);
    }
    for (float &s : r.buf) s = 0.0f;
}

float *speaker_resample_input(SpeakerResampler &r) {
    return r.buf;
}

int PORT_FAST_FUNC(speaker_resample_process)(SpeakerResampler &r, float *out) {
    const float *in = r.buf;
    int phase = 0;
    for (int j = 0; j < kOutFrames; j++) {
        const float a = r.w0[phase];
        const float b = r.w1[phase];
        out[0] = in[0] * a + in[2] * b;
        out[1] = in[1] * a + in[3] * b;
        out += 2;

        // Sixteen fifteenths of an input frame: one frame, and one phase.
        in += 2;
        if (++phase == kPhases) {
            phase = 0;
            in += 2;
        }
    }
    return kOutFrames;
}

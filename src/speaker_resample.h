//
// The speaker path's resampler: 51.2 kHz stereo in, 48 kHz stereo out.
//
// 512 input frames become 480 output frames, a ratio of exactly 16 to 15. It
// replaces WDL_Resampler in linear-interpolation mode (SetMode(true, 0,
// false), no filter) fed 512 frames and asked for 480 (SetFeedMode(true)),
// which is what v0.7.2's audio.cpp runs on the speaker path.
//
// What differs from WDL_Resampler is how the position of each output sample
// is kept. WDL keeps it as a double and works out the input index and the
// fraction from it for every sample, and weighs the two input frames in
// double. On a processor without a double-precision FPU (the ESP32-S31's and
// the BL616's are single precision) each of those is a library call, 48,000
// times a second.
//
// Because the ratio is 16 to 15, none of it is needed. Output frame j lies
// 16j/15 input frames into the block: frame j + j/15 (whole-number division)
// plus j % 15 fifteenths. So the position is kept as a whole input index and
// a phase from 0 to 14, and the two weights of each phase are a table built
// once. The last output frame of a block (j = 479) reads frames 510 and 511,
// and the next block starts on its own first frame, so nothing is carried
// from one block to the next: every block gives 480 frames, the first too.
//
// The weights are single precision where WDL's are double, so a sample can
// differ from WDL's in its last bits (well under a millionth of full scale).
// tests/test_speaker_resample.py runs both side by side.
//

#pragma once

struct SpeakerResampler {
    static constexpr int kInFrames = 512;
    static constexpr int kOutFrames = 480;
    static constexpr int kPhases = 15;

    // Weight of the frame at the output position, and of the frame after it,
    // for each phase.
    float w0[kPhases];
    float w1[kPhases];
    // Interleaved stereo: the block being fed.
    float buf[kInFrames * 2];
};

// Build the weights. Call once before the first block.
void speaker_resample_init(SpeakerResampler &r);

// Where to write the next block: room for kInFrames interleaved stereo frames.
float *speaker_resample_input(SpeakerResampler &r);

// Resample the block just written. Writes kOutFrames interleaved stereo frames
// to out and returns how many.
int speaker_resample_process(SpeakerResampler &r, float *out);

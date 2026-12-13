//
// Created by awalol on 2026/3/5.
//

/*
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

#include <atomic>
#include "port/port.h"
#include "audio.h"
#include "bt.h"
#include "haptics_resample.h"
#include "speaker_resample.h"
#include "tusb.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "opus.h"
#include "utils.h"
#include "config.h"
#include "state_mgr.h"
#include "usb.h"

#define INPUT_CHANNELS    4
#define OUTPUT_CHANNELS   2
#define SAMPLE_SIZE       64
#define REPORT_SIZE       398
#define REPORT_ID         0x36
// #define VOLUME_GAIN       2
// #define BUFFER_LENGTH     48
#define MIC_CHANNELS      1
#define MIC_FRAMES        480
#define MIC_OPUS_SIZE     71   // bytes per opus-encoded mic frame from the DualSense

using std::clamp;
using std::max;

static HapticsResampler resampler;
static uint8_t reportSeqCounter = 0;
static uint8_t packetCounter = 0;
static bool plug_headset = false;
// Written on the main task (set_mic_active), read on the core-1 audio worker.
// Genuinely concurrent on both targets -- two real cores -- so not a plain bool.
static std::atomic<bool> mic_active{false}; // host has opened the mic IN interface (alt != 0)
alignas(8) static uint32_t audio_core1_stack[8192];
port::Queue audio_fifo;
port::Queue mic_fifo;
port::Queue mic_decode_fifo;
static uint8_t opus_buf[200];
port::CriticalSection opus_cs;

struct audio_raw_element {
    float data[512 * 2];
};
struct mic_element {
    uint8_t data[MIC_OPUS_SIZE];
};
struct mic_decode_element {
    int16_t data[MIC_FRAMES * MIC_CHANNELS];
    uint16_t len;
};

void set_headset(bool state) {
    plug_headset = state;
}

// Called from tud_audio_set_itf_cb when the host opens/closes the mic IN
// interface. Gates controller-mic streaming so it only runs while recording.
void set_mic_active(bool active) {
    mic_active = active;
    update_mic_status();
}

bool audio_mic_active() {
    return mic_active;
}

#if defined(PORT_ONDIE_BT_CONTROLLER)
// The output report sequence number is per link (see bt.cpp, where the HID
// interrupt channel opens); this file numbers the 0x32 and 0x36 reports.
void audio_reset_report_seq() {
    reportSeqCounter = 0;
}
#endif

#if defined(DS5_AUDIO_STATS)
// Per-stage counters for the speaker path, so a silent speaker can be pinned to
// a stage instead of guessed at. The chain is:
//   USB iso OUT -> audio_fifo -> speaker_proc (core 1, resample+opus)
//                             -> opus_buf -> the 0x36 report -> BT
// Printed once a second, and only while something is moving, so an idle console
// stays readable.
static uint32_t stat_usb_bytes = 0;    // bytes taken off the USB OUT endpoint
static uint32_t stat_fifo_drop = 0;    // dropped because audio_fifo was full
static uint32_t stat_opus_frames = 0;  // opus frames produced on core 1
static uint32_t stat_bt_pkts = 0;      // audio reports handed to bt_write()
static uint32_t stat_bt_with_audio = 0;// ...of those, ones carrying speaker data

static void audio_stats_tick() {
    static uint32_t last_ms = 0;
    static uint32_t last_total = 0;
    const uint32_t now = port::now_ms();
    if (now - last_ms < 1000) return;
    last_ms = now;
    const uint32_t total = stat_usb_bytes + stat_bt_pkts;
    if (total == last_total) return;
    last_total = total;
    printf("[AUDIO] usb=%luB drop=%lu opus=%lu bt=%lu (with audio %lu)\n",
           (unsigned long) stat_usb_bytes, (unsigned long) stat_fifo_drop,
           (unsigned long) stat_opus_frames, (unsigned long) stat_bt_pkts,
           (unsigned long) stat_bt_with_audio);
}
#endif

void update_mic_status() {
    uint8_t pkt[142]{};
    pkt[0] = 0x32;
    pkt[1] = reportSeqCounter << 4;
    reportSeqCounter = (reportSeqCounter + 1) & 0x0F;
    pkt[2] = 0x11 | 0 << 6 | 1 << 7;
    pkt[3] = 7;
    pkt[4] = (mic_active && !get_config().disable_mic) ? 0b11111111 : 0b11111110;
    const auto buf_len = get_config().audio_buffer_length;
    pkt[5] = buf_len;
    pkt[6] = buf_len;
    pkt[7] = buf_len;
    pkt[8] = buf_len;
    pkt[9] = buf_len;
    pkt[10] = packetCounter++;
    bt_write(pkt,sizeof(pkt));
}

void PORT_FAST_FUNC(audio_loop)() {
#if defined(DS5_AUDIO_STATS)
    audio_stats_tick();
#endif
    const Config_body &cfg = get_config();
    const bool mic_enabled = mic_active && !cfg.disable_mic;
    const bool speaker_enabled = !cfg.disable_speaker;

    // Mic playback: feed the USB IN FIFO one 1 ms slice (48 stereo frames,
    // 192 bytes) at a time while it has room, from the decoded mic PCM, and
    // with silence when no decoded frame is waiting -- v0.8.0's mic drain
    // (upstream 370032e), taken unchanged in behaviour.
    //
    // v0.7.2 wrote a whole decoded frame only when one existed, so until the
    // controller's first mic frame was decoded, and between frames, the IN
    // FIFO was empty and TinyUSB armed zero-length transfers. The BL616
    // driver does not hand those to the controller; it completes them itself
    // a frame later (dcd_bl616.c, iso_zlp_take_due), and an IN token in that
    // frame gets whatever the controller sends for an empty isochronous FIFO,
    // not a packet of samples. Keeping the FIFO fed means the endpoint
    // carries a full packet every frame from the moment the stream opens, as
    // it does on v0.8.0.
    //
    // The controller mic is mono, but the USB descriptor presents a 2-channel
    // mic (matching the real DS5) so Windows doesn't conflict with its cached
    // DS5 audio format: each mono sample goes to both channels.
    static mic_decode_element active_mic_frame{};
    static uint32_t active_frame_offset = 0;
    static bool has_active_frame = false;

    if (mic_enabled) {
        tu_fifo_t *tx_fifo = tud_audio_get_ep_in_ff();
        constexpr uint32_t kSliceFrames = 48;
        constexpr uint16_t kSliceBytes = kSliceFrames * 2 * sizeof(int16_t);

        while (tx_fifo && tu_fifo_remaining(tx_fifo) >= kSliceBytes) {
            if (!has_active_frame) {
                if (mic_decode_fifo.try_remove(&active_mic_frame)) {
                    has_active_frame = true;
                    active_frame_offset = 0;
                } else {
                    // Nothing decoded yet: silence keeps the stream alive.
                    int16_t silence[kSliceFrames * 2] = {0};
                    tud_audio_write(silence, sizeof(silence));
                    break;
                }
            }

            int16_t usb_tx_buf[kSliceFrames * 2];
            const int16_t *src = active_mic_frame.data;
            const uint32_t total_samples = active_mic_frame.len / sizeof(int16_t);
            for (uint32_t i = 0; i < kSliceFrames; i++) {
                const uint32_t src_idx = active_frame_offset + i;
                const int16_t sample = src_idx < total_samples ? src[src_idx] : 0;
                usb_tx_buf[i * 2] = sample;
                usb_tx_buf[i * 2 + 1] = sample;
            }
            tud_audio_write(usb_tx_buf, sizeof(usb_tx_buf));
            active_frame_offset += kSliceFrames;
            if (active_frame_offset >= total_samples) {
                has_active_frame = false;
            }
        }
    } else {
        has_active_frame = false;
    }

    // 1. 读取 USB 音频数据
    if (!tud_audio_available()) return;

    int16_t raw[192];
    uint32_t bytes_read = tud_audio_read(raw, sizeof(raw)); // 每次读入 384 bytes
#if defined(DS5_AUDIO_STATS)
    stat_usb_bytes += bytes_read;
#endif
    int frames = bytes_read / (INPUT_CHANNELS * sizeof(int16_t));
    if (frames == 0) {
        return;
    }

    static float audio_buf[512 * 2];
    static uint audio_buf_pos = 0;
    // The haptics channels of this read, for the resampler.
    static float in_buf[sizeof(raw) / (INPUT_CHANNELS * sizeof(int16_t)) * OUTPUT_CHANNELS];
    const int nframes = frames;

    // const float audio_gain = mute[0] ? 0.0f : powf(10.0f, get_config().speaker_volume / 20.0f);
    const float haptics_gain = cfg.haptics_gain;
#if !DISABLE_SPEAKER_PROC
    if (!speaker_enabled) {
        audio_buf_pos = 0;
        while (audio_fifo.try_remove(NULL)) {}
    }
#endif
    for (int i = 0; i < nframes; i++) {
#if !DISABLE_SPEAKER_PROC
        if (speaker_enabled) {
            audio_buf[audio_buf_pos++] = raw[i * INPUT_CHANNELS] / 32768.0f;
            audio_buf[audio_buf_pos++] = raw[i * INPUT_CHANNELS + 1] / 32768.0f;
            if (audio_buf_pos == 512 * 2) {
                static audio_raw_element element{};
                memcpy(element.data, audio_buf, 512 * 2 * 4);
                if (audio_fifo.is_full()) {
                    audio_fifo.try_remove(NULL);
                }
                if (!audio_fifo.try_add(&element)) {
#if defined(DS5_AUDIO_STATS)
                    ++stat_fifo_drop;
#endif
                    printf("[Audio] Warning: audio_fifo add failed\n");
                }
                audio_buf_pos = 0;
            }
        }
#endif

        in_buf[i * 2] = clamp(raw[i * INPUT_CHANNELS + 2] / 32768.0f * haptics_gain, -1.0f, 1.0f);
        in_buf[i * 2 + 1] = clamp(raw[i * INPUT_CHANNELS + 3] / 32768.0f * haptics_gain, -1.0f, 1.0f);
    }

    // 3. 48kHz -> 3kHz 重采样
    static float out_buf[SAMPLE_SIZE]; // 64 floats = 32帧 × 2ch
    const int out_frames = haptics_resample_process(resampler, in_buf, nframes, out_buf, nframes / 4);

    static int8_t haptic_buf[SAMPLE_SIZE];
    static int haptic_buf_pos = 0;

    // 4. 转换为int8并缓冲，满64字节即组包发送
    for (int i = 0; i < out_frames; i++) {
        int val_l = static_cast<int>(out_buf[i * 2] * 127.0f);
        int val_r = static_cast<int>(out_buf[i * 2 + 1] * 127.0f);
        haptic_buf[haptic_buf_pos++] = (int8_t) clamp(val_l, -128, 127); // 似乎clamp有点多余？还是以防万一吧
        haptic_buf[haptic_buf_pos++] = (int8_t) clamp(val_r, -128, 127);

        if (haptic_buf_pos != SAMPLE_SIZE) {
            continue;
        }
        uint8_t pkt[REPORT_SIZE]{};
        pkt[0] = REPORT_ID;
        pkt[1] = reportSeqCounter << 4;
        reportSeqCounter = (reportSeqCounter + 1) & 0x0F;
        pkt[2] = 0x11 | 0 << 6 | 1 << 7;
        pkt[3] = 7;
        // bit0 enables controller mic streaming. Gate it on the host actually
        // opening the mic IN interface (set_mic_active from tud_audio_set_itf_cb)
        // AND on the user not disabling the mic (config.disable_mic), so the
        // DualSense only streams mic audio -- and core1 only decodes it -- while
        // an app is recording. Other bits (speaker/haptics) stay enabled.
        pkt[4] = mic_enabled ? 0b11111111 : 0b11111110;
        const auto buf_len = cfg.audio_buffer_length;
        pkt[5] = buf_len;
        pkt[6] = buf_len;
        pkt[7] = buf_len;
        pkt[8] = buf_len; // 这 4 个字节的作用未知，调整没有效果
        pkt[9] = buf_len; // audio buffer length 只有调整这个字节生效。
        pkt[10] = packetCounter++;
        // SetStateData
        pkt[11] = 0x10 | 0 << 6 | 1 << 7;
        pkt[12] = 63;
        state_set(pkt + 13,63);
        // Haptics Audio Data
        pkt[76] = 0x12 | 0 << 6 | 1 << 7;
        pkt[77] = SAMPLE_SIZE;
        memcpy(pkt + 78, haptic_buf, SAMPLE_SIZE);
#if !DISABLE_SPEAKER_PROC
        // Speaker Audio Data -- omitted entirely when the user disables the
        // speaker/headset (config.disable_speaker), so the controller's speaker
        // amp isn't driven (mirrors the Pico W no-speaker report).
        if (speaker_enabled) {
            pkt[142] = (plug_headset ? 0x16 : 0x13) | 0 << 6 | 1 << 7; // Speaker: 0x13
            // L Headset Mono: 0x14
            // L Headset R Speaker: 0x15
            // Headset: 0x16
            pkt[143] = 200;
            opus_cs.enter();
            memcpy(pkt + 144, opus_buf, 200);
            opus_cs.exit();
        }
#endif

        bt_write(pkt, sizeof(pkt));
#if defined(DS5_AUDIO_STATS)
        ++stat_bt_pkts;
        if (speaker_enabled) ++stat_bt_with_audio;
#endif
        haptic_buf_pos = 0;
    }
}

void audio_init() {
    // 48 kHz -> 3 kHz, the input frame on every sixteenth position: what
    // WDL_Resampler gave in linear-interpolation mode (SetMode(true, 0, false))
    // with no filter. See haptics_resample.h.
    haptics_resample_init(resampler);
    // Mic queues are read from audio_loop on core0 every iteration, so they
    // must exist regardless of the speaker-proc build flag. Eight deep (80 ms
    // of mic audio), as in v0.8.0 (upstream 370032e), so a burst of frames
    // from the controller is not dropped while the 1 ms slices drain.
    mic_fifo.init(sizeof(mic_element), 8);
    mic_decode_fifo.init(sizeof(mic_decode_element), 8);
#if !DISABLE_SPEAKER_PROC
    audio_fifo.init(sizeof(audio_raw_element), 2);
    opus_cs.init();
    port::launch_worker(core1_entry, audio_core1_stack, sizeof(audio_core1_stack));
#endif
}

static OpusEncoder *encoder;
static OpusDecoder *decoder; // mic decoder
static SpeakerResampler resampler_audio;

// Speaker path: USB OUT PCM (core0 audio_fifo) -> resample -> opus encode ->
// opus_buf for the haptics/speaker BT report. Non-blocking so core1 can also
// service the mic path. Kept in RAM to remove XIP miss latency from the loop.
static void PORT_FAST_FUNC(speaker_proc)() {
    static audio_raw_element audio_element{};
    if (!audio_fifo.try_remove(&audio_element)) {
        return;
    }
    if (get_config().disable_speaker) {
        return;
    }
    // 将 512 frames 重采样成 480 frames 以解决噪音问题。感谢 @Junhoo
    float *in_buf = speaker_resample_input(resampler_audio);
    for (int i = 0; i < SpeakerResampler::kInFrames * 2; i++) {
        in_buf[i] = audio_element.data[i];
    }
    static float out_buf[SpeakerResampler::kOutFrames * 2];
    speaker_resample_process(resampler_audio, out_buf);

    static uint8_t out[200];
    const int encoded_len = opus_encode_float(encoder, out_buf, 480, out, sizeof(out));
    if (encoded_len <= 0) {
#if ENABLE_VERBOSE
        printf("[Audio] OpusEncoder encode failed: %d\n", encoded_len);
#endif
        return;
    }
#if defined(DS5_AUDIO_STATS)
    ++stat_opus_frames;
#endif
    opus_cs.enter();
    memcpy(opus_buf, out, encoded_len);
    if (encoded_len < (int) sizeof(opus_buf)) {
        memset(opus_buf + encoded_len, 0, sizeof(opus_buf) - encoded_len);
    }
    opus_cs.exit();
}

// Mic path: opus packets from the controller (core0 mic_fifo) -> opus decode ->
// PCM into mic_decode_fifo for audio_loop to push to the USB IN endpoint.
static void PORT_FAST_FUNC(mic_proc)() {
    static mic_element mic_packet{};
    if (!mic_fifo.try_remove(&mic_packet)) {
        return;
    }
    if (!mic_active || get_config().disable_mic) {
        return;
    }
    // No decoder means opus_decoder_create failed at start (out of heap):
    // drop the packet; decoding through a null decoder faults the worker.
    if (decoder == nullptr) {
        return;
    }
    static mic_decode_element decode_element{};
    auto decoded_samples = opus_decode(decoder, mic_packet.data, MIC_OPUS_SIZE, decode_element.data, MIC_FRAMES, false);
    if (decoded_samples <= 0) {
        // Gated behind ENABLE_VERBOSE: printf pulls the newlib formatting chain
        // (flash) onto core1's path. Release builds compile it out so core1's
        // audio loop stays fully RAM-resident (no XIP fetches on this core).
#if ENABLE_VERBOSE
        printf("[Audio] OpusDecoder decode failed: %d\n", decoded_samples);
#endif
        return;
    }
    decode_element.len = decoded_samples * MIC_CHANNELS * sizeof(int16_t);
    if (mic_decode_fifo.is_full()) {
        mic_decode_fifo.try_remove(NULL);
    }
    mic_decode_fifo.try_add(&decode_element);
}

void PORT_FAST_FUNC(core1_entry)() {
    // Register core1 as a flash-safe victim so core0's flash_safe_execute() really
    // parks this core while flash is accessed, instead of letting it fault on XIP.
    // Used by config_save() (flash erase/program) and the BOOTSEL poll (which briefly
    // floats QSPI CSn) - the latter makes polling BOOTSEL safe while audio streams on
    // core1. Requires PICO_FLASH_ASSUME_CORE1_SAFE=0.
    port::worker_flash_safe_init();
    int error = 0;
    encoder = opus_encoder_create(48000, 2,OPUS_APPLICATION_RESTRICTED_LOWDELAY, &error);
    if (error != 0) {
        printf("[Audio] OpusEncoder create failed\n");
        return;
    }
    opus_encoder_ctl(encoder,OPUS_SET_EXPERT_FRAME_DURATION(OPUS_FRAMESIZE_10_MS));
    opus_encoder_ctl(encoder,OPUS_SET_BITRATE(200 * 8 * 100));
    opus_encoder_ctl(encoder,OPUS_SET_VBR(false));
    opus_encoder_ctl(encoder,OPUS_SET_COMPLEXITY(0)); // max 4
    speaker_resample_init(resampler_audio);
    decoder = opus_decoder_create(48000, MIC_CHANNELS, &error);
    if (error != 0) {
        printf("[Audio] OpusDecoder create failed: %d\n", error);
        decoder = nullptr;
    }

    while (true) {
#if defined(PORT_ONDIE_BT_CONTROLLER)
        // Only enter a path when its queue has an item, and wait when neither
        // has: on the single-core BL616 the worker runs above the main loop,
        // and port::delay_us() there blocks until a producer queues work
        // (src/port/bl616/port_time_impl.h). A bare spin would never hand the
        // core back. On the ESP32-S31 it is a short busy wait, as before.
        bool work_done = false;
        if (audio_fifo.level() > 0) {
            speaker_proc();
            work_done = true;
        }
        if (mic_fifo.level() > 0) {
            mic_proc();
            work_done = true;
        }
        if (!work_done) {
            port::delay_us(10);
        }
#else
        speaker_proc();
        mic_proc();
#endif
    }
}

// data points at the opus mic payload, len is the bytes available there.
// In RAM (consistent with the BT-receive path) and validates len so a short
// or malformed report can't over-read past the packet buffer.
void PORT_FAST_FUNC(mic_add_queue)(uint8_t *data, uint16_t len) {
    if (!mic_active || get_config().disable_mic) return;
    if (len < MIC_OPUS_SIZE) return;
    static mic_element mic_packet{};
    memcpy(mic_packet.data, data, MIC_OPUS_SIZE);
    if (mic_fifo.is_full()) {
        mic_fifo.try_remove(NULL);
    }
    mic_fifo.try_add(&mic_packet);
}

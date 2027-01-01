// Dedicated on-demand C4 preview. No camera subscriptions or publishers.
#include <cstdio>
#include <cstring>
#include <sys/mman.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include "system/camerad/cameras/nv12_info.h"
#include "system/loggerd/encoder/v4l_encoder.h"
#include "system/loggerd/monitor_nv12.h"

int main(int argc, char **argv) {
  constexpr int width = 536, height = 240;
  constexpr size_t bytes = width * height * 4;
  if (argc != 2) return 1;
  const auto *screen = static_cast<const uint8_t *>(mmap(nullptr, bytes, PROT_READ, MAP_SHARED, atoi(argv[1]), 0));
  if (screen == MAP_FAILED) return 1;
  // Keep library diagnostics out of the length-prefixed binary pipe.
  FILE *output = fdopen(dup(STDOUT_FILENO), "wb");
  if (!output || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;

  const EncoderInfo info = {
    .publish_name = "", .record = false, .is_live = true, .fps = 20,
    .get_settings = [](int) {
      return EncoderSettings{.encode_type = cereal::EncodeIndex::Type::QCAMERA_H264,
                             .bitrate = 1200000, .gop_size = 20};
    },
    INIT_ENCODE_FUNCTIONS(LivestreamNarrowRoadEncode),
  };
  std::vector<uint8_t> header;
  SafeQueue<VisionBuf *> free_inputs;
  VisionBuf inputs[3];
  auto [stride, lines, uv_lines, size] = get_nv12_info(width, height);
  for (auto &input : inputs) {
    input.allocate(size);
    memset(input.addr, 0, size);
    free_inputs.push(&input);
  }

  V4LEncoder::Options options;
  options.constrained_baseline = true;
  options.input_done_callback = [&](VisionBuf *input) { free_inputs.push(input); };
  options.packet_callback = [&](uint8_t *data, size_t len, int64_t, bool config, bool key) {
    if (config) {
      header.assign(data, data + len);
      return;
    }
    uint32_t n = len + (key ? header.size() : 0);
    if (fwrite(&n, sizeof(n), 1, output) != 1 ||
        (key && fwrite(header.data(), 1, header.size(), output) != header.size()) ||
        fwrite(data, 1, len, output) != len || fflush(output)) _exit(1);
  };
  V4LEncoder encoder(info, width, height, std::move(options));
  encoder.encoder_open();
  // Parent only advances the shared frame when the encoded packet has been read.
  uint32_t frame = 0;
  int command;
  while ((command = getchar()) != EOF) {
    auto *buf = free_inputs.pop();
    auto *y = static_cast<uint8_t *>(buf->addr);
    monitor_nv12(screen, width, height, y, y + stride * lines, stride);
    buf->sync(VISIONBUF_SYNC_TO_DEVICE);
    if (command & 1) encoder.request_keyframe();
    encoder.set_bitrate((command & 2) ? 600000 : 1200000);
    VisionIpcBufExtra extra = {};
    extra.frame_id = ++frame;
    extra.timestamp_eof = frame * 50000000ULL;
    encoder.encode_frame(buf, &extra);
  }
  encoder.encoder_close();
  for (auto &input : inputs) input.free();
  munmap(const_cast<uint8_t *>(screen), bytes);
  fclose(output);
  return 0;
}

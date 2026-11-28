// Diagnostic counters (UNICORN patch 2026-11-23): where GL-5 frames get lost.
//   udp_rx        UDP datagrams received from the sensor (asio receive handler)
//   udp_q_drop    datagrams dropped because the SDK packet queue (1024) was full
//   parse_err     datagrams rejected by GL5::parseStreamData (bad header / CS / page sequence)
//   frames        complete frames assembled
//   frame_q_drop  complete frames dropped because the frame queue (8) was full = the data callback was too slow
//   last_word     first 2 payload bytes of the last frame (sensor-side field, logged to see if it is a frame counter)
#pragma once
#include <atomic>
#include <cstdint>
namespace soslab { namespace diag {
inline std::atomic<uint64_t> udp_rx{0}, udp_q_drop{0}, parse_err{0}, frames{0}, frame_q_drop{0};
inline std::atomic<uint32_t> last_word{0};
} }

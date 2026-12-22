/* fpv.cpp - FHSS FPV video link on libdevourer (RTL8812AU / Jaguar1), both
 * ends in one binary.
 *
 *   fpv air    [options]   drone: UDP in (e.g. GStreamer RTP) -> hopping radio
 *   fpv ground [options]   ground: hopping radio -> UDP out (video player)
 *
 *   fpv air    --seed 0123abcd --channels 36,40,44,149 --slot-ms 20 --rate MCS3 -v
 *   fpv ground --seed 0123abcd --channels 36,40,44,149 --slot-ms 20 --udp-out 127.0.0.1:5600 -v
 *
 * On-air frame:
 *   radiotap (rate from --rate) | 802.11 mgmt hdr 24 B (probe-req, broadcast,
 *   SA = kLinkSa) | 'F' 'H' len_le16 | payload (one UDP datagram, may be 0) |
 *   HopSyncMarker 29 B (air slot number + phase)
 *
 * Hop order is devourer::HopSchedule: a keyed SipHash permutation per round
 * with --seed, round-robin without. Both ends map the same absolute slot to the
 * same channel; the ground recovers the air's slot clock from the marker in
 * every frame and retunes in lockstep with FastRetune. */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <libusb.h>

#include "DeviceSession.h"
#include "HopSchedule.h"
#include "IRadio.h"
#include "RadiotapBuilder.h"
#include "RxPacket.h"
#include "SignalStop.h"
#include "SweepSpec.h"
#include "UsbOpen.h"
#include "WiFiDriver.h"
#include "env_config.h"
#include "logger.h"
#include "usb_select.h"

/* ======================================================================== */
/* shared                                                                   */
/* ======================================================================== */
namespace fhss {

/* Same SA the devourer demos use, so rxdemo/txdemo can sniff this link too. */
static constexpr uint8_t kLinkSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
static constexpr size_t kHdr80211 = 24;
static constexpr size_t kLinkHdr = 4;
static constexpr size_t kMaxPayload = 3800;

/* The first FastRetune to each channel is cold (~45 ms on Jaguar1: the RF
 * cache is empty). Visit every channel once before the slot clock starts so
 * no live slot pays that. Ends on `park`. */
inline void prewarm(IRadio *radio, const std::vector<int> &channels, int park) {
  for (int ch : channels)
    radio->FastRetune(static_cast<uint8_t>(ch), true);
  radio->FastRetune(static_cast<uint8_t>(park), true);
}

/* --trace: open the CSV and write its header; nullptr when tracing is off. */
inline FILE *open_trace(const std::string &path, const char *header) {
  if (path.empty())
    return nullptr;
  FILE *f = std::fopen(path.c_str(), "w");
  if (!f)
    throw std::runtime_error("cannot open --trace file " + path);
  std::setvbuf(f, nullptr, _IOFBF, 1 << 16);
  std::fprintf(f, "%s\n", header);
  return f;
}

struct Options {
  std::vector<int> channels;  /* hopset, e.g. 36,40,44,149 */
  long slot_ms = 20;          /* dwell per channel */
  std::string seed;           /* hex; empty = sequential (public) order */
  std::string rate = "MCS3";  /* devourer TX-mode spec, e.g. MCS3, MCS1/40 */
  long guard_us = 2500;       /* no payload this close to a slot edge (air) */
  int udp_port = 5600;        /* air: listen port; ground: dest port */
  std::string udp_host = "127.0.0.1"; /* ground: dest host */
  std::string vid;            /* empty = auto-detect a known adapter */
  std::string pid;
  bool verbose = false;
  bool stbc = true;           /* STBC on 1-stream HT/VHT rates (--no-stbc) */
  bool sgi = true;            /* short guard interval on HT/VHT rates (--no-sgi) */
  std::string trace;          /* per-slot CSV trace file, empty = off */
  long lead_us = 1000;         /* ground: retune this early vs the fitted slot edge */
};

inline void usage(const char *argv0, bool air) {
  fprintf(stderr,
          "usage: fpv %s [options]\n"
          "  --channels LIST   hopset, devourer sweep syntax (default 36,40,44,149)\n"
          "  --slot-ms N       dwell per channel in ms (default 20)\n"
          "  --seed HEX        shared secret, 1..32 hex digits (default: sequential hop)\n"
          "%s"
          "  --vid 0xNNNN      USB vendor id  (default: auto, 0b05:17d2 ASUS USB-AC56\n"
          "  --pid 0xNNNN      USB product id  or 0bda:8812 RTL8812AU)\n"
          "  -v                per-second stats on stderr\n"
          "  --no-stbc         send without STBC (default: STBC on MCS0-7)\n"
          "  --no-sgi          send with the long guard interval (default: short GI)\n"
          "  --trace FILE      per-slot CSV trace (one row per dwell)\n",
          argv0,
          air ? "  --rate SPEC       on-air rate (default MCS3; e.g. MCS1, 6M, MCS2/40/SGI)\n"
                "  --guard-us N      hold payload within N us of a slot edge (default 2500)\n"
                "  --udp-port N      UDP port to read video from (default 5600)\n"
              : "  --udp-out H:P     where to send received payload (default 127.0.0.1:5600)\n"
                "  --lead-us N       retune N us before the fitted slot edge, to cover the\n"
                "                    air's TX latency (default 1000)\n");
}

inline Options parse_args(int argc, char **argv, bool air) {
  Options o;
  o.channels = devourer::parse_sweep_spec("36,40,44,149");
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    if (a == "--channels") {
      const std::string s = next();
      o.channels = devourer::parse_sweep_spec(s.c_str());
    } else if (a == "--slot-ms") {
      o.slot_ms = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--seed") {
      o.seed = next();
    } else if (a == "--rate" && air) {
      o.rate = next();
    } else if (a == "--guard-us" && air) {
      o.guard_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--udp-port" && air) {
      o.udp_port = std::atoi(next().c_str());
    } else if (a == "--udp-out" && !air) {
      const std::string s = next();
      const auto c = s.rfind(':');
      if (c == std::string::npos)
        throw std::invalid_argument("--udp-out wants host:port");
      o.udp_host = s.substr(0, c);
      o.udp_port = std::atoi(s.c_str() + c + 1);
    } else if (a == "--lead-us" && !air) {
      o.lead_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--vid") {
      o.vid = next();
    } else if (a == "--pid") {
      o.pid = next();
    } else if (a == "--no-stbc") {
      o.stbc = false;
    } else if (a == "--no-sgi") {
      o.sgi = false;
    } else if (a == "-v") {
      o.verbose = true;
    } else if (a == "--trace") {
      o.trace = next();
    } else if (a == "-h" || a == "--help") {
      usage(argv[0], air);
      std::exit(0);
    } else {
      usage(argv[0], air);
      throw std::invalid_argument("unknown option " + a);
    }
  }
  if (o.channels.empty())
    throw std::invalid_argument("empty --channels");
  if (o.slot_ms < 2)
    throw std::invalid_argument("--slot-ms must be >= 2");
  if (o.lead_us < 0 || o.lead_us * 2 >= o.slot_ms * 1000)
    throw std::invalid_argument("--lead-us must be >= 0 and < half a slot");
  if (o.guard_us < 0 || o.guard_us * 2 >= o.slot_ms * 1000)
    throw std::invalid_argument("--guard-us must be < half a slot");
  return o;
}

/* --rate plus STBC. STBC is on by default: with a 2T2R adapter (RTL8812AU)
 * both chains send the one stream (Alamouti), which gives transmit diversity
 * against fades. It only exists for one spatial stream on HT/VHT rates
 * (MCS0-7, VHT NSS 1); legacy rates are sent as is. A 1T1R adapter drops the
 * flag itself (devourer warns). --no-stbc turns it off; --rate .../STBC
 * still forces it.
 * Short GI (400 ns instead of 800 ns) is on by default too: ~11% more
 * airtime per frame, fine on short outdoor FPV paths. HT/VHT only.
 * --no-sgi turns it off; --rate .../SGI still forces it. */
inline devourer::TxMode tx_mode(const Options &o) {
  devourer::TxMode m = devourer::parse_tx_mode_str(o.rate);
  const bool one_ss = (m.mode == devourer::TxMode::Mode::HT && m.ht_mcs < 8) ||
                      (m.mode == devourer::TxMode::Mode::VHT && m.vht_nss == 1);
  if (o.stbc && one_ss)
    m.stbc = true;
  if (o.sgi && (m.mode == devourer::TxMode::Mode::HT ||
                m.mode == devourer::TxMode::Mode::VHT))
    m.sgi = true;
  return m;
}

/* Logger for the driver (WiFiDriver and the radio it creates). Jaguar1
 * logs some lines at info level for EVERY transmitted frame (e.g. "short gi
 * enabled,set sgi"), which floods the console and the journal, so the driver
 * only reports warnings and errors unless DEVOURER_LOG_LEVEL asks for more.
 * The program's own messages keep using the normal logger. */
inline std::shared_ptr<Logger> driver_logger() {
  auto l = std::make_shared<Logger>();
  l->set_level(Logger::Level::Warn);
  /* the JSON event lines ({"ev":"init.timing",...}) too, unless DEVOURER_EVENTS */
  if (!std::getenv("DEVOURER_EVENTS"))
    l->events().disable();
  if (std::getenv("DEVOURER_LOG_LEVEL") || std::getenv("DEVOURER_EVENTS"))
    apply_logging_env(*l);
  return l;
}

inline devourer::HopSchedule make_schedule(const Options &o) {
  return o.seed.empty()
             ? devourer::HopSchedule::sequential()
             : devourer::HopSchedule(devourer::HopSchedule::parse_seed(o.seed.c_str()));
}

/* devourer's open_selected_usb reads DEVOURER_VID / DEVOURER_PID; let the
 * command line set them unless the environment already does. */
/* Known RTL8812AU (Jaguar1) adapters, tried in this order. */
struct UsbId {
  uint16_t vid, pid;
  const char *name;
};
static constexpr UsbId kKnownAdapters[] = {
    {0x0b05, 0x17d2, "ASUS USB-AC56"},
    {0x0bda, 0x8812, "Realtek RTL8812AU"},
};

/* devourer's open_selected_usb reads DEVOURER_VID / DEVOURER_PID. --vid/--pid
 * (or those env vars) win; otherwise pick the first known adapter plugged in. */
inline void export_usb_ids(const Options &o, libusb_context *ctx) {
  if (!o.vid.empty())
    setenv("DEVOURER_VID", o.vid.c_str(), 1);
  if (!o.pid.empty())
    setenv("DEVOURER_PID", o.pid.c_str(), 1);
  if (std::getenv("DEVOURER_VID") || std::getenv("DEVOURER_PID"))
    return;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (const auto &k : kKnownAdapters) {
    for (ssize_t i = 0; i < n; ++i) {
      libusb_device_descriptor dd{};
      if (libusb_get_device_descriptor(list[i], &dd) == 0 &&
          dd.idVendor == k.vid && dd.idProduct == k.pid) {
        char v[8], p[8];
        std::snprintf(v, sizeof v, "0x%04x", k.vid);
        std::snprintf(p, sizeof p, "0x%04x", k.pid);
        setenv("DEVOURER_VID", v, 1);
        setenv("DEVOURER_PID", p, 1);
        std::fprintf(stderr, "fpv: using %s (%04x:%04x)\n", k.name, k.vid, k.pid);
        libusb_free_device_list(list, 1);
        return;
      }
    }
  }
  if (list)
    libusb_free_device_list(list, 1);
  std::fprintf(stderr, "fpv: no known adapter found (0b05:17d2, 0bda:8812); "
                       "trying devourer's default Realtek list\n");
}

} // namespace fhss

/* ======================================================================== */
/* air (transmitter)                                                        */
/* ======================================================================== */


using Clock = std::chrono::steady_clock;

static const uint16_t kDefaultPids[] = {0x8812, 0x0811, 0xa811, 0xb811, 0x881a};

/* The libusb event thread services async bulk-OUT completions; TX stalls
 * without it. Same pattern as devourer's examples/tx. */
static void usb_event_loop(libusb_context *ctx) {
  while (!g_devourer_should_stop) {
    timeval tv{0, 100000};
    libusb_handle_events_timeout_completed(ctx, &tv, nullptr);
  }
}

static int run_air(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/true);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_air: %s\n", e.what());
    return 2;
  }
  const devourer::HopSchedule sched = fhss::make_schedule(opt);
  const uint64_t slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* ---- UDP input -------------------------------------------------------- */
  int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) {
    perror("socket");
    return 1;
  }
  int rcvbuf = 4 << 20;
  setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  sockaddr_in sa{};
  sa.sin_family = AF_INET;
  sa.sin_addr.s_addr = htonl(INADDR_ANY);
  sa.sin_port = htons(static_cast<uint16_t>(opt.udp_port));
  if (bind(sock, reinterpret_cast<sockaddr *>(&sa), sizeof(sa)) < 0) {
    perror("bind");
    return 1;
  }

  /* ---- radio bring-up --------------------------------------------------- */
  devourer::DeviceSession session{logger};
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0)
    return 1;
  session.adopt_context(ctx);
  fhss::export_usb_ids(opt, ctx);
  libusb_device_handle *handle = open_selected_usb(
      ctx, logger, kDefaultPids, sizeof(kDefaultPids) / sizeof(kDefaultPids[0]));
  if (!handle)
    return 1;
  std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
  if (devourer::claim_interface_reset_reopen(ctx, handle, logger, true,
                                             usb_lock) != 0) {
    session.adopt_handle(handle);
    return 1;
  }
  session.adopt_handle(handle);
  session.adopt_lock(usb_lock);

  WiFiDriver driver{fhss::driver_logger()};
  auto owned = driver.CreateRadio(handle, nullptr, usb_lock,
                                  devourer_config_from_env());
  if (!owned) {
    logger->error("no driver for this chip in this libdevourer build");
    return 1;
  }
  session.adopt_device(std::move(owned));
  IRadio *radio = session.device();

  const uint64_t slot0 = 0;
  try {
    radio->InitWrite(SelectedChannel{
        .Channel = static_cast<uint8_t>(sched.channel(slot0, opt.channels)),
        .ChannelOffset = 0,
        .ChannelWidth = CHANNEL_WIDTH_20});
  } catch (const std::exception &e) {
    logger->error("InitWrite failed: {}", e.what());
    return 1;
  }
  std::thread usb_thread(usb_event_loop, ctx);

  devourer::TxMode mode;
  try {
    mode = fhss::tx_mode(opt);
  } catch (const std::exception &e) {
    logger->error("--rate {}: {}", opt.rate, e.what());
    g_devourer_should_stop = true;
    usb_thread.join();
    return 2;
  }
  radio->SetTxMode(mode);

  static uint8_t rxbuf_stale[65536];

  /* Frozen frame prefix: radiotap + 802.11 header. Payload and marker are
   * appended per frame. */
  std::vector<uint8_t> prefix = devourer::build_stream_radiotap(mode, true);
  {
    uint8_t h[fhss::kHdr80211] = {0x40, 0x00, 0x00, 0x00, 0xff, 0xff,
                                  0xff, 0xff, 0xff, 0xff};
    std::memcpy(h + 10, fhss::kLinkSa, 6);
    std::memcpy(h + 16, fhss::kLinkSa, 6);
    prefix.insert(prefix.end(), h, h + sizeof(h));
  }

  /* Startup: warm the retune cache, then throw away whatever video piled up
   * in the socket while the chip was initialising. Airing that backlog at
   * slot 0 (run4: 239 frames, 292 drops) delayed every marker behind it, and
   * the ground fitted its clock to those late markers. */
  fhss::prewarm(radio, opt.channels, sched.channel(0, opt.channels));
  {
    unsigned long stale = 0;
    while (recv(sock, rxbuf_stale, sizeof(rxbuf_stale), MSG_DONTWAIT) >= 0)
      ++stale;
    if (stale)
      logger->info("fpv_air: dropped {} stale UDP packets from startup", stale);
  }

  const auto t0 = Clock::now();
  /* A fresh epoch on every start tells the ground to re-anchor immediately
   * instead of slewing toward the new clock. */
  const uint32_t epoch = static_cast<uint32_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  auto now_us = [&]() -> uint64_t {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0)
            .count());
  };

  std::vector<uint8_t> frame;
  frame.reserve(prefix.size() + fhss::kLinkHdr + fhss::kMaxPayload + 64);
  auto send_frame = [&](const uint8_t *p, size_t n) -> bool {
    frame.assign(prefix.begin(), prefix.end());
    frame.push_back('F');
    frame.push_back('H');
    frame.push_back(static_cast<uint8_t>(n & 0xff));
    frame.push_back(static_cast<uint8_t>(n >> 8));
    frame.insert(frame.end(), p, p + n);
    const uint64_t us = now_us();
    devourer::HopSyncMarker m{sched.fingerprint(), epoch,
                              static_cast<uint32_t>(us % slot_us),
                              us / slot_us};
    const auto w = devourer::HopSyncMarker::encode(m);
    frame.insert(frame.end(), w.begin(), w.end());
    return radio->send_packet(frame.data(), frame.size());
  };

  logger->info("fpv_air: {} channels, slot {} ms, {} hop, rate {}, udp :{}",
               opt.channels.size(), opt.slot_ms,
               opt.seed.empty() ? "sequential" : "keyed", opt.rate,
               opt.udp_port);

  std::deque<std::vector<uint8_t>> queue;
  const size_t kQueueMax = 256;
  const uint64_t keepalive_us = slot_us / 4;
  uint64_t cur_slot = UINT64_MAX, last_tx_us = 0;
  uint8_t rxbuf[65536];

  /* --trace: one row per slot, written when the slot closes. t_us is local
   * time since start; slot numbers match the ground's trace row for row. */
  FILE *trace = nullptr;
  try {
    trace = fhss::open_trace(
        opt.trace, "t_us,slot,channel,switch_us,sent,bytes,fail,drop,toobig,queue");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
    usb_thread.join();
    return 2;
  }
  struct {
    uint64_t t_us = 0, slot = 0;
    int ch = 0;
    long long sw = 0;
    unsigned long sent = 0, bytes = 0, fail = 0, drop = 0, big = 0;
  } ts;
  auto trace_close_slot = [&](size_t qdepth) {
    if (!trace || cur_slot == UINT64_MAX)
      return;
    std::fprintf(trace, "%llu,%llu,%d,%lld,%lu,%lu,%lu,%lu,%lu,%zu\n",
                 (unsigned long long)ts.t_us, (unsigned long long)ts.slot,
                 ts.ch, ts.sw, ts.sent, ts.bytes, ts.fail, ts.drop, ts.big,
                 qdepth);
  };

  /* stats */
  unsigned long n_sent = 0, n_fail = 0, n_drop = 0, n_hops = 0, n_big = 0;
  long long sw_sum = 0, sw_max = 0;
  uint64_t next_stat = 1000000;

  while (!g_devourer_should_stop) {
    uint64_t us = now_us();
    const uint64_t slot = us / slot_us;

    /* 1. hop at the slot boundary */
    if (slot != cur_slot) {
      trace_close_slot(queue.size());
      const int ch = sched.channel(slot, opt.channels);
      const auto s0 = Clock::now();
      radio->FastRetune(static_cast<uint8_t>(ch), /*cache_rf=*/true);
      const long long sw = std::chrono::duration_cast<std::chrono::microseconds>(
                               Clock::now() - s0)
                               .count();
      sw_sum += sw;
      if (sw > sw_max)
        sw_max = sw;
      ++n_hops;
      cur_slot = slot;
      ts = {};
      ts.t_us = us;
      ts.slot = slot;
      ts.ch = ch;
      ts.sw = sw;
      us = now_us();
    }

    /* 2. pull whatever UDP is waiting (non-blocking) */
    for (;;) {
      const ssize_t r = recv(sock, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
      if (r < 0)
        break;
      if (static_cast<size_t>(r) > fhss::kMaxPayload) {
        ++n_big;
        ++ts.big;
        continue;
      }
      if (queue.size() >= kQueueMax) {
        queue.pop_front();
        ++n_drop;
        ++ts.drop;
      }
      queue.emplace_back(rxbuf, rxbuf + r);
    }

    /* 3. air payload outside the guard band around slot edges; the ground
     * retunes on an estimate of our clock, so edges are where frames die */
    const uint64_t phase = us % slot_us;
    const bool in_guard = phase < static_cast<uint64_t>(opt.guard_us) ||
                          phase + opt.guard_us >= slot_us;
    if (!in_guard) {
      while (!queue.empty()) {
        const auto &p = queue.front();
        if (send_frame(p.data(), p.size())) {
          ++n_sent;
          ++ts.sent;
          ts.bytes += p.size();
        } else {
          ++n_fail;
          ++ts.fail;
        }
        queue.pop_front();
        last_tx_us = now_us();
        const uint64_t ph = last_tx_us % slot_us;
        if (last_tx_us / slot_us != cur_slot || ph + opt.guard_us >= slot_us)
          break; /* slot edge reached mid-burst; rest waits for next slot */
      }
      if (now_us() - last_tx_us >= keepalive_us) {
        send_frame(nullptr, 0); /* marker-only keepalive */
        last_tx_us = now_us();
      }
    }

    /* 4. wait for more input, but never past the next slot edge or guard */
    us = now_us();
    const uint64_t to_edge = slot_us - (us % slot_us);
    int timeout_ms = static_cast<int>(to_edge / 1000);
    if (timeout_ms > 1)
      timeout_ms = 1;
    pollfd pfd{sock, POLLIN, 0};
    if (queue.empty())
      poll(&pfd, 1, timeout_ms);

    if (opt.verbose && us >= next_stat) {
      next_stat = us + 1000000;
      fprintf(stderr,
              "air: sent=%lu fail=%lu drop=%lu toobig=%lu hops=%lu "
              "switch_us avg=%lld max=%lld queue=%zu\n",
              n_sent, n_fail, n_drop, n_big, n_hops,
              n_hops ? sw_sum / static_cast<long long>(n_hops) : 0, sw_max,
              queue.size());
    }
  }

  trace_close_slot(queue.size());
  if (trace)
    std::fclose(trace);
  g_devourer_should_stop = true;
  usb_thread.join();
  radio->Stop();
  session.close();
  close(sock);
  return 0;
}

/* ======================================================================== */
/* ground (receiver)                                                        */
/* ======================================================================== */



static long long steady_us() {
  /* Monotonic us, offset by ~31 years. The follower's clock fit is
   * "local now - peer's elapsed time" and 0 means "no fit yet"; with the raw
   * monotonic clock (= time since boot) that goes negative when the peer has
   * been running longer than this host has been up (e.g. ground started, then
   * the drone powered on), and the follower never hopped. */
  constexpr long long kOffsetUs = 1000000000000000LL;
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
             .count() +
         kOffsetUs;
}

/* State shared between the RX callback thread and the hop loop. */
static uint32_t g_fp = 0;
static uint64_t g_slot_us = 0;
static std::atomic<long long> g_anchor_us{0};  /* local time of air slot 0 */
static std::atomic<long long> g_last_marker_us{0};
static std::atomic<uint32_t> g_epoch{0};
static std::atomic<int> g_rx_any{0};
static std::atomic<unsigned long> g_rx_payload{0}, g_rx_bytes{0},
    g_rx_crc{0}, g_rx_markers{0};
/* Per-dwell counters for --trace, reset by the hop loop at each retune. */
static std::atomic<unsigned long> g_d_frames{0}, g_d_payload{0}, g_d_bytes{0},
    g_d_crc{0}, g_d_markers{0};
static std::atomic<long> g_d_rssi{0}, g_d_snr{0};
static int g_out_sock = -1;
static sockaddr_in g_out_addr{};

static void on_packet(const Packet &pkt) {
  if (pkt.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return;
  g_rx_any.fetch_add(1, std::memory_order_relaxed);
  const uint8_t *d = pkt.Data.data();
  size_t n = pkt.Data.size();
  if (n < fhss::kHdr80211 + fhss::kLinkHdr ||
      std::memcmp(d + 10, fhss::kLinkSa, 6) != 0)
    return;
  /* Only the FCS protects the marker and the payload: drop flagged frames. */
  if (pkt.RxAtrib.crc_err || pkt.RxAtrib.icv_err) {
    g_rx_crc.fetch_add(1, std::memory_order_relaxed);
    g_d_crc.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  g_d_frames.fetch_add(1, std::memory_order_relaxed);
  g_d_rssi.fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  g_d_snr.fetch_add(pkt.RxAtrib.snr[0], std::memory_order_relaxed);
  if (pkt.RxAtrib.fcs_present && n >= 4)
    n -= 4;

  /* 1. hop clock: fit the air's slot-0 instant, slewed (max 2 ms jump,
   * 1/4 gain) so a single late frame cannot yank the schedule. */
  devourer::HopSyncMarker m;
  if (devourer::HopSyncMarker::decode(d, n, m) && m.fingerprint == g_fp &&
      m.phase_us < g_slot_us) {
    const long long now = steady_us();
    const long long observed = now - static_cast<long long>(m.phase_us) -
                               static_cast<long long>(m.slot * g_slot_us);
    long long anchor = g_anchor_us.load();
    /* Consecutive markers that disagree with the fit by more than 2 ms. One
     * is jitter (a frame that sat in the air's queue); three in a row means
     * the fit is wrong, e.g. it was taken from a startup backlog, and slewing
     * 0.5 ms per marker would take seconds. Snap instead. */
    static int far_run = 0;
    const long long err = anchor ? observed - anchor : 0;
    far_run = (err > 2000 || err < -2000) ? far_run + 1 : 0;
    if (!anchor || g_epoch.load() != m.epoch || far_run >= 3) {
      anchor = observed;
      far_run = 0;
    } else {
      long long e = err;
      if (e > 2000) e = 2000;
      if (e < -2000) e = -2000;
      anchor += e / 4;
    }
    g_anchor_us.store(anchor);
    g_epoch.store(m.epoch);
    g_last_marker_us.store(now);
    g_rx_markers.fetch_add(1, std::memory_order_relaxed);
    g_d_markers.fetch_add(1, std::memory_order_relaxed);
  }

  /* 2. payload */
  const uint8_t *lh = d + fhss::kHdr80211;
  if (lh[0] != 'F' || lh[1] != 'H')
    return;
  const size_t len = lh[2] | (static_cast<size_t>(lh[3]) << 8);
  if (len == 0 || fhss::kHdr80211 + fhss::kLinkHdr + len > n)
    return;
  sendto(g_out_sock, lh + fhss::kLinkHdr, len, 0,
         reinterpret_cast<sockaddr *>(&g_out_addr), sizeof(g_out_addr));
  g_rx_payload.fetch_add(1, std::memory_order_relaxed);
  g_rx_bytes.fetch_add(len, std::memory_order_relaxed);
  g_d_payload.fetch_add(1, std::memory_order_relaxed);
  g_d_bytes.fetch_add(len, std::memory_order_relaxed);
}

static int run_ground(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/false);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_ground: %s\n", e.what());
    return 2;
  }
  const devourer::HopSchedule sched = fhss::make_schedule(opt);
  g_fp = sched.fingerprint();
  g_slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  g_out_sock = socket(AF_INET, SOCK_DGRAM, 0);
  g_out_addr.sin_family = AF_INET;
  g_out_addr.sin_port = htons(static_cast<uint16_t>(opt.udp_port));
  if (g_out_sock < 0 ||
      inet_pton(AF_INET, opt.udp_host.c_str(), &g_out_addr.sin_addr) != 1) {
    fprintf(stderr, "fpv_ground: bad --udp-out host %s\n", opt.udp_host.c_str());
    return 2;
  }

  /* ---- radio bring-up --------------------------------------------------- */
  devourer::DeviceSession session{logger};
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0)
    return 1;
  session.adopt_context(ctx);
  fhss::export_usb_ids(opt, ctx);
  libusb_device_handle *handle = open_selected_usb(
      ctx, logger, kDefaultPids, sizeof(kDefaultPids) / sizeof(kDefaultPids[0]));
  if (!handle)
    return 1;
  std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
  if (devourer::claim_interface_reset_reopen(ctx, handle, logger, true,
                                             usb_lock) != 0) {
    session.adopt_handle(handle);
    return 1;
  }
  session.adopt_handle(handle);
  session.adopt_lock(usb_lock);

  WiFiDriver driver{fhss::driver_logger()};
  auto owned = driver.CreateRadio(handle, ctx, usb_lock,
                                  devourer_config_from_env());
  if (!owned) {
    logger->error("no driver for this chip in this libdevourer build");
    return 1;
  }
  session.adopt_device(std::move(owned));
  IRadio *radio = session.device();

  /* Init() brings the chip up and then blocks in the RX loop: own thread. */
  const SelectedChannel first{static_cast<uint8_t>(opt.channels[0]), 0,
                              CHANNEL_WIDTH_20};
  std::atomic<bool> rx_ended{false};
  std::thread rx([&]() {
    try {
      radio->Init(on_packet, first);
    } catch (const std::exception &e) {
      logger->error("RX failed: {}", e.what());
    }
    rx_ended = true;
  });

  /* Don't FastRetune while firmware/calibration is still running: wait for
   * the first frame of any kind (or 10 s on a silent band). */
  for (int w = 0; w < 10000 && !g_devourer_should_stop && !rx_ended &&
                  g_rx_any == 0;
       w += 50)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

  if (!rx_ended && !g_devourer_should_stop)
    fhss::prewarm(radio, opt.channels, opt.channels[0]);

  logger->info("fpv_ground: {} channels, slot {} ms, {} hop, out {}:{}, lead {} us",
               opt.channels.size(), opt.slot_ms,
               opt.seed.empty() ? "sequential" : "keyed", opt.udp_host,
               opt.udp_port, opt.lead_us);

  /* Acquire: sit on each channel for 2 rounds' worth of slots. The keyed
   * order visits every channel once per round, so the worst gap between two
   * visits is 2n-1 slots; this window always catches one. */
  const long long acquire_us =
      static_cast<long long>(g_slot_us) * 2 * opt.channels.size();
  size_t scan = 0;
  long long next_scan = steady_us() + acquire_us;
  uint64_t tuned_slot = UINT64_MAX;
  bool tracking = false;
  unsigned long n_hops = 0, n_lost = 0;
  long long next_stat = steady_us() + 1000000;

  /* --trace: one row per dwell, written at the next retune. slot is the air's
   * slot number while locked (join with the air trace on it) and -1 while
   * scanning. rssi/snr are path-A averages over the dwell's good frames. */
  FILE *trace = nullptr;
  try {
    trace = fhss::open_trace(opt.trace,
                             "t_us,slot,channel,state,retune_us,frames,payload,"
                             "bytes,crc_drop,markers,rssi,snr");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }
  const long long t_start = steady_us();
  struct {
    long long t_us = -1, slot = -1, retune_us = 0;
    int ch = 0;
    bool lock = false;
  } dw;
  /* close the current dwell (if any), then retune and open the next one */
  auto retune = [&](int ch, long long slot, bool lock, bool tune = true) {
    const long long t0 = steady_us();
    const unsigned long fr = g_d_frames.exchange(0), pl = g_d_payload.exchange(0),
                        by = g_d_bytes.exchange(0), crc = g_d_crc.exchange(0),
                        mk = g_d_markers.exchange(0);
    const long rs = g_d_rssi.exchange(0), sn = g_d_snr.exchange(0);
    if (trace && dw.t_us >= 0)
      std::fprintf(trace, "%lld,%lld,%d,%s,%lld,%lu,%lu,%lu,%lu,%lu,%.1f,%.1f\n",
                   dw.t_us, dw.slot, dw.ch, dw.lock ? "lock" : "scan",
                   dw.retune_us, fr, pl, by, crc, mk,
                   fr ? double(rs) / fr : 0.0, fr ? double(sn) / fr : 0.0);
    if (tune)
      radio->FastRetune(static_cast<uint8_t>(ch), true);
    const long long t1 = steady_us();
    dw.t_us = t0 - t_start;
    dw.slot = slot;
    dw.ch = ch;
    dw.lock = lock;
    dw.retune_us = t1 - t0;
  };

  while (!g_devourer_should_stop && !rx_ended) {
    const long long now = steady_us();
    const long long last = g_last_marker_us.load();
    if (last && now - last < static_cast<long long>(3 * g_slot_us)) {
      if (!tracking) {
        tracking = true;
        logger->info("hop: locked (epoch {:08x})", g_epoch.load());
      }
      /* The marker's phase is stamped when the air builds the frame, but the
       * frame airs later (USB + chip TX queue), so the fitted edge lags the
       * real one. --lead-us moves our retune earlier by that much. */
      const long long anchor = g_anchor_us.load();
      const long long t = now + opt.lead_us;
      if (anchor > 0 && t >= anchor) {
        const uint64_t slot = static_cast<uint64_t>(
            (t - anchor) / static_cast<long long>(g_slot_us));
        /* never step backwards on clock jitter */
        if (tuned_slot == UINT64_MAX || slot > tuned_slot) {
          retune(sched.channel(slot, opt.channels),
                 static_cast<long long>(slot), true);
          tuned_slot = slot;
          ++n_hops;
        }
      }
    } else {
      if (tracking) {
        tracking = false;
        tuned_slot = UINT64_MAX;
        ++n_lost;
        logger->warn("hop: lost sync, scanning");
        /* Re-anchor from the first marker heard while scanning rather than
         * slewing a fit that just failed. */
        g_anchor_us.store(0);
        next_scan = now;
      }
      if (now >= next_scan) {
        scan = (scan + 1) % opt.channels.size();
        retune(opt.channels[scan], -1, false);
        next_scan = now + acquire_us;
      }
    }

    if (opt.verbose && now >= next_stat) {
      next_stat = now + 1000000;
      fprintf(stderr,
              "ground: %s payload=%lu bytes=%lu markers=%lu crc_drop=%lu "
              "hops=%lu lost=%lu\n",
              tracking ? "LOCK" : "scan", g_rx_payload.load(),
              g_rx_bytes.load(), g_rx_markers.load(), g_rx_crc.load(), n_hops,
              n_lost);
    }
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  if (trace) {
    retune(dw.ch, -1, false, /*tune=*/false); /* flush the last dwell's row */
    std::fclose(trace);
  }
  radio->StopRxLoop();
  if (rx.joinable())
    rx.join();
  radio->Stop();
  session.close();
  close(g_out_sock);
  return 0;
}

/* ======================================================================== */
int main(int argc, char **argv) {
  const std::string role = argc >= 2 ? argv[1] : "";
  if (role == "air")
    return run_air(argc - 1, argv + 1);
  if (role == "ground")
    return run_ground(argc - 1, argv + 1);
  fprintf(stderr, "usage: fpv air|ground [options]   (fpv air --help)\n");
  return 2;
}

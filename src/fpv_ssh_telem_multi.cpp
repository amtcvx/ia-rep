/* fpv_ssh_telem_multi.cpp - fpv_ssh_telem over TWO adapters per side, one
 * hopping on 2.4 GHz and one on 5 GHz, every packet sent on both.
 *
 *   fpv_ssh_telem_multi air    [options]   drone:  2 adapters
 *   fpv_ssh_telem_multi ground [options]   ground: 2 adapters
 *
 *            hopset (default)   role
 *   link 0   1,6,11             2.4 GHz adapter (--usb0)
 *   link 1   149,153,157,161    5 GHz adapter   (--usb1)
 *
 * Same services as fpv_ssh_telem: video udp :5600 (air) -> udp 127.0.0.1:5600
 * (ground), TUN fpv0 10.5.0.2 (air) / 10.5.0.1 (ground) for ssh, telemetry
 * /dev/ttyS4 115200 (air) <-> udp 127.0.0.1:4242 down / :4243 up (ground).
 *
 * How it works
 *  - The two links are independent radios: own hopset, own seed, own SAs,
 *    own HopSyncMarkers. Each ground adapter fits its clock to its own air
 *    adapter, exactly like fpv_ssh_telem.
 *  - Every packet (video, IP, telemetry, both directions) gets a sequence
 *    number and is sent on BOTH links. The receiver delivers the first copy
 *    and drops the second (sliding window of 1024 per stream). No FEC.
 *  - On the drone both links run from one clock (same slot edges), so both
 *    adapters go quiet together in a window at the end of every slot:
 *
 *      | guard | air payload (video, IP, telem)          | quiet | guard |
 *
 *    The ground sends its uplink (IP, telemetry) only inside that quiet
 *    window, so the drone's receivers are never deafened by its own
 *    transmitter on the other band.
 *  - --trace FILE writes FILE_link0.csv and FILE_link1.csv (per slot, same
 *    columns as fpv/fpv_ssh traces) and FILE_pkts.csv: one row per received
 *    packet with the links that delivered it (mask 1 = link 0 only, 2 = link 1
 *    only, 3 = both). That is the measure of what the second band buys.
 *
 * Frame body: 'F' + type ('H' video, 'T' tunnel, 'M' telemetry) + len_le16 +
 * session_le16 + seq_le32 + payload [+ HopSyncMarker on air->ground frames].
 * Not compatible on air with the other fpv programs. */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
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

/* ======================================================================== */
/* shared                                                                   */
/* ======================================================================== */
namespace fhss {

static constexpr int kLinks = 2;
static constexpr size_t kHdr80211 = 24;
static constexpr size_t kLinkHdr = 10; /* 'F' type len16 sess16 seq32 */
static constexpr size_t kMaxPayload = 3800;
static const char *const kDefaultChannels[kLinks] = {"1,6,11", "149,153,157,161"};
static const char *const kBandName[kLinks] = {"2.4 GHz", "5 GHz"};

/* Link k: air frames ..d6:2(2k), ground frames ..d6:2(2k+1). Distinct from
 * the other fpv programs (..d6:00-03), whose frame format differs. */
inline void link_sa(int link, bool ground, uint8_t sa[6]) {
  static constexpr uint8_t base[5] = {0x57, 0x42, 0x75, 0x05, 0xd6};
  std::memcpy(sa, base, 5);
  sa[5] = static_cast<uint8_t>(0x20 + 2 * link + (ground ? 1 : 0));
}

inline long long steady_us() {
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

/* The first FastRetune to each channel is cold (~45 ms on Jaguar1). Visit
 * every channel once before the slot clock starts. Ends on `park`. */
inline void prewarm(IRadio *radio, const std::vector<int> &channels, int park) {
  for (int ch : channels)
    radio->FastRetune(static_cast<uint8_t>(ch), true);
  radio->FastRetune(static_cast<uint8_t>(park), true);
}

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

/* --trace run12 -> run12_link0.csv / run12_link1.csv / run12_pkts.csv */
inline std::string trace_name(const std::string &base, const std::string &suffix) {
  if (base.empty())
    return base;
  std::string stem = base;
  if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".csv") == 0)
    stem.resize(stem.size() - 4);
  return stem + "_" + suffix + ".csv";
}

struct Options {
  std::vector<int> channels[kLinks];
  std::string seed[kLinks];   /* hex; empty = sequential (public) order */
  std::string usb[kLinks];    /* "BUS:PORT" (lsusb -t), empty = auto */
  long slot_ms = 20;
  std::string rate = "MCS3";
  long guard_us = 2500;       /* nobody transmits this close to a slot edge */
  long quiet_us = 3000;       /* air silent at the end of each slot: uplink window */
  int udp_port = 5600;        /* air: video listen port; ground: video dest port */
  std::string udp_host = "127.0.0.1";
  std::string vid, pid;       /* restrict adapter search */
  bool verbose = false;
  bool stbc = true;
  bool sgi = true;
  std::string trace;
  long lead_us = 1000;        /* ground: retune this early vs the fitted edge */
  std::string tun = "fpv0";
  std::string tun_addr;
  int tun_mtu = 1400;
  std::string serial = "/dev/ttyS4"; /* air */
  int baud = 115200;                 /* air */
  std::string telem_host = "127.0.0.1"; /* ground */
  int telem_out_port = 4242;            /* ground */
  int telem_in_port = 4243;             /* ground, 0 = off */
};

inline void usage(const char *argv0, bool air) {
  fprintf(stderr,
          "usage: fpv_ssh_telem_multi %s [options]\n"
          "  --channels0 LIST  link 0 hopset (default 1,6,11, 2.4 GHz)\n"
          "  --channels1 LIST  link 1 hopset (default 149,153,157,161, 5 GHz)\n"
          "  --seed HEX        shared secret for both links (default: sequential hop)\n"
          "  --seed0/--seed1   per-link secret, overrides --seed\n"
          "  --usb0 BUS:PORT   link 0 adapter, as lsusb -t (default: first found)\n"
          "  --usb1 BUS:PORT   link 1 adapter (default: second found)\n"
          "  --slot-ms N       dwell per channel in ms (default 20)\n"
          "  --guard-us N      no TX within N us of a slot edge (default 2500)\n"
          "  --quiet-us N      air silent for N us before the end guard; the ground's\n"
          "                    uplink window (default 3000)\n"
          "%s"
          "  --vid/--pid 0xNNNN  only adapters with this id (default: 0b05:17d2, 0bda:8812)\n"
          "  -v                per-second stats on stderr\n"
          "  --no-stbc         send without STBC (default: STBC on MCS0-7)\n"
          "  --no-sgi          send with the long guard interval (default: short GI)\n"
          "  --trace FILE      FILE_link0.csv, FILE_link1.csv (per slot), FILE_pkts.csv\n"
          "  --tun NAME        TUN interface for the IP link (default fpv0; off = none)\n"
          "  --tun-addr CIDR   its address (default air 10.5.0.2/24, ground 10.5.0.1/24)\n"
          "  --tun-mtu N       its MTU (default 1400)\n"
          "  --rate SPEC       on-air rate, both links (default MCS3)\n",
          argv0,
          air ? "  --udp-port N      UDP port to read video from (default 5600)\n"
                "  --serial DEV      telemetry serial port (default /dev/ttyS4; off = none)\n"
                "  --baud N          its speed (default 115200)\n"
              : "  --udp-out H:P     where to send video (default 127.0.0.1:5600)\n"
                "  --telem-out H:P   telemetry downlink to (default 127.0.0.1:4242)\n"
                "  --telem-in PORT   telemetry uplink from udp PORT (default 4243; 0 = off)\n"
                "  --lead-us N       retune N us before the fitted slot edge (default 1000)\n");
}

inline Options parse_args(int argc, char **argv, bool air) {
  Options o;
  std::string seed_both;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    auto host_port = [&](std::string &h, int &p) {
      const std::string s = next();
      const auto c = s.rfind(':');
      if (c == std::string::npos)
        throw std::invalid_argument(a + " wants host:port");
      h = s.substr(0, c);
      p = std::atoi(s.c_str() + c + 1);
    };
    if (a == "--channels0" || a == "--channels1") {
      const std::string s = next();
      o.channels[a.back() - '0'] = devourer::parse_sweep_spec(s.c_str());
    } else if (a == "--seed") {
      seed_both = next();
    } else if (a == "--seed0" || a == "--seed1") {
      o.seed[a.back() - '0'] = next();
    } else if (a == "--usb0" || a == "--usb1") {
      const std::string s = next();
      if (s.find(':') == std::string::npos)
        throw std::invalid_argument(a + " wants BUS:PORT, e.g. 1:2.1 (lsusb -t)");
      o.usb[a.back() - '0'] = s;
    } else if (a == "--slot-ms") {
      o.slot_ms = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--rate") {
      o.rate = next();
    } else if (a == "--guard-us") {
      o.guard_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--quiet-us") {
      o.quiet_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--udp-port" && air) {
      o.udp_port = std::atoi(next().c_str());
    } else if (a == "--serial" && air) {
      o.serial = next();
    } else if (a == "--baud" && air) {
      o.baud = std::atoi(next().c_str());
    } else if (a == "--udp-out" && !air) {
      host_port(o.udp_host, o.udp_port);
    } else if (a == "--telem-out" && !air) {
      host_port(o.telem_host, o.telem_out_port);
    } else if (a == "--telem-in" && !air) {
      o.telem_in_port = std::atoi(next().c_str());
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
    } else if (a == "--tun") {
      o.tun = next();
    } else if (a == "--tun-addr") {
      o.tun_addr = next();
    } else if (a == "--tun-mtu") {
      o.tun_mtu = std::atoi(next().c_str());
    } else if (a == "-h" || a == "--help") {
      usage(argv[0], air);
      std::exit(0);
    } else {
      usage(argv[0], air);
      throw std::invalid_argument("unknown option " + a);
    }
  }
  for (int k = 0; k < kLinks; ++k) {
    if (o.channels[k].empty())
      o.channels[k] = devourer::parse_sweep_spec(kDefaultChannels[k]);
    if (o.channels[k].empty())
      throw std::invalid_argument("empty --channels" + std::to_string(k));
    if (o.seed[k].empty())
      o.seed[k] = seed_both;
  }
  if (o.usb[0] == o.usb[1] && !o.usb[0].empty())
    throw std::invalid_argument("--usb0 and --usb1 name the same adapter");
  if (o.tun_addr.empty())
    o.tun_addr = air ? "10.5.0.2/24" : "10.5.0.1/24";
  if (o.tun_mtu < 576 || o.tun_mtu > static_cast<int>(kMaxPayload))
    throw std::invalid_argument("--tun-mtu must be 576..3800");
  {
    static const int kBauds[] = {9600, 19200, 38400, 57600, 115200, 230400,
                                 460800, 500000, 921600, 1000000, 1500000};
    bool ok = false;
    for (int b : kBauds)
      ok = ok || b == o.baud;
    if (!ok)
      throw std::invalid_argument("--baud must be one of 9600..1500000 (standard rates)");
  }
  if (o.slot_ms < 2)
    throw std::invalid_argument("--slot-ms must be >= 2");
  const long slot_us = o.slot_ms * 1000;
  if (o.lead_us < 0 || o.lead_us * 2 >= slot_us)
    throw std::invalid_argument("--lead-us must be >= 0 and < half a slot");
  if (o.guard_us < 0 || o.quiet_us < 500)
    throw std::invalid_argument("--guard-us must be >= 0, --quiet-us >= 500");
  if (slot_us - 2 * o.guard_us - o.quiet_us < 2000)
    throw std::invalid_argument(
        "air payload window under 2 ms: raise --slot-ms or lower --guard-us/--quiet-us");
  return o;
}

/* --rate plus STBC / short GI defaults (see fpv_ssh_telem.cpp). */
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

inline devourer::HopSchedule make_schedule(const std::string &seed) {
  return seed.empty() ? devourer::HopSchedule::sequential()
                      : devourer::HopSchedule(devourer::HopSchedule::parse_seed(seed.c_str()));
}

inline int open_tun(const Options &o) {
  if (o.tun == "off")
    return -1;
  const int fd = ::open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0)
    throw std::runtime_error("open /dev/net/tun failed (run as root / CAP_NET_ADMIN)");
  ifreq ifr{};
  ifr.ifr_flags = IFF_TUN | IFF_NO_PI;
  std::strncpy(ifr.ifr_name, o.tun.c_str(), IFNAMSIZ - 1);
  if (ioctl(fd, TUNSETIFF, &ifr) < 0) {
    ::close(fd);
    throw std::runtime_error("TUNSETIFF " + o.tun + " failed (run as root)");
  }
  const std::string cmd = "ip addr flush dev " + o.tun + " && ip addr add " +
                          o.tun_addr + " dev " + o.tun + " && ip link set " +
                          o.tun + " mtu " + std::to_string(o.tun_mtu) + " up";
  if (std::system(cmd.c_str()) != 0) {
    ::close(fd);
    throw std::runtime_error("configuring " + o.tun + " failed: " + cmd);
  }
  std::fprintf(stderr, "fpv_ssh_telem_multi: %s up, %s, mtu %d\n", o.tun.c_str(),
               o.tun_addr.c_str(), o.tun_mtu);
  return fd;
}

inline int open_serial(const Options &o) {
  if (o.serial == "off")
    return -1;
  speed_t sp;
  switch (o.baud) {
  case 9600: sp = B9600; break;
  case 19200: sp = B19200; break;
  case 38400: sp = B38400; break;
  case 57600: sp = B57600; break;
  case 115200: sp = B115200; break;
  case 230400: sp = B230400; break;
  case 460800: sp = B460800; break;
  case 500000: sp = B500000; break;
  case 921600: sp = B921600; break;
  case 1000000: sp = B1000000; break;
  default: sp = B1500000; break;
  }
  const int fd = ::open(o.serial.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0)
    throw std::runtime_error("open " + o.serial + " failed: " + std::strerror(errno));
  termios t{};
  if (tcgetattr(fd, &t) != 0) {
    ::close(fd);
    throw std::runtime_error(o.serial + " is not a tty");
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CRTSCTS | CSTOPB);
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  cfsetispeed(&t, sp);
  cfsetospeed(&t, sp);
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    ::close(fd);
    throw std::runtime_error("configuring " + o.serial + " failed");
  }
  tcflush(fd, TCIOFLUSH);
  std::fprintf(stderr, "fpv_ssh_telem_multi: telemetry on %s %d 8N1\n",
               o.serial.c_str(), o.baud);
  return fd;
}

inline std::vector<uint8_t> make_prefix(const devourer::TxMode &mode,
                                        const uint8_t sa[6]) {
  std::vector<uint8_t> prefix = devourer::build_stream_radiotap(mode, true);
  uint8_t h[kHdr80211] = {0x40, 0x00, 0x00, 0x00, 0xff, 0xff,
                          0xff, 0xff, 0xff, 0xff};
  std::memcpy(h + 10, sa, 6);
  std::memcpy(h + 16, sa, 6);
  prefix.insert(prefix.end(), h, h + sizeof(h));
  return prefix;
}

/* prefix + link header + payload; the caller may append a marker. */
inline void build_frame(std::vector<uint8_t> &f, const std::vector<uint8_t> &prefix,
                        char type, uint16_t sess, uint32_t seq, const uint8_t *p,
                        size_t n) {
  f.assign(prefix.begin(), prefix.end());
  const uint8_t h[kLinkHdr] = {'F',
                               static_cast<uint8_t>(type),
                               static_cast<uint8_t>(n & 0xff),
                               static_cast<uint8_t>(n >> 8),
                               static_cast<uint8_t>(sess & 0xff),
                               static_cast<uint8_t>(sess >> 8),
                               static_cast<uint8_t>(seq & 0xff),
                               static_cast<uint8_t>(seq >> 8),
                               static_cast<uint8_t>(seq >> 16),
                               static_cast<uint8_t>(seq >> 24)};
  f.insert(f.end(), h, h + kLinkHdr);
  if (n)
    f.insert(f.end(), p, p + n);
}

/* One of our frames, parsed. */
struct Parsed {
  char type = 0;
  uint16_t sess = 0;
  uint32_t seq = 0;
  const uint8_t *p = nullptr;
  size_t n = 0;
  const uint8_t *frame = nullptr; /* whole 802.11 frame, FCS stripped */
  size_t frame_len = 0;
};

/* 1 = ours and intact, 0 = not from `sa`, -1 = from `sa` but CRC-damaged or
 * truncated. */
inline int parse_frame(const Packet &pkt, const uint8_t sa[6], Parsed &out) {
  if (pkt.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return 0;
  const uint8_t *d = pkt.Data.data();
  size_t len = pkt.Data.size();
  if (len < kHdr80211 + kLinkHdr || std::memcmp(d + 10, sa, 6) != 0)
    return 0;
  if (pkt.RxAtrib.crc_err || pkt.RxAtrib.icv_err)
    return -1;
  if (pkt.RxAtrib.fcs_present && len >= 4)
    len -= 4;
  const uint8_t *lh = d + kHdr80211;
  if (lh[0] != 'F')
    return -1;
  out.type = static_cast<char>(lh[1]);
  out.n = lh[2] | (static_cast<size_t>(lh[3]) << 8);
  out.sess = static_cast<uint16_t>(lh[4] | (lh[5] << 8));
  out.seq = static_cast<uint32_t>(lh[6]) | (static_cast<uint32_t>(lh[7]) << 8) |
            (static_cast<uint32_t>(lh[8]) << 16) | (static_cast<uint32_t>(lh[9]) << 24);
  if (kHdr80211 + kLinkHdr + out.n > len)
    return -1;
  out.p = lh + kLinkHdr;
  out.frame = d;
  out.frame_len = len;
  return 1;
}

/* Per-packet trace records, one single-producer ring per link (the link's RX
 * thread) drained by the main loop. Lock-free: RX callbacks must not lock. */
struct PktRec {
  long long t_us;
  uint32_t seq;
  char stream;
  uint8_t mask;
};
class PktRing {
public:
  bool push(const PktRec &r) {
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t next = (h + 1) % kN;
    if (next == tail_.load(std::memory_order_acquire))
      return false;
    buf_[h] = r;
    head_.store(next, std::memory_order_release);
    return true;
  }
  bool pop(PktRec &r) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire))
      return false;
    r = buf_[t];
    tail_.store((t + 1) % kN, std::memory_order_release);
    return true;
  }

private:
  static constexpr size_t kN = 16384;
  PktRec buf_[kN];
  std::atomic<size_t> head_{0}, tail_{0};
};

/* First-copy-wins de-duplication for one stream, shared by both links' RX
 * threads, lock-free. Slot seq % 1024 holds (session, seq, mask of links that
 * delivered it). A copy whose seq is already there is a duplicate; one older
 * than what its slot holds is stale (fell out of the window) and dropped.
 * When a slot is reused, the old packet "retires": its mask says whether
 * link 0, link 1 or both delivered it, and goes to the stats and trace. */
class Dedup {
public:
  explicit Dedup(char stream) : stream_(stream) {
    for (auto &e : tab_)
      e.store(0, std::memory_order_relaxed);
  }

  /* true = first copy, deliver it. */
  bool accept(uint16_t sess, uint32_t seq, int link, PktRing *ring) {
    const size_t idx = seq % kN;
    const uint64_t bit = 1ull << link;
    const uint64_t key = kUsed | (static_cast<uint64_t>(sess) << 34) |
                         (static_cast<uint64_t>(seq) << 2);
    uint64_t v = tab_[idx].load(std::memory_order_acquire);
    for (;;) {
      if (v && (v & ~3ull) == key) {
        if (v & bit)
          return false; /* same copy twice */
        if (tab_[idx].compare_exchange_weak(v, v | bit)) {
          dup_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
        continue;
      }
      if (v) {
        const uint16_t vs = static_cast<uint16_t>(v >> 34);
        const uint32_t vq = static_cast<uint32_t>(v >> 2);
        if (vs == sess && static_cast<int32_t>(seq - vq) < 0) {
          stale_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
      }
      if (tab_[idx].compare_exchange_weak(v, key | bit)) {
        if (v)
          retire(v, ring);
        first_[link].fetch_add(1, std::memory_order_relaxed);
        return true;
      }
    }
  }

  void stats(char *buf, size_t n) const {
    std::snprintf(buf, n, "%c first0=%lu first1=%lu dup=%lu | only0=%lu only1=%lu both=%lu",
                  stream_, first_[0].load(), first_[1].load(), dup_.load(),
                  only_[0].load(), only_[1].load(), both_.load());
  }

private:
  void retire(uint64_t v, PktRing *ring) {
    const uint8_t mask = static_cast<uint8_t>(v & 3);
    if (mask == 3)
      both_.fetch_add(1, std::memory_order_relaxed);
    else if (mask)
      only_[mask - 1].fetch_add(1, std::memory_order_relaxed);
    if (ring)
      ring->push({steady_us(), static_cast<uint32_t>(v >> 2), stream_, mask});
  }

  static constexpr size_t kN = 1024;
  static constexpr uint64_t kUsed = 1ull << 63;
  const char stream_;
  std::atomic<uint64_t> tab_[kN];
  std::atomic<unsigned long> first_[kLinks]{}, only_[kLinks]{}, both_{0}, dup_{0},
      stale_{0};
};

/* Known RTL8812AU (Jaguar1) adapters. */
struct UsbId {
  uint16_t vid, pid;
  const char *name;
};
static constexpr UsbId kKnownAdapters[] = {
    {0x0b05, 0x17d2, "ASUS USB-AC56"},
    {0x0bda, 0x8812, "Realtek RTL8812AU"},
};

struct FoundAdapter {
  uint16_t vid, pid;
  uint8_t bus;
  std::string port;
  std::string name;
};

inline std::string port_path(libusb_device *dev) {
  uint8_t ports[8];
  const int pc = libusb_get_port_numbers(dev, ports, sizeof(ports));
  std::string path;
  for (int p = 0; p < pc; ++p)
    path += (path.empty() ? "" : ".") + std::to_string(ports[p]);
  return path;
}

inline std::vector<FoundAdapter> find_adapters(libusb_context *ctx, const Options &o) {
  std::vector<FoundAdapter> out;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n; ++i) {
    libusb_device_descriptor dd{};
    if (libusb_get_device_descriptor(list[i], &dd) != 0)
      continue;
    const char *name = nullptr;
    if (!o.vid.empty() || !o.pid.empty()) {
      if ((o.vid.empty() || dd.idVendor == std::strtoul(o.vid.c_str(), nullptr, 0)) &&
          (o.pid.empty() || dd.idProduct == std::strtoul(o.pid.c_str(), nullptr, 0)))
        name = "--vid/--pid match";
    } else {
      for (const auto &k : kKnownAdapters)
        if (dd.idVendor == k.vid && dd.idProduct == k.pid)
          name = k.name;
    }
    if (name)
      out.push_back({dd.idVendor, dd.idProduct, libusb_get_bus_number(list[i]),
                     port_path(list[i]), name});
  }
  if (list)
    libusb_free_device_list(list, 1);
  std::sort(out.begin(), out.end(), [](const FoundAdapter &a, const FoundAdapter &b) {
    return a.bus != b.bus ? a.bus < b.bus : a.port < b.port;
  });
  return out;
}

/* Which adapter serves which link: --usb0/--usb1, else the first two found
 * in bus/port order. Empty result (after an error message) on failure. */
inline std::vector<std::pair<uint8_t, std::string>> pick_adapters(const Options &o) {
  std::vector<std::pair<uint8_t, std::string>> where(kLinks);
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0)
    return {};
  const auto found = find_adapters(ctx, o);
  libusb_exit(ctx);
  for (const auto &f : found)
    fprintf(stderr, "fpv_ssh_telem_multi: found %s %04x:%04x bus %u port %s\n",
            f.name.c_str(), f.vid, f.pid, f.bus, f.port.c_str());
  size_t next = 0;
  for (int k = 0; k < kLinks; ++k) {
    if (!o.usb[k].empty()) {
      const auto c = o.usb[k].find(':');
      where[k] = {static_cast<uint8_t>(std::atoi(o.usb[k].c_str())), o.usb[k].substr(c + 1)};
      continue;
    }
    while (next < found.size()) {
      const std::string id = std::to_string(found[next].bus) + ":" + found[next].port;
      bool taken = false;
      for (int j = 0; j < kLinks; ++j)
        taken = taken || (j != k && o.usb[j] == id);
      if (!taken)
        break;
      ++next;
    }
    if (next >= found.size()) {
      fprintf(stderr, "fpv_ssh_telem_multi: need %d adapters, found %zu "
                      "(see --usb0/--usb1, --vid/--pid)\n",
              kLinks, found.size());
      return {};
    }
    where[k] = {found[next].bus, found[next].port};
    ++next;
  }
  return where;
}

inline libusb_device_handle *open_at(libusb_context *ctx, uint8_t bus,
                                     const std::string &port) {
  libusb_device_handle *h = nullptr;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n && !h; ++i)
    if (libusb_get_bus_number(list[i]) == bus && port_path(list[i]) == port &&
        libusb_open(list[i], &h) != 0)
      h = nullptr;
  if (list)
    libusb_free_device_list(list, 1);
  return h;
}

/* One adapter: its own libusb context, session and driver. */
struct Adapter {
  explicit Adapter(std::shared_ptr<Logger> l) : logger(l), session(l), driver(driver_logger()) {}
  std::shared_ptr<Logger> logger;
  devourer::DeviceSession session;
  WiFiDriver driver;
  libusb_context *ctx = nullptr;
  IRadio *radio = nullptr;

  /* air: pass_ctx=false (a separate libusb event thread pumps it);
   * ground: pass_ctx=true (Init's RX loop pumps it). */
  bool open(int link, uint8_t bus, const std::string &port, bool pass_ctx) {
    if (libusb_init(&ctx) < 0)
      return false;
    session.adopt_context(ctx);
    libusb_device_handle *handle = open_at(ctx, bus, port);
    if (!handle) {
      logger->error("link {}: cannot open adapter on bus {} port {}", link, bus, port);
      return false;
    }
    std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
    if (devourer::claim_interface_reset_reopen(ctx, handle, logger, true, usb_lock) != 0) {
      session.adopt_handle(handle);
      return false;
    }
    session.adopt_handle(handle);
    session.adopt_lock(usb_lock);
    auto owned = driver.CreateRadio(handle, pass_ctx ? ctx : nullptr, usb_lock,
                                    devourer_config_from_env());
    if (!owned) {
      logger->error("no driver for this chip in this libdevourer build");
      return false;
    }
    session.adopt_device(std::move(owned));
    radio = session.device();
    logger->info("link {} ({}): adapter bus {} port {}", link, kBandName[link], bus, port);
    return true;
  }
};

} // namespace fhss

using Clock = std::chrono::steady_clock;

static void usb_event_loop(libusb_context *ctx) {
  while (!g_devourer_should_stop) {
    timeval tv{0, 100000};
    libusb_handle_events_timeout_completed(ctx, &tv, nullptr);
  }
}

static uint16_t random_session() {
  std::random_device rd;
  return static_cast<uint16_t>(rd() & 0xffff);
}

/* ======================================================================== */
/* air: two adapters, one clock                                             */
/* ======================================================================== */

/* State the RX callbacks share with the main loop (statics: the callbacks
 * are plain lambdas called from the adapters' RX threads). */
static int a_tun_fd = -1, a_ser_fd = -1;
static uint8_t a_ground_sa[fhss::kLinks][6];
static fhss::Dedup a_dd_tun('T'), a_dd_tel('M');
static fhss::PktRing a_ring[fhss::kLinks];
static std::atomic<bool> a_tracing{false};
static std::atomic<unsigned long> a_rx_frames[fhss::kLinks], a_rx_crc[fhss::kLinks];
static std::atomic<unsigned long> a_up_ip{0}, a_up_tel{0}, a_up_tel_bytes{0};

static void air_on_packet(int link, const Packet &pkt) {
  fhss::Parsed f;
  const int r = fhss::parse_frame(pkt, a_ground_sa[link], f);
  if (r == 0)
    return;
  if (r < 0) {
    a_rx_crc[link].fetch_add(1, std::memory_order_relaxed);
    return;
  }
  a_rx_frames[link].fetch_add(1, std::memory_order_relaxed);
  fhss::PktRing *ring = a_tracing ? &a_ring[link] : nullptr;
  if (f.type == 'T' && f.n && a_tun_fd >= 0) {
    if (a_dd_tun.accept(f.sess, f.seq, link, ring) && ::write(a_tun_fd, f.p, f.n) > 0)
      a_up_ip.fetch_add(1, std::memory_order_relaxed);
  } else if (f.type == 'M' && f.n && a_ser_fd >= 0) {
    if (a_dd_tel.accept(f.sess, f.seq, link, ring) && ::write(a_ser_fd, f.p, f.n) > 0) {
      a_up_tel.fetch_add(1, std::memory_order_relaxed);
      a_up_tel_bytes.fetch_add(f.n, std::memory_order_relaxed);
    }
  }
}

static int run_air(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/true);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_ssh_telem_multi air: %s\n", e.what());
    return 2;
  }
  constexpr int L = fhss::kLinks;
  std::vector<devourer::HopSchedule> sched;
  for (int k = 0; k < L; ++k)
    sched.push_back(fhss::make_schedule(opt.seed[k]));
  const uint64_t slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;
  /* payload window [guard, pay_end); quiet [pay_end, slot - guard) */
  const uint64_t pay_end = slot_us - opt.guard_us - opt.quiet_us;

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* ---- UDP video input ---------------------------------------------------- */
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

  /* ---- two radios ---------------------------------------------------------- */
  const auto where = fhss::pick_adapters(opt);
  if (where.empty())
    return 1;
  std::vector<std::unique_ptr<fhss::Adapter>> ad;
  std::vector<std::thread> usb_threads, rx_threads;
  std::atomic<int> rx_dead{0};
  auto shutdown = [&]() {
    for (auto &a : ad)
      if (a->radio)
        a->radio->StopRxLoop();
    for (auto &t : rx_threads)
      if (t.joinable())
        t.join();
    g_devourer_should_stop = true;
    for (auto &t : usb_threads)
      if (t.joinable())
        t.join();
    for (auto &a : ad) {
      if (a->radio)
        a->radio->Stop();
      a->session.close();
    }
  };
  for (int k = 0; k < L; ++k) {
    ad.push_back(std::make_unique<fhss::Adapter>(logger));
    if (!ad[k]->open(k, where[k].first, where[k].second, /*pass_ctx=*/false)) {
      shutdown();
      return 1;
    }
    try {
      ad[k]->radio->InitWrite(SelectedChannel{
          .Channel = static_cast<uint8_t>(sched[k].channel(0, opt.channels[k])),
          .ChannelOffset = 0,
          .ChannelWidth = CHANNEL_WIDTH_20});
    } catch (const std::exception &e) {
      logger->error("link {}: InitWrite failed: {}", k, e.what());
      shutdown();
      return 1;
    }
    usb_threads.emplace_back(usb_event_loop, ad[k]->ctx);
  }

  int tun_fd = -1, ser_fd = -1;
  devourer::TxMode mode;
  try {
    tun_fd = fhss::open_tun(opt);
    ser_fd = fhss::open_serial(opt);
    mode = fhss::tx_mode(opt);
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    shutdown();
    if (tun_fd >= 0)
      ::close(tun_fd);
    return 1;
  }
  a_tun_fd = tun_fd;
  a_ser_fd = ser_fd;
  a_tracing = !opt.trace.empty();
  std::vector<std::vector<uint8_t>> prefix(L);
  for (int k = 0; k < L; ++k) {
    fhss::link_sa(k, /*ground=*/true, a_ground_sa[k]);
    uint8_t air_sa[6];
    fhss::link_sa(k, /*ground=*/false, air_sa);
    prefix[k] = fhss::make_prefix(mode, air_sa);
    ad[k]->radio->SetTxMode(mode);
    IRadio *radio = ad[k]->radio;
    rx_threads.emplace_back([radio, k, &rx_dead, logger]() {
      try {
        /* Callback rule (IRadio.h): no device calls and no locks in here. */
        radio->StartRxLoop([k](const Packet &p) { air_on_packet(k, p); });
      } catch (const std::exception &e) {
        logger->error("link {}: air RX loop died: {} (TX continues)", k, e.what());
      }
      rx_dead.fetch_or(1 << k);
    });
  }

  for (int k = 0; k < L; ++k)
    fhss::prewarm(ad[k]->radio, opt.channels[k], sched[k].channel(0, opt.channels[k]));
  static uint8_t rxbuf[65536];
  {
    unsigned long stale = 0;
    while (recv(sock, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) >= 0)
      ++stale;
    if (stale)
      logger->info("dropped {} stale UDP packets from startup", stale);
  }

  /* ---- traces ------------------------------------------------------------- */
  FILE *trace[L] = {nullptr, nullptr};
  FILE *ptrace = nullptr;
  try {
    for (int k = 0; k < L; ++k)
      trace[k] = fhss::open_trace(
          fhss::trace_name(opt.trace, "link" + std::to_string(k)),
          "t_us,slot,channel,switch_us,sent,bytes,fail,drop,toobig,queue");
    ptrace = fhss::open_trace(fhss::trace_name(opt.trace, "pkts"),
                              "t_us,stream,seq,mask");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }

  const auto t0 = Clock::now();
  const uint32_t epoch = static_cast<uint32_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  auto now_us = [&]() -> uint64_t {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
  };
  const uint16_t sess = random_session();
  uint32_t seq_h = 0, seq_t = 0, seq_m = 0;

  struct LinkStat {
    unsigned long sent = 0, bytes = 0, fail = 0;
  };
  LinkStat ls[L], ts[L];
  long long sw[L] = {0, 0};
  uint64_t ts_t_us = 0;
  int ts_ch[L] = {0, 0};
  std::vector<uint8_t> frame;
  frame.reserve(512 + fhss::kLinkHdr + fhss::kMaxPayload);

  /* Send one packet on both links (same seq). True if either went out. */
  auto send_both = [&](char type, uint32_t seq, const uint8_t *p, size_t n) {
    bool any = false;
    for (int k = 0; k < L; ++k) {
      fhss::build_frame(frame, prefix[k], type, sess, seq, p, n);
      const uint64_t us = now_us();
      devourer::HopSyncMarker m{sched[k].fingerprint(), epoch,
                                static_cast<uint32_t>(us % slot_us), us / slot_us};
      const auto w = devourer::HopSyncMarker::encode(m);
      frame.insert(frame.end(), w.begin(), w.end());
      if (ad[k]->radio->send_packet(frame.data(), frame.size())) {
        any = true;
        ++ls[k].sent;
        ++ts[k].sent;
        ls[k].bytes += n;
        ts[k].bytes += n;
      } else {
        ++ls[k].fail;
        ++ts[k].fail;
      }
    }
    return any;
  };

  logger->info("fpv_ssh_telem_multi air: link0 {} ch, link1 {} ch, slot {} ms, "
               "payload {}..{} us, quiet {} us, rate {}{}{}",
               opt.channels[0].size(), opt.channels[1].size(), opt.slot_ms,
               opt.guard_us, pay_end, opt.quiet_us, opt.rate,
               mode.stbc ? " STBC" : "", mode.sgi ? " SGI" : "");

  std::deque<std::vector<uint8_t>> queue, tunq, tmq;
  const size_t kQueueMax = 256, kSmallQueueMax = 64;
  std::vector<uint8_t> tm_acc;
  uint64_t tm_acc_us = 0;
  const size_t kTmBatch = 255;
  const uint64_t kTmMaxAgeUs = 10000;
  unsigned long n_drop = 0, n_big = 0, n_hops = 0, ip_dn = 0, ip_drop = 0, tm_dn = 0,
                tm_drop = 0, ts_drop = 0, ts_big = 0;
  long long sw_max = 0;
  const uint64_t keepalive_us = slot_us / 4;
  uint64_t cur_slot = UINT64_MAX, last_tx_us = 0, next_stat = 1000000;

  auto trace_close_slot = [&]() {
    if (cur_slot == UINT64_MAX)
      return;
    for (int k = 0; k < L; ++k)
      if (trace[k])
        std::fprintf(trace[k], "%llu,%llu,%d,%lld,%lu,%lu,%lu,%lu,%lu,%zu\n",
                     (unsigned long long)ts_t_us, (unsigned long long)cur_slot,
                     ts_ch[k], sw[k], ts[k].sent, ts[k].bytes, ts[k].fail, ts_drop,
                     ts_big, queue.size());
  };
  auto push_bounded = [](std::deque<std::vector<uint8_t>> &q, size_t max,
                         std::vector<uint8_t> &&v, unsigned long &drop) {
    if (q.size() >= max) {
      q.pop_front();
      ++drop;
    }
    q.push_back(std::move(v));
  };

  while (!g_devourer_should_stop) {
    uint64_t us = now_us();
    const uint64_t slot = us / slot_us;

    /* 1. hop both adapters at the slot edge (same clock, own hopsets) */
    if (slot != cur_slot) {
      trace_close_slot();
      for (int k = 0; k < L; ++k) {
        const int ch = sched[k].channel(slot, opt.channels[k]);
        const auto s0 = Clock::now();
        ad[k]->radio->FastRetune(static_cast<uint8_t>(ch), true);
        sw[k] = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - s0)
                    .count();
        sw_max = std::max(sw_max, sw[k]);
        ts_ch[k] = ch;
        ts[k] = {};
      }
      ++n_hops;
      cur_slot = slot;
      ts_t_us = us;
      ts_drop = ts_big = 0;
      us = now_us();
    }

    /* 2. inputs: video UDP, serial telemetry (batched), TUN */
    for (;;) {
      const ssize_t r = recv(sock, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
      if (r < 0)
        break;
      if (static_cast<size_t>(r) > fhss::kMaxPayload) {
        ++n_big;
        ++ts_big;
        continue;
      }
      unsigned long d = 0;
      push_bounded(queue, kQueueMax, std::vector<uint8_t>(rxbuf, rxbuf + r), d);
      n_drop += d;
      ts_drop += d;
    }
    if (ser_fd >= 0) {
      uint8_t sb[512];
      for (;;) {
        const ssize_t r = ::read(ser_fd, sb, sizeof(sb));
        if (r <= 0)
          break;
        for (ssize_t i = 0; i < r; ++i) {
          if (tm_acc.empty())
            tm_acc_us = now_us();
          tm_acc.push_back(sb[i]);
          if (tm_acc.size() >= kTmBatch) {
            push_bounded(tmq, kSmallQueueMax, std::move(tm_acc), tm_drop);
            tm_acc.clear();
          }
        }
      }
      if (!tm_acc.empty() && now_us() - tm_acc_us >= kTmMaxAgeUs) {
        push_bounded(tmq, kSmallQueueMax, std::move(tm_acc), tm_drop);
        tm_acc.clear();
      }
    }
    if (tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(tun_fd, rxbuf, sizeof(rxbuf));
        if (r <= 0)
          break;
        if (static_cast<size_t>(r) <= fhss::kMaxPayload)
          push_bounded(tunq, kSmallQueueMax, std::vector<uint8_t>(rxbuf, rxbuf + r), ip_drop);
      }
    }

    /* 3. payload window: telemetry, then IP, then video, each on both links */
    auto in_window = [&](uint64_t t) {
      const uint64_t ph = t % slot_us;
      return t / slot_us == cur_slot && ph >= static_cast<uint64_t>(opt.guard_us) &&
             ph < pay_end;
    };
    if (in_window(now_us())) {
      bool open = true;
      while (open && !tmq.empty()) {
        if (send_both('M', seq_m++, tmq.front().data(), tmq.front().size()))
          ++tm_dn;
        tmq.pop_front();
        last_tx_us = now_us();
        open = in_window(last_tx_us);
      }
      while (open && !tunq.empty()) {
        if (send_both('T', seq_t++, tunq.front().data(), tunq.front().size()))
          ++ip_dn;
        tunq.pop_front();
        last_tx_us = now_us();
        open = in_window(last_tx_us);
      }
      while (open && !queue.empty()) {
        send_both('H', seq_h++, queue.front().data(), queue.front().size());
        queue.pop_front();
        last_tx_us = now_us();
        open = in_window(last_tx_us);
      }
      if (open && now_us() - last_tx_us >= keepalive_us) {
        /* marker-only keepalive on both links; video seq is not used */
        for (int k = 0; k < L; ++k) {
          fhss::build_frame(frame, prefix[k], 'H', sess, 0, nullptr, 0);
          const uint64_t t = now_us();
          devourer::HopSyncMarker m{sched[k].fingerprint(), epoch,
                                    static_cast<uint32_t>(t % slot_us), t / slot_us};
          const auto w = devourer::HopSyncMarker::encode(m);
          frame.insert(frame.end(), w.begin(), w.end());
          ad[k]->radio->send_packet(frame.data(), frame.size());
        }
        last_tx_us = now_us();
      }
    }

    /* 4. per-packet trace rows from the RX threads */
    if (ptrace) {
      fhss::PktRec rec;
      for (int k = 0; k < L; ++k)
        while (a_ring[k].pop(rec))
          std::fprintf(ptrace, "%lld,%c,%u,%u\n", rec.t_us, rec.stream, rec.seq, rec.mask);
    }

    /* 5. wait for input, at most 1 ms */
    us = now_us();
    pollfd pfd[3];
    nfds_t npfd = 0;
    pfd[npfd++] = {sock, POLLIN, 0};
    if (tun_fd >= 0)
      pfd[npfd++] = {tun_fd, POLLIN, 0};
    if (ser_fd >= 0)
      pfd[npfd++] = {ser_fd, POLLIN, 0};
    if (queue.empty() && tunq.empty() && tmq.empty())
      poll(pfd, npfd, 1);

    if (opt.verbose && us >= next_stat) {
      next_stat = us + 1000000;
      char dt[160], dm[160];
      a_dd_tun.stats(dt, sizeof dt);
      a_dd_tel.stats(dm, sizeof dm);
      fprintf(stderr,
              "air: link0 sent=%lu fail=%lu rx=%lu crc=%lu | link1 sent=%lu fail=%lu "
              "rx=%lu crc=%lu | drop=%lu toobig=%lu hops=%lu sw_max=%lld q=%zu | "
              "down ip=%lu tel=%lu | up ip=%lu tel=%lu (%lu B)%s%s\n",
              ls[0].sent, ls[0].fail, a_rx_frames[0].load(), a_rx_crc[0].load(),
              ls[1].sent, ls[1].fail, a_rx_frames[1].load(), a_rx_crc[1].load(), n_drop,
              n_big, n_hops, sw_max, queue.size(), ip_dn, tm_dn, a_up_ip.load(),
              a_up_tel.load(), a_up_tel_bytes.load(), (rx_dead & 1) ? " RX0-DEAD" : "",
              (rx_dead & 2) ? " RX1-DEAD" : "");
      fprintf(stderr, "air: dedup %s | %s\n", dt, dm);
    }
  }

  trace_close_slot();
  for (auto *f : trace)
    if (f)
      std::fclose(f);
  if (ptrace)
    std::fclose(ptrace);
  shutdown();
  close(sock);
  if (tun_fd >= 0)
    ::close(tun_fd);
  if (ser_fd >= 0)
    ::close(ser_fd);
  return 0;
}

/* ======================================================================== */
/* ground: two adapters, each following its own air adapter                 */
/* ======================================================================== */

/* Delivery state shared by both links' RX threads. */
static int g_out_sock = -1, g_tm_out_sock = -1, g_tun_fd = -1;
static sockaddr_in g_out_addr{}, g_tm_addr{};
static fhss::Dedup g_dd_vid('H'), g_dd_tun('T'), g_dd_tel('M');
static std::atomic<unsigned long> g_vid{0}, g_vid_bytes{0}, g_ip_dn{0}, g_tel_dn{0},
    g_tel_dn_bytes{0};

/* An uplink packet, queued on both links with one seq. */
struct UpPkt {
  char type;
  uint32_t seq;
  std::vector<uint8_t> data;
};

class GroundLink {
public:
  GroundLink(int link, const fhss::Options &opt, std::shared_ptr<Logger> logger)
      : link_(link), opt_(opt), channels_(opt.channels[link]),
        sched_(fhss::make_schedule(opt.seed[link])), logger_(logger), ad_(logger) {
    fp_ = sched_.fingerprint();
    slot_us_ = static_cast<uint64_t>(opt_.slot_ms) * 1000;
    fhss::link_sa(link_, false, air_sa_);
    fhss::link_sa(link_, true, up_sa_);
  }

  bool open(uint8_t bus, const std::string &port) {
    return ad_.open(link_, bus, port, /*pass_ctx=*/true);
  }

  void enqueue(const UpPkt &p) {
    std::lock_guard<std::mutex> g(upq_mu_);
    if (upq_.size() >= 64) {
      upq_.pop_front();
      ++up_drop_;
    }
    upq_.push_back(p);
  }

  void run(uint16_t sess, FILE *trace, fhss::PktRing *ring);
  void print_stats() const {
    fprintf(stderr,
            "ground link%d (%s): %s frames=%lu crc=%lu markers=%lu hops=%lu lost=%lu "
            "| up sent=%lu fail=%lu drop=%lu%s\n",
            link_, fhss::kBandName[link_], tracking_ ? "LOCK" : "scan", rx_frames_.load(),
            rx_crc_.load(), rx_markers_.load(), n_hops_.load(), n_lost_.load(),
            up_sent_.load(), up_fail_.load(), up_drop_.load(), rx_ended_ ? " RX-DEAD" : "");
  }
  void close() {
    if (ad_.radio) {
      ad_.radio->StopRxLoop();
      if (rx_.joinable())
        rx_.join();
      ad_.radio->Stop();
    }
    ad_.session.close();
  }

private:
  void on_packet(const Packet &pkt);

  const int link_;
  const fhss::Options &opt_;
  const std::vector<int> channels_;
  const devourer::HopSchedule sched_;
  std::shared_ptr<Logger> logger_;
  fhss::Adapter ad_;
  std::thread rx_;
  uint8_t air_sa_[6], up_sa_[6];
  fhss::PktRing *ring_ = nullptr;

  uint32_t fp_ = 0;
  uint64_t slot_us_ = 0;
  std::atomic<long long> anchor_us_{0}, last_marker_us_{0};
  std::atomic<uint32_t> epoch_{0};
  std::atomic<int> rx_any_{0};
  std::atomic<bool> rx_ended_{false}, tracking_{false};
  int far_run_ = 0; /* RX thread only */
  std::atomic<unsigned long> rx_frames_{0}, rx_crc_{0}, rx_markers_{0}, n_hops_{0},
      n_lost_{0}, up_sent_{0}, up_fail_{0}, up_drop_{0};
  std::atomic<unsigned long> d_frames_{0}, d_payload_{0}, d_bytes_{0}, d_crc_{0},
      d_markers_{0};
  std::atomic<long> d_rssi_{0}, d_snr_{0};
  std::mutex upq_mu_;
  std::deque<UpPkt> upq_;
};

void GroundLink::on_packet(const Packet &pkt) {
  if (pkt.RxAtrib.pkt_rpt_type != RX_PACKET_TYPE::C2H_PACKET)
    rx_any_.fetch_add(1, std::memory_order_relaxed);
  fhss::Parsed f;
  const int r = fhss::parse_frame(pkt, air_sa_, f);
  if (r == 0)
    return;
  if (r < 0) {
    rx_crc_.fetch_add(1, std::memory_order_relaxed);
    d_crc_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  rx_frames_.fetch_add(1, std::memory_order_relaxed);
  d_frames_.fetch_add(1, std::memory_order_relaxed);
  d_rssi_.fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  d_snr_.fetch_add(pkt.RxAtrib.snr[0], std::memory_order_relaxed);

  /* 1. this link's hop clock (same fit as fpv_ssh_telem) */
  devourer::HopSyncMarker m;
  const size_t tail = fhss::kHdr80211 + fhss::kLinkHdr + f.n;
  if (devourer::HopSyncMarker::decode(f.frame + tail, f.frame_len - tail, m) &&
      m.fingerprint == fp_ && m.phase_us < slot_us_) {
    const long long now = fhss::steady_us();
    const long long observed = now - static_cast<long long>(m.phase_us) -
                               static_cast<long long>(m.slot * slot_us_);
    long long anchor = anchor_us_.load();
    const long long err = anchor ? observed - anchor : 0;
    far_run_ = (err > 2000 || err < -2000) ? far_run_ + 1 : 0;
    if (!anchor || epoch_.load() != m.epoch || far_run_ >= 3) {
      anchor = observed;
      far_run_ = 0;
    } else {
      anchor += std::max(-2000LL, std::min(2000LL, err)) / 4;
    }
    anchor_us_.store(anchor);
    epoch_.store(m.epoch);
    last_marker_us_.store(now);
    rx_markers_.fetch_add(1, std::memory_order_relaxed);
    d_markers_.fetch_add(1, std::memory_order_relaxed);
  }

  /* 2. payload, first copy of the two links wins */
  if (f.n == 0)
    return;
  if (f.type == 'H') {
    if (!g_dd_vid.accept(f.sess, f.seq, link_, ring_))
      return;
    sendto(g_out_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&g_out_addr),
           sizeof(g_out_addr));
    g_vid.fetch_add(1, std::memory_order_relaxed);
    g_vid_bytes.fetch_add(f.n, std::memory_order_relaxed);
    d_payload_.fetch_add(1, std::memory_order_relaxed);
    d_bytes_.fetch_add(f.n, std::memory_order_relaxed);
  } else if (f.type == 'T') {
    if (g_tun_fd >= 0 && g_dd_tun.accept(f.sess, f.seq, link_, ring_) &&
        ::write(g_tun_fd, f.p, f.n) > 0)
      g_ip_dn.fetch_add(1, std::memory_order_relaxed);
  } else if (f.type == 'M') {
    if (g_tm_out_sock >= 0 && g_dd_tel.accept(f.sess, f.seq, link_, ring_) &&
        sendto(g_tm_out_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&g_tm_addr),
               sizeof(g_tm_addr)) > 0) {
      g_tel_dn.fetch_add(1, std::memory_order_relaxed);
      g_tel_dn_bytes.fetch_add(f.n, std::memory_order_relaxed);
    }
  }
}

void GroundLink::run(uint16_t sess, FILE *trace, fhss::PktRing *ring) {
  ring_ = ring;
  const SelectedChannel first{static_cast<uint8_t>(channels_[0]), 0, CHANNEL_WIDTH_20};
  rx_ = std::thread([this, first]() {
    try {
      ad_.radio->Init([this](const Packet &p) { on_packet(p); }, first);
    } catch (const std::exception &e) {
      logger_->error("link {}: RX failed: {}", link_, e.what());
    }
    rx_ended_ = true;
  });
  /* Don't FastRetune while firmware/calibration is still running. */
  for (int w = 0; w < 10000 && !g_devourer_should_stop && !rx_ended_ && rx_any_ == 0;
       w += 50)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (!rx_ended_ && !g_devourer_should_stop)
    fhss::prewarm(ad_.radio, channels_, channels_[0]);

  const std::vector<uint8_t> up_prefix = fhss::make_prefix(fhss::tx_mode(opt_), up_sa_);
  std::vector<uint8_t> up_frame;

  const long long acquire_us = static_cast<long long>(slot_us_) * 2 * channels_.size();
  size_t scan = 0;
  long long next_scan = fhss::steady_us() + acquire_us;
  uint64_t tuned_slot = UINT64_MAX;
  bool tracking = false;
  /* uplink window = the air's quiet window, in the air's slot phase */
  const long long q_start = static_cast<long long>(slot_us_) - opt_.guard_us - opt_.quiet_us;
  const long long q_end = static_cast<long long>(slot_us_) - opt_.guard_us;

  const long long t_start = fhss::steady_us();
  struct {
    long long t_us = -1, slot = -1, retune_us = 0;
    int ch = 0;
    bool lock = false;
  } dw;
  auto retune = [&](int ch, long long slot, bool lock, bool tune = true) {
    const long long t0 = fhss::steady_us();
    const unsigned long fr = d_frames_.exchange(0), pl = d_payload_.exchange(0),
                        by = d_bytes_.exchange(0), crc = d_crc_.exchange(0),
                        mk = d_markers_.exchange(0);
    const long rs = d_rssi_.exchange(0), sn = d_snr_.exchange(0);
    if (trace && dw.t_us >= 0)
      std::fprintf(trace, "%lld,%lld,%d,%s,%lld,%lu,%lu,%lu,%lu,%lu,%.1f,%.1f\n",
                   dw.t_us, dw.slot, dw.ch, dw.lock ? "lock" : "scan", dw.retune_us, fr,
                   pl, by, crc, mk, fr ? double(rs) / fr : 0.0, fr ? double(sn) / fr : 0.0);
    if (tune)
      ad_.radio->FastRetune(static_cast<uint8_t>(ch), true);
    dw.t_us = t0 - t_start;
    dw.slot = slot;
    dw.ch = ch;
    dw.lock = lock;
    dw.retune_us = fhss::steady_us() - t0;
  };

  while (!g_devourer_should_stop && !rx_ended_) {
    const long long now = fhss::steady_us();
    const long long last = last_marker_us_.load();
    if (last && now - last < static_cast<long long>(3 * slot_us_)) {
      if (!tracking) {
        tracking = true;
        logger_->info("link {}: locked (epoch {:08x})", link_, epoch_.load());
      }
      const long long anchor = anchor_us_.load();
      const long long t = now + opt_.lead_us;
      if (anchor > 0 && t >= anchor) {
        const uint64_t slot =
            static_cast<uint64_t>((t - anchor) / static_cast<long long>(slot_us_));
        if (tuned_slot == UINT64_MAX || slot > tuned_slot) {
          retune(sched_.channel(slot, channels_), static_cast<long long>(slot), true);
          tuned_slot = slot;
          ++n_hops_;
        }
      }
    } else {
      if (tracking) {
        tracking = false;
        tuned_slot = UINT64_MAX;
        ++n_lost_;
        logger_->warn("link {}: lost sync, scanning", link_);
        anchor_us_.store(0);
        next_scan = now;
      }
      if (now >= next_scan) {
        scan = (scan + 1) % channels_.size();
        retune(channels_[scan], -1, false);
        next_scan = now + acquire_us;
      }
    }
    tracking_ = tracking;

    /* Uplink, only inside the air's quiet window of the tuned slot. */
    const long long anchor = anchor_us_.load();
    while (tracking && anchor > 0) {
      const long long t = fhss::steady_us() + opt_.lead_us;
      if (t < anchor)
        break;
      const uint64_t slot =
          static_cast<uint64_t>((t - anchor) / static_cast<long long>(slot_us_));
      const long long phase = (t - anchor) % static_cast<long long>(slot_us_);
      if (slot != tuned_slot || phase < q_start || phase >= q_end)
        break;
      UpPkt pk;
      {
        std::lock_guard<std::mutex> g(upq_mu_);
        if (upq_.empty())
          break;
        pk = std::move(upq_.front());
        upq_.pop_front();
      }
      fhss::build_frame(up_frame, up_prefix, pk.type, sess, pk.seq, pk.data.data(),
                        pk.data.size());
      if (ad_.radio->send_packet(up_frame.data(), up_frame.size()))
        ++up_sent_;
      else
        ++up_fail_;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }
  if (trace)
    retune(dw.ch, -1, false, /*tune=*/false);
}

static int run_ground(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/false);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_ssh_telem_multi ground: %s\n", e.what());
    return 2;
  }
  constexpr int L = fhss::kLinks;
  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* outputs: video, telemetry down; input: telemetry up */
  g_out_sock = socket(AF_INET, SOCK_DGRAM, 0);
  g_out_addr.sin_family = AF_INET;
  g_out_addr.sin_port = htons(static_cast<uint16_t>(opt.udp_port));
  g_tm_out_sock = socket(AF_INET, SOCK_DGRAM, 0);
  g_tm_addr.sin_family = AF_INET;
  g_tm_addr.sin_port = htons(static_cast<uint16_t>(opt.telem_out_port));
  if (g_out_sock < 0 || g_tm_out_sock < 0 ||
      inet_pton(AF_INET, opt.udp_host.c_str(), &g_out_addr.sin_addr) != 1 ||
      inet_pton(AF_INET, opt.telem_host.c_str(), &g_tm_addr.sin_addr) != 1) {
    fprintf(stderr, "fpv_ssh_telem_multi ground: bad --udp-out / --telem-out host\n");
    return 2;
  }
  int tm_in_sock = -1;
  if (opt.telem_in_port > 0) {
    tm_in_sock = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in ta{};
    ta.sin_family = AF_INET;
    ta.sin_addr.s_addr = htonl(INADDR_ANY);
    ta.sin_port = htons(static_cast<uint16_t>(opt.telem_in_port));
    if (tm_in_sock < 0 || bind(tm_in_sock, reinterpret_cast<sockaddr *>(&ta), sizeof(ta)) < 0) {
      perror("fpv_ssh_telem_multi ground: bind --telem-in");
      return 1;
    }
  }

  const auto where = fhss::pick_adapters(opt);
  if (where.empty())
    return 1;
  std::vector<std::unique_ptr<GroundLink>> links;
  for (int k = 0; k < L; ++k) {
    links.push_back(std::make_unique<GroundLink>(k, opt, logger));
    if (!links[k]->open(where[k].first, where[k].second)) {
      for (auto &l : links)
        l->close();
      return 1;
    }
  }
  try {
    g_tun_fd = fhss::open_tun(opt);
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    for (auto &l : links)
      l->close();
    return 1;
  }

  FILE *trace[L] = {nullptr, nullptr};
  FILE *ptrace = nullptr;
  static fhss::PktRing ring[L];
  try {
    for (int k = 0; k < L; ++k)
      trace[k] = fhss::open_trace(fhss::trace_name(opt.trace, "link" + std::to_string(k)),
                                  "t_us,slot,channel,state,retune_us,frames,payload,"
                                  "bytes,crc_drop,markers,rssi,snr");
    ptrace = fhss::open_trace(fhss::trace_name(opt.trace, "pkts"), "t_us,stream,seq,mask");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }

  const uint16_t sess = random_session();
  logger->info("fpv_ssh_telem_multi ground: video -> {}:{}, telem -> {}:{}, telem in :{}",
               opt.udp_host, opt.udp_port, opt.telem_host, opt.telem_out_port,
               opt.telem_in_port);
  std::vector<std::thread> threads;
  for (int k = 0; k < L; ++k) {
    GroundLink *l = links[k].get();
    FILE *tf = trace[k];
    fhss::PktRing *rg = ptrace ? &ring[k] : nullptr;
    threads.emplace_back([l, sess, tf, rg]() { l->run(sess, tf, rg); });
  }

  /* Main thread: uplink inputs (each packet queued on both links with one
   * seq), packet trace, stats. */
  uint32_t seq_t = 0, seq_m = 0;
  static uint8_t buf[65536];
  long long next_stat = fhss::steady_us() + 1000000;
  while (!g_devourer_should_stop) {
    pollfd pfd[2];
    nfds_t npfd = 0;
    if (tm_in_sock >= 0)
      pfd[npfd++] = {tm_in_sock, POLLIN, 0};
    if (g_tun_fd >= 0)
      pfd[npfd++] = {g_tun_fd, POLLIN, 0};
    if (npfd)
      poll(pfd, npfd, 1);
    else
      std::this_thread::sleep_for(std::chrono::milliseconds(1));

    if (tm_in_sock >= 0) {
      for (;;) {
        const ssize_t r = recv(tm_in_sock, buf, sizeof(buf), MSG_DONTWAIT);
        if (r < 0)
          break;
        if (r == 0 || static_cast<size_t>(r) > fhss::kMaxPayload)
          continue;
        const UpPkt p{'M', seq_m++, std::vector<uint8_t>(buf, buf + r)};
        for (auto &l : links)
          l->enqueue(p);
      }
    }
    if (g_tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(g_tun_fd, buf, sizeof(buf));
        if (r <= 0)
          break;
        if (static_cast<size_t>(r) > fhss::kMaxPayload)
          continue;
        const UpPkt p{'T', seq_t++, std::vector<uint8_t>(buf, buf + r)};
        for (auto &l : links)
          l->enqueue(p);
      }
    }
    if (ptrace) {
      fhss::PktRec rec;
      for (int k = 0; k < L; ++k)
        while (ring[k].pop(rec))
          std::fprintf(ptrace, "%lld,%c,%u,%u\n", rec.t_us, rec.stream, rec.seq, rec.mask);
    }
    if (opt.verbose && fhss::steady_us() >= next_stat) {
      next_stat += 1000000;
      for (auto &l : links)
        l->print_stats();
      char dv[160], dt[160], dm[160];
      g_dd_vid.stats(dv, sizeof dv);
      g_dd_tun.stats(dt, sizeof dt);
      g_dd_tel.stats(dm, sizeof dm);
      fprintf(stderr,
              "ground: video=%lu (%lu B) ip down=%lu tel down=%lu (%lu B)\n"
              "ground: dedup %s\nground: dedup %s | %s\n",
              g_vid.load(), g_vid_bytes.load(), g_ip_dn.load(), g_tel_dn.load(),
              g_tel_dn_bytes.load(), dv, dt, dm);
    }
  }

  for (auto &t : threads)
    t.join();
  for (auto &l : links)
    l->close();
  for (auto *f : trace)
    if (f)
      std::fclose(f);
  if (ptrace)
    std::fclose(ptrace);
  close(g_out_sock);
  close(g_tm_out_sock);
  if (tm_in_sock >= 0)
    close(tm_in_sock);
  if (g_tun_fd >= 0)
    ::close(g_tun_fd);
  return 0;
}

/* ======================================================================== */
int main(int argc, char **argv) {
  const std::string role = argc >= 2 ? argv[1] : "";
  if (role == "air")
    return run_air(argc - 1, argv + 1);
  if (role == "ground")
    return run_ground(argc - 1, argv + 1);
  fprintf(stderr, "usage: fpv_ssh_telem_multi air|ground [options]   "
                  "(fpv_ssh_telem_multi air --help)\n");
  return 2;
}

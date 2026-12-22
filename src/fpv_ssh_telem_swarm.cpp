/* fpv_ssh_telem_swarm.cpp - several drones (default 3) on ONE ground station
 * that has two adapters, one on 2.4 GHz and one on 5 GHz. Each drone also has
 * two adapters (2.4 + 5 GHz). Video, ssh and telemetry for every drone, every
 * packet sent on both bands.
 *
 *   fpv_ssh_telem_swarm ground [options]          2 adapters
 *   fpv_ssh_telem_swarm air --drone 0 [options]   drone 0, 2 adapters
 *   fpv_ssh_telem_swarm air --drone 1 [options]   ...
 *   fpv_ssh_telem_swarm air --drone 2 [options]
 *
 *   drone k   TUN 10.5.0.(2+k)       ground TUN fpv0 10.5.0.1/24
 *             video udp :5600 in     ground: video of drone k -> udp 5600+k
 *             /dev/ttyS4 115200      ground: telemetry (PPRZLINK) of drone k
 *                                            down -> udp 4242+10k, up <- udp :4243+10k
 *   ground$ ssh radxa@10.5.0.2 / 10.5.0.3 / 10.5.0.4
 *
 * How it works
 *  - The GROUND is the hop master. Its two adapters hop on one clock (link 0
 *    on 2.4 GHz, link 1 on 5 GHz, own hopset and seed each) and send sync
 *    beacons (HopSyncMarker) at the start of every slot on both bands. Every
 *    drone fits its clock to those beacons (both bands feed one fit) and hops
 *    both of its adapters with the ground.
 *  - Every slot is cut into turns, so nobody talks over anybody:
 *
 *      | guard | ground | gap | drone 0 | gap | drone 1 | gap | drone 2 | guard |
 *
 *    guard --guard-us 2500, ground --ground-us 2000 (beacons + ssh/telemetry
 *    up to the drones), gap --gap-us 1000 (covers the drones' clock error),
 *    the rest split evenly between --drones (20 ms, 3 drones: 3.3 ms each).
 *  - Every packet gets a sequence number and goes out on both bands; the
 *    receiver keeps the first copy (1024-packet window per drone and stream).
 *    No FEC.
 *  - --trace FILE writes FILE_link0.csv / FILE_link1.csv (one row per slot)
 *    and FILE_pkts.csv (one row per received packet: drone, stream, seq, and
 *    mask 1 = 2.4 GHz only, 2 = 5 GHz only, 3 = both).
 *
 * All sides must agree on --drones --channels0 --channels1 --seed(0/1)
 * --slot-ms --guard-us --ground-us --gap-us (the defaults do).
 *
 * Frame body: 'F' + type ('H' video, 'T' tunnel, 'M' telemetry, 'B' beacon) +
 * len_le16 + session_le16 + seq_le32 + drone id + payload [+ HopSyncMarker on
 * ground frames]. The drone id is the sender on drone frames and the
 * destination on ground frames. Not compatible on air with the other
 * programs. */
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
static constexpr size_t kLinkHdr = 11; /* 'F' type len16 sess16 seq32 id */
static constexpr int kMaxDrones = 8;
static constexpr size_t kMaxPayload = 3800;
static const char *const kDefaultChannels[kLinks] = {"1,6,11", "149,153,157,161"};
static const char *const kBandName[kLinks] = {"2.4 GHz", "5 GHz"};

/* Link k: drone frames ..d6:3(2k), ground frames ..d6:3(2k+1). Distinct from
 * the other fpv programs, whose frame format differs. */
inline void link_sa(int link, bool ground, uint8_t sa[6]) {
  static constexpr uint8_t base[5] = {0x57, 0x42, 0x75, 0x05, 0xd6};
  std::memcpy(sa, base, 5);
  sa[5] = static_cast<uint8_t>(0x30 + 2 * link + (ground ? 1 : 0));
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
  int drones = 3;             /* drones sharing the link */
  int drone = 0;              /* air: which drone this is */
  long slot_ms = 20;
  std::string rate = "MCS3";
  long guard_us = 2500;       /* nobody transmits this close to a slot edge */
  long ground_us = 2000;      /* ground turn: beacons + uplink */
  long gap_us = 1000;         /* between turns */
  int udp_port = 5600;        /* air: video listen port; ground: first video port */
  std::string udp_host = "127.0.0.1";
  std::string vid, pid;
  bool verbose = false;
  bool stbc = true;
  bool sgi = true;
  std::string trace;
  long lead_us = 1000;        /* air: run the fitted clock this far ahead */
  std::string tun = "fpv0";
  std::string tun_addr;
  int tun_mtu = 1400;
  std::string serial = "/dev/ttyS4"; /* air */
  int baud = 115200;                 /* air */
  bool pprz = true;                  /* air: cut serial telemetry on PPRZ frames */
  std::string telem_host = "127.0.0.1"; /* ground */
  int telem_out_port = 4242;            /* ground: drone k -> port + 10k */
  int telem_in_port = 4243;             /* ground: drone k <- port + 10k, 0 = off */
  bool telem_shared = false;            /* ground: one telemetry port pair for all drones */
};

/* Turn of `who` (-1 = ground, k = drone k) inside a slot: phase [start, end). */
struct Window {
  long start, end;
};
inline long drone_window_us(const Options &o) {
  return (o.slot_ms * 1000 - 2 * o.guard_us - o.ground_us - o.drones * o.gap_us) /
         o.drones;
}
inline Window window(const Options &o, int who) {
  if (who < 0)
    return {o.guard_us, o.guard_us + o.ground_us};
  const long w = drone_window_us(o);
  const long s = o.guard_us + o.ground_us + o.gap_us + who * (w + o.gap_us);
  return {s, s + w};
}

inline void usage(const char *argv0, bool air) {
  fprintf(stderr,
          "usage: fpv_ssh_telem_swarm %s [options]\n"
          "  --drones N        drones sharing the ground station, 1..8 (default 3)\n"
          "%s"
          "  --channels0 LIST  link 0 hopset (default 1,6,11, 2.4 GHz)\n"
          "  --channels1 LIST  link 1 hopset (default 149,153,157,161, 5 GHz)\n"
          "  --seed HEX        shared secret for both links (default: sequential hop)\n"
          "  --seed0/--seed1   per-link secret, overrides --seed\n"
          "  --usb0 BUS:PORT   link 0 adapter, as lsusb -t (default: first found)\n"
          "  --usb1 BUS:PORT   link 1 adapter (default: second found)\n"
          "  --slot-ms N       dwell per channel in ms (default 20)\n"
          "  --guard-us N      no TX within N us of a slot edge (default 2500)\n"
          "  --ground-us N     ground turn per slot (default 2000)\n"
          "  --gap-us N        gap between turns (default 1000)\n"
          "  --vid/--pid 0xNNNN  only adapters with this id (default: 0b05:17d2, 0bda:8812)\n"
          "  -v                per-second stats on stderr\n"
          "  --no-stbc         send without STBC (default: STBC on MCS0-7)\n"
          "  --no-sgi          send with the long guard interval (default: short GI)\n"
          "  --trace FILE      FILE_link0.csv, FILE_link1.csv (per slot), FILE_pkts.csv\n"
          "  --tun NAME        TUN interface for the IP link (default fpv0; off = none)\n"
          "  --tun-addr CIDR   its address (default ground 10.5.0.1/24, drone k 10.5.0.(2+k)/24)\n"
          "  --tun-mtu N       its MTU (default 1400)\n"
          "  --rate SPEC       on-air rate, both links (default MCS3)\n",
          argv0,
          air ? "  --drone K         this drone's number, 0..drones-1 (default 0)\n"
                "  --udp-port N      UDP port to read video from (default 5600)\n"
                "  --serial DEV      telemetry serial port (default /dev/ttyS4; off = none)\n"
                "  --baud N          its speed (default 115200)\n"
                "  --telem-raw       send serial bytes as they come (default: whole\n"
                "                    PPRZLINK frames, STX 0x99, per radio packet)\n"
                "  --lead-us N       run the fitted clock N us early (default 1000)\n"
              : "  --udp-out H:P     video of drone k to H:(P+k) (default 127.0.0.1:5600)\n"
                "  --telem-out H:P   telemetry of drone k to H:(P+10k) (default 127.0.0.1:4242)\n"
                "  --telem-in PORT   uplink telemetry for drone k from udp PORT+10k\n"
                "                    (default 4243; 0 = off)\n"
                "  --telem-shared    one port pair for all drones: every drone's telemetry\n"
                "                    to --telem-out, everything on --telem-in sent to all\n"
                "                    drones (MAVLink: give each FC its own SYSID)\n");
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
    } else if (a == "--drones") {
      o.drones = std::atoi(next().c_str());
    } else if (a == "--drone" && air) {
      o.drone = std::atoi(next().c_str());
    } else if (a == "--slot-ms") {
      o.slot_ms = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--rate") {
      o.rate = next();
    } else if (a == "--guard-us") {
      o.guard_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--ground-us") {
      o.ground_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--gap-us") {
      o.gap_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--udp-port" && air) {
      o.udp_port = std::atoi(next().c_str());
    } else if (a == "--serial" && air) {
      o.serial = next();
    } else if (a == "--telem-raw" && air) {
      o.pprz = false;
    } else if (a == "--baud" && air) {
      o.baud = std::atoi(next().c_str());
    } else if (a == "--lead-us" && air) {
      o.lead_us = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--udp-out" && !air) {
      host_port(o.udp_host, o.udp_port);
    } else if (a == "--telem-out" && !air) {
      host_port(o.telem_host, o.telem_out_port);
    } else if (a == "--telem-in" && !air) {
      o.telem_in_port = std::atoi(next().c_str());
    } else if (a == "--telem-shared" && !air) {
      o.telem_shared = true;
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
  if (o.drones < 1 || o.drones > kMaxDrones)
    throw std::invalid_argument("--drones must be 1..8");
  if (o.drone < 0 || o.drone >= o.drones)
    throw std::invalid_argument("--drone must be 0..drones-1");
  if (o.usb[0] == o.usb[1] && !o.usb[0].empty())
    throw std::invalid_argument("--usb0 and --usb1 name the same adapter");
  if (o.tun_addr.empty())
    o.tun_addr = air ? "10.5.0." + std::to_string(2 + o.drone) + "/24" : "10.5.0.1/24";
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
  if (o.guard_us < 0 || o.gap_us < 0 || o.ground_us < 500)
    throw std::invalid_argument("--guard-us/--gap-us must be >= 0, --ground-us >= 500");
  if (drone_window_us(o) < 1000)
    throw std::invalid_argument(
        "drone turns under 1 ms: raise --slot-ms or lower --drones/--guard-us/"
        "--ground-us/--gap-us");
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
  std::fprintf(stderr, "fpv_ssh_telem_swarm: %s up, %s, mtu %d\n", o.tun.c_str(),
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
  std::fprintf(stderr, "fpv_ssh_telem_swarm: telemetry on %s %d 8N1\n",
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
                        char type, uint16_t sess, uint32_t seq, uint8_t id,
                        const uint8_t *p, size_t n) {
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
                               static_cast<uint8_t>(seq >> 24),
                               id};
  f.insert(f.end(), h, h + kLinkHdr);
  if (n)
    f.insert(f.end(), p, p + n);
}

/* One of our frames, parsed. */
struct Parsed {
  char type = 0;
  uint16_t sess = 0;
  uint32_t seq = 0;
  uint8_t id = 0;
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
  out.id = lh[10];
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
  uint8_t drone;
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
  explicit Dedup(char stream = 'H', uint8_t drone = 0) : stream_(stream), drone_(drone) {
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

  void init(char stream, uint8_t drone) {
    stream_ = stream;
    drone_ = drone;
  }
  unsigned long delivered() const { return first_[0].load() + first_[1].load(); }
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
      ring->push({steady_us(), static_cast<uint32_t>(v >> 2), stream_, mask, drone_});
  }

  static constexpr size_t kN = 1024;
  static constexpr uint64_t kUsed = 1ull << 63;
  char stream_;
  uint8_t drone_;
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
    fprintf(stderr, "fpv_ssh_telem_swarm: found %s %04x:%04x bus %u port %s\n",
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
      fprintf(stderr, "fpv_ssh_telem_swarm: need %d adapters, found %zu "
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

  /* drone: pass_ctx=false (a separate libusb event thread pumps it);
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


/* Packets a side queues for the radio: type, seq, drone id, payload. */
struct OutPkt {
  char type;
  uint32_t seq;
  uint8_t id;
  std::vector<uint8_t> data;
};

/* ======================================================================== */
/* air (drone): two adapters following the ground's clock                   */
/* ======================================================================== */

constexpr int L = fhss::kLinks;

/* Shared with the RX callbacks (plain lambdas on the adapters' RX threads;
 * no locks in there, only atomics). */
static int a_tun_fd = -1, a_ser_fd = -1;
static uint8_t a_drone = 0;
static uint8_t a_ground_sa[L][6];
static uint32_t a_fp[L];
static uint64_t a_slot_us = 0;
static fhss::Dedup a_dd_tun('T'), a_dd_tel('M');
static fhss::PktRing a_ring[L];
static std::atomic<bool> a_tracing{false};
static std::atomic<long long> a_anchor{0}, a_last_marker{0}; /* local time of ground slot 0 */
static std::atomic<uint32_t> a_epoch{0};
static std::atomic<int> a_far_run{0};
static std::atomic<unsigned long> a_rx_frames[L], a_rx_crc[L], a_markers[L];
static std::atomic<unsigned long> a_d_frames[L], a_d_markers[L];
static std::atomic<long> a_d_rssi[L];
static std::atomic<unsigned long> a_up_ip{0}, a_up_tel{0}, a_up_tel_bytes{0};

/* One clock fit fed by both bands (the ground hops both adapters on one
 * clock). Slewed 1/4, max 2 ms per marker; snap after 3 markers in a row
 * more than 2 ms off, or on a new ground epoch. */
static void air_fit(const devourer::HopSyncMarker &m) {
  const long long now = fhss::steady_us();
  const long long observed = now - static_cast<long long>(m.phase_us) -
                             static_cast<long long>(m.slot * a_slot_us);
  long long anchor = a_anchor.load();
  const long long err = anchor ? observed - anchor : 0;
  int far = 0;
  if (err > 2000 || err < -2000)
    far = a_far_run.fetch_add(1) + 1;
  else
    a_far_run.store(0);
  if (!anchor || a_epoch.load() != m.epoch || far >= 3) {
    anchor = observed;
    a_far_run.store(0);
  } else {
    anchor += std::max(-2000LL, std::min(2000LL, err)) / 4;
  }
  a_anchor.store(anchor);
  a_epoch.store(m.epoch);
  a_last_marker.store(now);
}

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
  a_d_frames[link].fetch_add(1, std::memory_order_relaxed);
  a_d_rssi[link].fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  devourer::HopSyncMarker m;
  const size_t tail = fhss::kHdr80211 + fhss::kLinkHdr + f.n;
  if (devourer::HopSyncMarker::decode(f.frame + tail, f.frame_len - tail, m) &&
      m.fingerprint == a_fp[link] && m.phase_us < a_slot_us) {
    air_fit(m);
    a_markers[link].fetch_add(1, std::memory_order_relaxed);
    a_d_markers[link].fetch_add(1, std::memory_order_relaxed);
  }
  if (f.n == 0 || (f.id != a_drone && !(f.id == 0xff && f.type == 'M')))
    return; /* not for us; 0xff = telemetry for every drone (--telem-shared) */
  fhss::PktRing *ring = a_tracing ? &a_ring[link] : nullptr;
  if (f.type == 'T' && a_tun_fd >= 0) {
    if (a_dd_tun.accept(f.sess, f.seq, link, ring) && ::write(a_tun_fd, f.p, f.n) > 0)
      a_up_ip.fetch_add(1, std::memory_order_relaxed);
  } else if (f.type == 'M' && a_ser_fd >= 0) {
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
    fprintf(stderr, "fpv_ssh_telem_swarm air: %s\n", e.what());
    return 2;
  }
  std::vector<devourer::HopSchedule> sched;
  for (int k = 0; k < L; ++k) {
    sched.push_back(fhss::make_schedule(opt.seed[k]));
    a_fp[k] = sched[k].fingerprint();
  }
  a_drone = static_cast<uint8_t>(opt.drone);
  a_slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;
  const long long slot_us = static_cast<long long>(a_slot_us);
  const fhss::Window win = fhss::window(opt, opt.drone);
  a_dd_tun.init('T', a_drone);
  a_dd_tel.init('M', a_drone);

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
          .Channel = static_cast<uint8_t>(opt.channels[k][0]),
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
    uint8_t my_sa[6];
    fhss::link_sa(k, /*ground=*/false, my_sa);
    prefix[k] = fhss::make_prefix(mode, my_sa);
    ad[k]->radio->SetTxMode(mode);
    IRadio *radio = ad[k]->radio;
    rx_threads.emplace_back([radio, k, &rx_dead, logger]() {
      try {
        /* Callback rule (IRadio.h): no device calls and no locks in here. */
        radio->StartRxLoop([k](const Packet &p) { air_on_packet(k, p); });
      } catch (const std::exception &e) {
        logger->error("link {}: RX loop died: {}", k, e.what());
      }
      rx_dead.fetch_or(1 << k);
    });
  }
  for (int k = 0; k < L; ++k)
    fhss::prewarm(ad[k]->radio, opt.channels[k], opt.channels[k][0]);
  static uint8_t rxbuf[65536];
  while (recv(sock, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) >= 0) {
  }

  /* ---- traces ------------------------------------------------------------- */
  FILE *trace[L] = {nullptr, nullptr};
  FILE *ptrace = nullptr;
  try {
    for (int k = 0; k < L; ++k)
      trace[k] = fhss::open_trace(fhss::trace_name(opt.trace, "link" + std::to_string(k)),
                                  "t_us,slot,channel,state,retune_us,sent,bytes,fail,"
                                  "frames,markers,rssi");
    ptrace = fhss::open_trace(fhss::trace_name(opt.trace, "pkts"),
                              "t_us,drone,stream,seq,mask");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }
  const long long t_start = fhss::steady_us();
  struct Dwell {
    long long t_us = -1, slot = -1, retune_us = 0;
    int ch = 0;
    bool lock = false;
    unsigned long sent = 0, bytes = 0, fail = 0;
  } dw[L];
  auto retune = [&](int k, int ch, long long slot, bool lock) {
    const long long t0 = fhss::steady_us();
    const unsigned long fr = a_d_frames[k].exchange(0), mk = a_d_markers[k].exchange(0);
    const long rs = a_d_rssi[k].exchange(0);
    if (trace[k] && dw[k].t_us >= 0)
      std::fprintf(trace[k], "%lld,%lld,%d,%s,%lld,%lu,%lu,%lu,%lu,%lu,%.1f\n", dw[k].t_us,
                   dw[k].slot, dw[k].ch, dw[k].lock ? "lock" : "scan", dw[k].retune_us,
                   dw[k].sent, dw[k].bytes, dw[k].fail, fr, mk, fr ? double(rs) / fr : 0.0);
    if (ch > 0)
      ad[k]->radio->FastRetune(static_cast<uint8_t>(ch), true);
    dw[k] = {};
    dw[k].t_us = t0 - t_start;
    dw[k].slot = slot;
    dw[k].ch = ch;
    dw[k].lock = lock;
    dw[k].retune_us = fhss::steady_us() - t0;
  };

  const uint16_t sess = random_session();
  uint32_t seq_h = 0, seq_t = 0, seq_m = 0;
  std::vector<uint8_t> frame;
  frame.reserve(512 + fhss::kLinkHdr + fhss::kMaxPayload);
  unsigned long l_sent[L] = {0, 0}, l_fail[L] = {0, 0};
  auto send_both = [&](char type, uint32_t seq, const uint8_t *p, size_t n) {
    for (int k = 0; k < L; ++k) {
      fhss::build_frame(frame, prefix[k], type, sess, seq, a_drone, p, n);
      if (ad[k]->radio->send_packet(frame.data(), frame.size())) {
        ++l_sent[k];
        ++dw[k].sent;
        dw[k].bytes += n;
      } else {
        ++l_fail[k];
        ++dw[k].fail;
      }
    }
  };

  logger->info("fpv_ssh_telem_swarm air: drone {}/{}, turn {}..{} us of {} us, "
               "link0 {} ch, link1 {} ch, rate {}{}{}",
               opt.drone, opt.drones, win.start, win.end, slot_us, opt.channels[0].size(),
               opt.channels[1].size(), opt.rate, mode.stbc ? " STBC" : "",
               mode.sgi ? " SGI" : "");

  std::deque<std::vector<uint8_t>> queue, tunq, tmq;
  const size_t kQueueMax = 256, kSmallQueueMax = 64;
  std::vector<uint8_t> tm_acc, tm_raw;
  long long tm_acc_us = 0;
  unsigned long tm_frames = 0, tm_junk = 0;
  unsigned long n_drop = 0, n_big = 0, ip_dn = 0, tm_dn = 0, small_drop = 0, n_lost = 0,
                n_hops = 0;
  auto push_bounded = [](std::deque<std::vector<uint8_t>> &q, size_t max,
                         std::vector<uint8_t> &&v, unsigned long &drop) {
    if (q.size() >= max) {
      q.pop_front();
      ++drop;
    }
    q.push_back(std::move(v));
  };

  /* Acquire: each adapter sits on one of its channels for 2 rounds of its
   * hopset, then moves on (both at once). */
  const long long acquire_us =
      slot_us * 2 * static_cast<long long>(std::max(opt.channels[0].size(),
                                                    opt.channels[1].size()));
  size_t scan[L] = {0, 0};
  long long next_scan = fhss::steady_us() + acquire_us;
  uint64_t tuned_slot = UINT64_MAX;
  bool tracking = false;
  long long next_stat = fhss::steady_us() + 1000000;

  while (!g_devourer_should_stop) {
    const long long now = fhss::steady_us();
    const long long last = a_last_marker.load();

    /* 1. follow the ground's clock, or scan for it */
    if (last && now - last < 3 * slot_us) {
      if (!tracking) {
        tracking = true;
        logger->info("locked to ground (epoch {:08x})", a_epoch.load());
      }
      const long long anchor = a_anchor.load();
      const long long t = now + opt.lead_us;
      if (anchor > 0 && t >= anchor) {
        const uint64_t slot = static_cast<uint64_t>((t - anchor) / slot_us);
        if (tuned_slot == UINT64_MAX || slot > tuned_slot) {
          for (int k = 0; k < L; ++k)
            retune(k, sched[k].channel(slot, opt.channels[k]), static_cast<long long>(slot),
                   true);
          tuned_slot = slot;
          ++n_hops;
        }
      }
    } else {
      if (tracking) {
        tracking = false;
        tuned_slot = UINT64_MAX;
        ++n_lost;
        logger->warn("lost the ground, scanning");
        a_anchor.store(0);
        next_scan = now;
      }
      if (now >= next_scan) {
        for (int k = 0; k < L; ++k) {
          scan[k] = (scan[k] + 1) % opt.channels[k].size();
          retune(k, opt.channels[k][scan[k]], -1, false);
        }
        next_scan = now + acquire_us;
      }
    }

    /* 2. inputs: video UDP, serial telemetry (batched), TUN */
    for (;;) {
      const ssize_t r = recv(sock, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
      if (r < 0)
        break;
      if (static_cast<size_t>(r) > fhss::kMaxPayload) {
        ++n_big;
        continue;
      }
      push_bounded(queue, kQueueMax, std::vector<uint8_t>(rxbuf, rxbuf + r), n_drop);
    }
    if (!tracking && !queue.empty()) { /* stale video is useless once we relock */
      n_drop += queue.size();
      queue.clear();
    }
    if (ser_fd >= 0) {
      /* Serial telemetry. PPRZLINK mode: cut the byte stream into whole PPRZ
       * frames (STX 0x99, LENGTH = whole frame incl. STX..CK_B) and pack whole
       * frames only (up to 255 B or 10 ms) into each radio packet, so every
       * UDP datagram on the ground holds complete frames. That keeps frames
       * from several drones from mixing when they share one port
       * (--telem-shared). Bytes outside a frame are dropped; checksums are
       * left to the PPRZ link agent. Raw mode: bytes as they come. */
      uint8_t sb[512];
      auto flush_acc = [&]() {
        if (!tm_acc.empty()) {
          push_bounded(tmq, kSmallQueueMax, std::move(tm_acc), small_drop);
          tm_acc.clear();
        }
      };
      auto add_to_acc = [&](const uint8_t *p, size_t n) {
        if (tm_acc.size() + n > 255)
          flush_acc();
        if (tm_acc.empty())
          tm_acc_us = fhss::steady_us();
        tm_acc.insert(tm_acc.end(), p, p + n);
        if (tm_acc.size() >= 255)
          flush_acc();
      };
      for (;;) {
        const ssize_t r = ::read(ser_fd, sb, sizeof(sb));
        if (r <= 0)
          break;
        if (!opt.pprz) {
          for (ssize_t i = 0; i < r; ++i)
            add_to_acc(&sb[i], 1);
          continue;
        }
        tm_raw.insert(tm_raw.end(), sb, sb + r);
        size_t i = 0;
        while (i < tm_raw.size()) {
          if (tm_raw[i] != 0x99) { /* resync on STX */
            ++i;
            ++tm_junk;
            continue;
          }
          if (i + 1 >= tm_raw.size())
            break; /* need LENGTH */
          const size_t len = tm_raw[i + 1];
          if (len < 4) { /* not a frame: skip this STX */
            ++i;
            ++tm_junk;
            continue;
          }
          if (i + len > tm_raw.size())
            break; /* frame not complete yet */
          add_to_acc(&tm_raw[i], len);
          ++tm_frames;
          i += len;
        }
        tm_raw.erase(tm_raw.begin(), tm_raw.begin() + static_cast<long>(i));
      }
      if (!tm_acc.empty() && fhss::steady_us() - tm_acc_us >= 10000)
        flush_acc();
    }
    if (tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(tun_fd, rxbuf, sizeof(rxbuf));
        if (r <= 0)
          break;
        if (static_cast<size_t>(r) <= fhss::kMaxPayload)
          push_bounded(tunq, kSmallQueueMax, std::vector<uint8_t>(rxbuf, rxbuf + r),
                       small_drop);
      }
    }

    /* 3. our turn: telemetry, IP, video, each on both bands */
    bool sent_any = false;
    static long long last_tx = 0;
    while (tracking && (!tmq.empty() || !tunq.empty() || !queue.empty())) {
      const long long anchor = a_anchor.load();
      const long long t = fhss::steady_us() + opt.lead_us;
      if (anchor <= 0 || t < anchor)
        break;
      const uint64_t slot = static_cast<uint64_t>((t - anchor) / slot_us);
      const long long phase = (t - anchor) % slot_us;
      if (slot != tuned_slot || phase < win.start || phase >= win.end)
        break;
      if (!tmq.empty()) {
        send_both('M', seq_m++, tmq.front().data(), tmq.front().size());
        tmq.pop_front();
        ++tm_dn;
      } else if (!tunq.empty()) {
        send_both('T', seq_t++, tunq.front().data(), tunq.front().size());
        tunq.pop_front();
        ++ip_dn;
      } else {
        send_both('H', seq_h++, queue.front().data(), queue.front().size());
        queue.pop_front();
      }
      sent_any = true;
      last_tx = fhss::steady_us();
    }
    /* Keepalive: an empty frame every 200 ms when we had nothing to send, so
     * the ground keeps showing this drone as heard (no camera, no
     * telemetry). Only in our own turn. */
    if (tracking && !sent_any && fhss::steady_us() - last_tx >= 200000) {
      const long long anchor = a_anchor.load();
      const long long t = fhss::steady_us() + opt.lead_us;
      if (anchor > 0 && t >= anchor) {
        const long long phase = (t - anchor) % slot_us;
        if (static_cast<uint64_t>((t - anchor) / slot_us) == tuned_slot &&
            phase >= win.start && phase < win.end) {
          send_both('H', 0, nullptr, 0);
          last_tx = fhss::steady_us();
        }
      }
    }

    /* 4. per-packet trace rows */
    if (ptrace) {
      fhss::PktRec rec;
      for (int k = 0; k < L; ++k)
        while (a_ring[k].pop(rec))
          std::fprintf(ptrace, "%lld,%u,%c,%u,%u\n", rec.t_us, rec.drone, rec.stream,
                       rec.seq, rec.mask);
    }

    if (opt.verbose && now >= next_stat) {
      next_stat = now + 1000000;
      char dt[160], dm[160];
      a_dd_tun.stats(dt, sizeof dt);
      a_dd_tel.stats(dm, sizeof dm);
      fprintf(stderr,
              "drone%d: %s hops=%lu lost=%lu | link0 sent=%lu fail=%lu rx=%lu crc=%lu "
              "mk=%lu | link1 sent=%lu fail=%lu rx=%lu crc=%lu mk=%lu | drop=%lu "
              "toobig=%lu q=%zu | down ip=%lu tel=%lu | up ip=%lu tel=%lu (%lu B)%s%s\n",
              opt.drone, tracking ? "LOCK" : "scan", n_hops, n_lost, l_sent[0], l_fail[0],
              a_rx_frames[0].load(), a_rx_crc[0].load(), a_markers[0].load(), l_sent[1],
              l_fail[1], a_rx_frames[1].load(), a_rx_crc[1].load(), a_markers[1].load(),
              n_drop, n_big, queue.size(), ip_dn, tm_dn, a_up_ip.load(), a_up_tel.load(),
              a_up_tel_bytes.load(), (rx_dead & 1) ? " RX0-DEAD" : "",
              (rx_dead & 2) ? " RX1-DEAD" : "");
      fprintf(stderr, "drone%d: serial %s frames=%lu junk=%lu | dedup %s | %s\n", opt.drone,
              opt.pprz ? "pprz" : "raw", tm_frames, tm_junk, dt, dm);
    }

    if (!sent_any)
      std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  for (int k = 0; k < L; ++k) {
    if (trace[k]) {
      retune(k, -1, -1, false); /* flush the last row */
      std::fclose(trace[k]);
    }
  }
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
/* ground: hop master, two adapters on one clock                            */
/* ======================================================================== */

static int g_drones = 0;
static uint8_t g_air_sa[L][6];
static int g_vid_sock = -1, g_tm_sock = -1, g_tun_fd = -1;
static sockaddr_in g_vid_addr[fhss::kMaxDrones], g_tm_addr[fhss::kMaxDrones];
static fhss::Dedup g_dd[fhss::kMaxDrones][3]; /* H, T, M */
static fhss::PktRing g_ring[L];
static std::atomic<bool> g_tracing{false};
static std::atomic<int> g_rx_any[L];
static std::atomic<unsigned long> g_rx_frames[L], g_rx_crc[L];
static std::atomic<unsigned long> g_d_frames[L], g_d_payload[L], g_d_bytes[L], g_d_crc[L];
static std::atomic<long> g_d_rssi[L], g_d_snr[L];
static std::atomic<unsigned long> g_vid[fhss::kMaxDrones], g_vid_bytes[fhss::kMaxDrones],
    g_ip_dn[fhss::kMaxDrones], g_tel_dn[fhss::kMaxDrones];
static std::atomic<long long> g_heard[fhss::kMaxDrones];

static void ground_on_packet(int link, const Packet &pkt) {
  if (pkt.RxAtrib.pkt_rpt_type != RX_PACKET_TYPE::C2H_PACKET)
    g_rx_any[link].fetch_add(1, std::memory_order_relaxed);
  fhss::Parsed f;
  const int r = fhss::parse_frame(pkt, g_air_sa[link], f);
  if (r == 0)
    return;
  if (r < 0) {
    g_rx_crc[link].fetch_add(1, std::memory_order_relaxed);
    g_d_crc[link].fetch_add(1, std::memory_order_relaxed);
    return;
  }
  if (f.id >= g_drones)
    return;
  g_rx_frames[link].fetch_add(1, std::memory_order_relaxed);
  g_d_frames[link].fetch_add(1, std::memory_order_relaxed);
  g_d_rssi[link].fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  g_d_snr[link].fetch_add(pkt.RxAtrib.snr[0], std::memory_order_relaxed);
  g_heard[f.id].store(fhss::steady_us(), std::memory_order_relaxed);
  if (f.n == 0)
    return;
  fhss::PktRing *ring = g_tracing ? &g_ring[link] : nullptr;
  const int d = f.id;
  if (f.type == 'H') {
    if (!g_dd[d][0].accept(f.sess, f.seq, link, ring))
      return;
    sendto(g_vid_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&g_vid_addr[d]),
           sizeof(g_vid_addr[d]));
    g_vid[d].fetch_add(1, std::memory_order_relaxed);
    g_vid_bytes[d].fetch_add(f.n, std::memory_order_relaxed);
    g_d_payload[link].fetch_add(1, std::memory_order_relaxed);
    g_d_bytes[link].fetch_add(f.n, std::memory_order_relaxed);
  } else if (f.type == 'T') {
    if (g_tun_fd >= 0 && g_dd[d][1].accept(f.sess, f.seq, link, ring) &&
        ::write(g_tun_fd, f.p, f.n) > 0)
      g_ip_dn[d].fetch_add(1, std::memory_order_relaxed);
  } else if (f.type == 'M') {
    if (g_dd[d][2].accept(f.sess, f.seq, link, ring) &&
        sendto(g_tm_sock, f.p, f.n, 0, reinterpret_cast<sockaddr *>(&g_tm_addr[d]),
               sizeof(g_tm_addr[d])) > 0)
      g_tel_dn[d].fetch_add(1, std::memory_order_relaxed);
  }
}

static int run_ground(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/false);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_ssh_telem_swarm ground: %s\n", e.what());
    return 2;
  }
  const int D = opt.drones;
  g_drones = D;
  std::vector<devourer::HopSchedule> sched;
  for (int k = 0; k < L; ++k)
    sched.push_back(fhss::make_schedule(opt.seed[k]));
  const uint64_t slot_us = static_cast<uint64_t>(opt.slot_ms) * 1000;
  const fhss::Window gwin = fhss::window(opt, -1);
  static const char kStreams[3] = {'H', 'T', 'M'};
  for (int d = 0; d < D; ++d)
    for (int s = 0; s < 3; ++s)
      g_dd[d][s].init(kStreams[s], static_cast<uint8_t>(d));

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* ---- sockets: video + telemetry out per drone, telemetry in per drone -- */
  g_vid_sock = socket(AF_INET, SOCK_DGRAM, 0);
  g_tm_sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (g_vid_sock < 0 || g_tm_sock < 0) {
    perror("socket");
    return 1;
  }
  for (int d = 0; d < D; ++d) {
    g_vid_addr[d] = {};
    g_vid_addr[d].sin_family = AF_INET;
    g_vid_addr[d].sin_port = htons(static_cast<uint16_t>(opt.udp_port + d));
    g_tm_addr[d] = {};
    g_tm_addr[d].sin_family = AF_INET;
    g_tm_addr[d].sin_port = htons(static_cast<uint16_t>(
        opt.telem_out_port + (opt.telem_shared ? 0 : 10 * d)));
    if (inet_pton(AF_INET, opt.udp_host.c_str(), &g_vid_addr[d].sin_addr) != 1 ||
        inet_pton(AF_INET, opt.telem_host.c_str(), &g_tm_addr[d].sin_addr) != 1) {
      fprintf(stderr, "fpv_ssh_telem_swarm ground: bad --udp-out / --telem-out host\n");
      return 2;
    }
  }
  /* --telem-shared: one uplink socket (index 0), sent to every drone */
  std::vector<int> tm_in(opt.telem_shared ? 1 : D, -1);
  if (opt.telem_in_port > 0) {
    for (size_t d = 0; d < tm_in.size(); ++d) {
      tm_in[d] = socket(AF_INET, SOCK_DGRAM, 0);
      sockaddr_in ta{};
      ta.sin_family = AF_INET;
      ta.sin_addr.s_addr = htonl(INADDR_ANY);
      ta.sin_port = htons(static_cast<uint16_t>(opt.telem_in_port + 10 * d));
      if (tm_in[d] < 0 || bind(tm_in[d], reinterpret_cast<sockaddr *>(&ta), sizeof(ta)) < 0) {
        perror("fpv_ssh_telem_swarm ground: bind --telem-in");
        return 1;
      }
    }
  }
  /* drone k's TUN address = ours + 1 + k */
  uint32_t ground_ip = 0;
  {
    const std::string ip = opt.tun_addr.substr(0, opt.tun_addr.find('/'));
    in_addr a{};
    if (inet_pton(AF_INET, ip.c_str(), &a) != 1) {
      fprintf(stderr, "fpv_ssh_telem_swarm ground: bad --tun-addr %s\n", opt.tun_addr.c_str());
      return 2;
    }
    ground_ip = ntohl(a.s_addr);
  }

  /* ---- two radios ---------------------------------------------------------- */
  const auto where = fhss::pick_adapters(opt);
  if (where.empty())
    return 1;
  std::vector<std::unique_ptr<fhss::Adapter>> ad;
  std::vector<std::thread> rx_threads;
  std::atomic<int> rx_dead{0};
  auto shutdown = [&]() {
    g_devourer_should_stop = true;
    for (auto &a : ad)
      if (a->radio)
        a->radio->StopRxLoop();
    for (auto &t : rx_threads)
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
    if (!ad[k]->open(k, where[k].first, where[k].second, /*pass_ctx=*/true)) {
      shutdown();
      return 1;
    }
  }
  for (int k = 0; k < L; ++k) {
    fhss::link_sa(k, /*ground=*/false, g_air_sa[k]);
    IRadio *radio = ad[k]->radio;
    const SelectedChannel first{static_cast<uint8_t>(opt.channels[k][0]), 0, CHANNEL_WIDTH_20};
    rx_threads.emplace_back([radio, k, first, &rx_dead, logger]() {
      try {
        /* Init brings the chip up, then runs the RX loop until StopRxLoop. */
        radio->Init([k](const Packet &p) { ground_on_packet(k, p); }, first);
      } catch (const std::exception &e) {
        logger->error("link {}: RX failed: {}", k, e.what());
      }
      rx_dead.fetch_or(1 << k);
    });
  }
  /* Don't FastRetune while firmware/calibration is still running: wait for a
   * first frame of any kind on both (or 10 s on a silent band). */
  for (int w = 0; w < 10000 && !g_devourer_should_stop && rx_dead == 0 &&
                  (g_rx_any[0] == 0 || g_rx_any[1] == 0);
       w += 50)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (rx_dead != 0) {
    shutdown();
    return 1;
  }

  devourer::TxMode mode;
  try {
    g_tun_fd = fhss::open_tun(opt);
    mode = fhss::tx_mode(opt);
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    shutdown();
    return 1;
  }
  std::vector<std::vector<uint8_t>> prefix(L);
  for (int k = 0; k < L; ++k) {
    uint8_t my_sa[6];
    fhss::link_sa(k, /*ground=*/true, my_sa);
    prefix[k] = fhss::make_prefix(mode, my_sa);
    fhss::prewarm(ad[k]->radio, opt.channels[k], sched[k].channel(0, opt.channels[k]));
  }

  /* ---- traces ------------------------------------------------------------- */
  FILE *trace[L] = {nullptr, nullptr};
  FILE *ptrace = nullptr;
  try {
    for (int k = 0; k < L; ++k)
      trace[k] = fhss::open_trace(fhss::trace_name(opt.trace, "link" + std::to_string(k)),
                                  "t_us,slot,channel,switch_us,frames,payload,bytes,"
                                  "crc_drop,beacons,up_sent,rssi,snr");
    ptrace = fhss::open_trace(fhss::trace_name(opt.trace, "pkts"),
                              "t_us,drone,stream,seq,mask");
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
  }
  g_tracing = ptrace != nullptr;

  const auto t0 = Clock::now();
  const uint32_t epoch = static_cast<uint32_t>(
      std::chrono::system_clock::now().time_since_epoch().count());
  auto now_us = [&]() -> uint64_t {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
  };
  const uint16_t sess = random_session();
  std::vector<uint32_t> seq_t(D, 0), seq_m(D, 0);
  std::vector<uint8_t> frame;
  frame.reserve(512 + fhss::kLinkHdr + fhss::kMaxPayload);
  unsigned long l_sent[L] = {0, 0}, l_fail[L] = {0, 0};
  struct SlotStat {
    long long sw = 0;
    int ch = 0;
    unsigned long beacons = 0, up = 0;
  } st[L];
  uint64_t cur_slot = UINT64_MAX, slot_t = 0;

  /* One frame on both bands, with each band's sync marker. */
  auto send_both = [&](char type, uint32_t seq, uint8_t id, const uint8_t *p, size_t n) {
    for (int k = 0; k < L; ++k) {
      fhss::build_frame(frame, prefix[k], type, sess, seq, id, p, n);
      const uint64_t us = now_us();
      devourer::HopSyncMarker m{sched[k].fingerprint(), epoch,
                                static_cast<uint32_t>(us % slot_us), us / slot_us};
      const auto w = devourer::HopSyncMarker::encode(m);
      frame.insert(frame.end(), w.begin(), w.end());
      if (ad[k]->radio->send_packet(frame.data(), frame.size())) {
        ++l_sent[k];
        if (type == 'B')
          ++st[k].beacons;
        else
          ++st[k].up;
      } else {
        ++l_fail[k];
      }
    }
  };
  auto trace_close_slot = [&]() {
    for (int k = 0; k < L; ++k) {
      const unsigned long fr = g_d_frames[k].exchange(0), pl = g_d_payload[k].exchange(0),
                          by = g_d_bytes[k].exchange(0), crc = g_d_crc[k].exchange(0);
      const long rs = g_d_rssi[k].exchange(0), sn = g_d_snr[k].exchange(0);
      if (trace[k] && cur_slot != UINT64_MAX)
        std::fprintf(trace[k], "%llu,%llu,%d,%lld,%lu,%lu,%lu,%lu,%lu,%lu,%.1f,%.1f\n",
                     (unsigned long long)slot_t, (unsigned long long)cur_slot, st[k].ch,
                     st[k].sw, fr, pl, by, crc, st[k].beacons, st[k].up,
                     fr ? double(rs) / fr : 0.0, fr ? double(sn) / fr : 0.0);
    }
  };

  logger->info("fpv_ssh_telem_swarm ground: {} drones, slot {} us, ground turn {}..{} us, "
               "drone turns {} us, video -> {}:{}+k, telem -> {}:{}{}, telem in :{}{}",
               D, slot_us, gwin.start, gwin.end, fhss::drone_window_us(opt), opt.udp_host,
               opt.udp_port, opt.telem_host, opt.telem_out_port,
               opt.telem_shared ? " (all drones)" : "+10k", opt.telem_in_port,
               opt.telem_shared ? " (all drones)" : "+10k");

  std::deque<OutPkt> upq;
  const size_t kUpMax = 128;
  unsigned long up_drop = 0, up_noroute = 0;
  static uint8_t buf[65536];
  auto enqueue = [&](OutPkt &&p) {
    if (upq.size() >= kUpMax) {
      upq.pop_front();
      ++up_drop;
    }
    upq.push_back(std::move(p));
  };
  long long next_stat = fhss::steady_us() + 1000000;
  int beacons_this_slot = 0;

  while (!g_devourer_should_stop && rx_dead == 0) {
    uint64_t us = now_us();
    const uint64_t slot = us / slot_us;

    /* 1. hop both adapters at the slot edge */
    if (slot != cur_slot) {
      trace_close_slot();
      for (int k = 0; k < L; ++k) {
        const int ch = sched[k].channel(slot, opt.channels[k]);
        const long long s0 = fhss::steady_us();
        ad[k]->radio->FastRetune(static_cast<uint8_t>(ch), true);
        st[k] = {};
        st[k].sw = fhss::steady_us() - s0;
        st[k].ch = ch;
      }
      cur_slot = slot;
      slot_t = us;
      beacons_this_slot = 0;
    }

    /* 2. uplink inputs: IP routed by destination address, telemetry per drone */
    if (g_tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(g_tun_fd, buf, sizeof(buf));
        if (r <= 0)
          break;
        if (r < 20 || (buf[0] >> 4) != 4 || static_cast<size_t>(r) > fhss::kMaxPayload) {
          ++up_noroute;
          continue;
        }
        const uint32_t dst = (static_cast<uint32_t>(buf[16]) << 24) |
                             (static_cast<uint32_t>(buf[17]) << 16) |
                             (static_cast<uint32_t>(buf[18]) << 8) | buf[19];
        const long long d = static_cast<long long>(dst) - ground_ip - 1;
        if (d < 0 || d >= D) {
          ++up_noroute;
          continue;
        }
        enqueue({'T', seq_t[d]++, static_cast<uint8_t>(d), std::vector<uint8_t>(buf, buf + r)});
      }
    }
    for (size_t d = 0; d < tm_in.size(); ++d) {
      if (tm_in[d] < 0)
        continue;
      for (;;) {
        const ssize_t r = recv(tm_in[d], buf, sizeof(buf), MSG_DONTWAIT);
        if (r < 0)
          break;
        if (r > 0 && static_cast<size_t>(r) <= fhss::kMaxPayload) {
          if (opt.telem_shared) /* one frame, every drone takes it */
            enqueue({'M', seq_m[0]++, 0xff, std::vector<uint8_t>(buf, buf + r)});
          else
            enqueue({'M', seq_m[d]++, static_cast<uint8_t>(d), std::vector<uint8_t>(buf, buf + r)});
        }
      }
    }

    /* 3. ground turn: 2 beacons, then the uplink queue (telemetry first) */
    bool sent_any = false;
    for (;;) {
      us = now_us();
      const long long phase = static_cast<long long>(us % slot_us);
      if (us / slot_us != cur_slot || phase < gwin.start || phase >= gwin.end)
        break;
      if (beacons_this_slot < 2) {
        send_both('B', 0, 0xff, nullptr, 0);
        ++beacons_this_slot;
      } else if (!upq.empty()) {
        auto it = std::find_if(upq.begin(), upq.end(),
                               [](const OutPkt &p) { return p.type == 'M'; });
        if (it == upq.end())
          it = upq.begin();
        send_both(it->type, it->seq, it->id, it->data.data(), it->data.size());
        upq.erase(it);
      } else {
        break;
      }
      sent_any = true;
    }

    /* 4. per-packet trace rows */
    if (ptrace) {
      fhss::PktRec rec;
      for (int k = 0; k < L; ++k)
        while (g_ring[k].pop(rec))
          std::fprintf(ptrace, "%lld,%u,%c,%u,%u\n", rec.t_us, rec.drone, rec.stream,
                       rec.seq, rec.mask);
    }

    const long long now = fhss::steady_us();
    if (opt.verbose && now >= next_stat) {
      next_stat = now + 1000000;
      fprintf(stderr,
              "ground: link0 sent=%lu fail=%lu rx=%lu crc=%lu | link1 sent=%lu fail=%lu "
              "rx=%lu crc=%lu | up q=%zu drop=%lu noroute=%lu\n",
              l_sent[0], l_fail[0], g_rx_frames[0].load(), g_rx_crc[0].load(), l_sent[1],
              l_fail[1], g_rx_frames[1].load(), g_rx_crc[1].load(), upq.size(), up_drop,
              up_noroute);
      for (int d = 0; d < D; ++d) {
        const long long h = g_heard[d].load();
        char dv[160];
        g_dd[d][0].stats(dv, sizeof dv);
        fprintf(stderr,
                "ground: drone%d heard %s | video=%lu (%lu B) ip=%lu tel=%lu | dedup %s\n", d,
                h ? (now - h < 1000000 ? "now" : "LOST") : "never", g_vid[d].load(),
                g_vid_bytes[d].load(), g_ip_dn[d].load(), g_tel_dn[d].load(), dv);
      }
    }
    if (!sent_any)
      std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  trace_close_slot();
  for (auto *f : trace)
    if (f)
      std::fclose(f);
  if (ptrace)
    std::fclose(ptrace);
  shutdown();
  close(g_vid_sock);
  close(g_tm_sock);
  for (int fd : tm_in)
    if (fd >= 0)
      close(fd);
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
  fprintf(stderr, "usage: fpv_ssh_telem_swarm air|ground [options]   "
                  "(fpv_ssh_telem_swarm air --help)\n");
  return 2;
}

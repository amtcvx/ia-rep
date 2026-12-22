/* fpv_ssh_multi.cpp - fpv_ssh for one ground host with TWO adapters and two
 * drones with one adapter each: two independent links, video + ssh on both.
 *
 *   fpv_ssh_multi ground [options]          two adapters, link 0 and link 1
 *   fpv_ssh_multi air --link 0 [options]    drone 0
 *   fpv_ssh_multi air --link 1 [options]    drone 1
 *
 *            ground TUN        drone TUN    hopset (default)   video out (ground)
 *   link 0   fpv0 10.5.0.1     10.5.0.2     36,40,44,48        udp 5600
 *   link 1   fpv1 10.5.1.1     10.5.1.2     149,153,157,161    udp 5601
 *
 *   ground$ ssh radxa@10.5.0.2      ground$ ssh radxa@10.5.1.2
 *
 * Each link is exactly fpv_ssh: the drone is the hop-clock master, the ground
 * adapter of that link fits its clock to the drone's markers and hops with it,
 * and the ground sends IP back from its own adapter in the middle of the slot.
 * The two links share nothing on air: disjoint hopsets (one UNII band each by
 * default) and their own SAs (link k: air ..d6:0(2k), ground ..d6:0(2k+1);
 * link 0 is wire-compatible with fpv_ssh). The ground runs both links in one
 * process, one thread and one libusb context per adapter.
 *
 * Two adapters side by side on one host: a link-1 uplink burst can still
 * desense the link-0 receiver even channels apart. Put the adapters on USB
 * extension cables, a few tens of cm apart.
 *
 * Frame body: 'F' + type ('H' video, 'T' tunnel) + len_le16 + payload
 * [+ HopSyncMarker on air->ground frames]. */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_tun.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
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

static constexpr int kLinks = 2;
/* Link k: air frames ..d6:0(2k), ground frames ..d6:0(2k+1). Link 0 uses
 * fpv_ssh's SAs (devourer demo SA for the air), so its tools still sniff it.
 * Separate SAs per direction so neither side mistakes its own transmissions
 * for the peer's; separate per link so a ground adapter ignores the other
 * link's drone. */
inline void link_sa(int link, bool ground, uint8_t sa[6]) {
  static constexpr uint8_t base[5] = {0x57, 0x42, 0x75, 0x05, 0xd6};
  std::memcpy(sa, base, 5);
  sa[5] = static_cast<uint8_t>(2 * link + (ground ? 1 : 0));
}
/* Default hopsets: one UNII band per link, so the links never share a
 * channel and every hop stays intra-band (fast retune). */
static const char *const kDefaultChannels[kLinks] = {"36,40,44,48",
                                                     "149,153,157,161"};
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
  std::string tun;            /* TUN name ("off" = none); air fpv0, ground fpv -> fpv0/fpv1 */
  std::string tun_addr;       /* air: CIDR, default 10.5.<link>.2/24 */
  int tun_mtu = 1400;
  int link = 0;               /* air: which link (drone) this is, 0/1 */
  /* ground: per-link settings */
  std::string usb[kLinks];    /* "BUS:PORT" (lsusb -t), empty = auto */
  std::vector<int> link_channels[kLinks];
  std::string link_tun_addr[kLinks];
};

inline void usage(const char *argv0, bool air) {
  if (air)
    fprintf(stderr,
            "usage: fpv_ssh_multi %s [options]\n"
            "  --link K          which drone this is: 0 or 1 (default 0)\n"
            "  --channels LIST   hopset (default link 0: 36,40,44,48,\n"
            "                    link 1: 149,153,157,161); must match the ground's\n"
            "  --udp-port N      UDP port to read video from (default 5600)\n"
            "  --tun NAME        TUN interface (default fpv0; off = none)\n"
            "  --tun-addr CIDR   its address (default 10.5.<link>.2/24)\n",
            argv0);
  else
    fprintf(stderr,
            "usage: fpv_ssh_multi %s [options]\n"
            "  --channels0 LIST  link 0 hopset (default 36,40,44,48)\n"
            "  --channels1 LIST  link 1 hopset (default 149,153,157,161)\n"
            "  --usb0 BUS:PORT   link 0 adapter, as lsusb -t (default: first found)\n"
            "  --usb1 BUS:PORT   link 1 adapter (default: second found)\n"
            "  --udp-out H:P     link k video goes to H:(P+k) (default 127.0.0.1:5600)\n"
            "  --lead-us N       retune N us before the fitted slot edge (default 1000)\n"
            "  --tun BASE        TUN name base, link k = BASE<k> (default fpv; off = none)\n"
            "  --tun-addr0 CIDR  default 10.5.0.1/24\n"
            "  --tun-addr1 CIDR  default 10.5.1.1/24\n",
            argv0);
  fprintf(stderr,
          "  --slot-ms N       dwell per channel in ms (default 20)\n"
          "  --seed HEX        shared secret, 1..32 hex digits (default: sequential hop)\n"
          "  --vid 0xNNNN      USB vendor id  (default: auto, 0b05:17d2 ASUS USB-AC56\n"
          "  --pid 0xNNNN      USB product id  or 0bda:8812 RTL8812AU)\n"
          "  -v                per-second stats on stderr\n"
          "  --no-stbc         send without STBC (default: STBC on MCS0-7)\n"
          "  --no-sgi          send with the long guard interval (default: short GI)\n"
          "  --trace FILE      per-slot CSV trace (ground: FILE_ground0.csv, _ground1.csv)\n"
          "  --tun-mtu N       TUN MTU (default 1400)\n"
          "  --rate SPEC       on-air rate (default MCS3; e.g. MCS1, 6M, MCS2/40/SGI)\n"
          "  --guard-us N      no TX within N us of a slot edge (default 2500)\n");
}

inline Options parse_args(int argc, char **argv, bool air) {
  Options o;
  bool channels_set = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    if (a == "--channels" && air) {
      const std::string s = next();
      o.channels = devourer::parse_sweep_spec(s.c_str());
      channels_set = true;
    } else if (a == "--link" && air) {
      o.link = std::atoi(next().c_str());
    } else if ((a == "--channels0" || a == "--channels1") && !air) {
      const int k = a.back() - '0';
      const std::string s = next();
      o.link_channels[k] = devourer::parse_sweep_spec(s.c_str());
      if (o.link_channels[k].empty())
        throw std::invalid_argument("empty " + a);
    } else if ((a == "--usb0" || a == "--usb1") && !air) {
      const std::string s = next();
      if (s.find(':') == std::string::npos)
        throw std::invalid_argument(a + " wants BUS:PORT, e.g. 1:2.1 (lsusb -t)");
      o.usb[a.back() - '0'] = s;
    } else if ((a == "--tun-addr0" || a == "--tun-addr1") && !air) {
      o.link_tun_addr[a.back() - '0'] = next();
    } else if (a == "--slot-ms") {
      o.slot_ms = std::strtol(next().c_str(), nullptr, 0);
    } else if (a == "--seed") {
      o.seed = next();
    } else if (a == "--rate") {
      o.rate = next();
    } else if (a == "--guard-us") {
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
    } else if (a == "--tun") {
      o.tun = next();
    } else if (a == "--tun-addr" && air) {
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
  if (o.link < 0 || o.link >= kLinks)
    throw std::invalid_argument("--link must be 0 or 1");
  for (int k = 0; k < kLinks; ++k) {
    if (o.link_channels[k].empty())
      o.link_channels[k] = devourer::parse_sweep_spec(kDefaultChannels[k]);
    if (o.link_tun_addr[k].empty())
      o.link_tun_addr[k] = "10.5." + std::to_string(k) + ".1/24";
  }
  if (air && !channels_set)
    o.channels = o.link_channels[o.link];
  if (!air)
    o.channels = o.link_channels[0]; /* per link in run_ground */
  if (o.channels.empty())
    throw std::invalid_argument("empty --channels");
  if (o.tun.empty())
    o.tun = air ? "fpv0" : "fpv";
  if (o.tun_addr.empty())
    o.tun_addr = air ? "10.5." + std::to_string(o.link) + ".2/24" : "";
  if (o.tun_mtu < 576 || o.tun_mtu > static_cast<int>(kMaxPayload))
    throw std::invalid_argument("--tun-mtu must be 576..3800");
  if (o.slot_ms < 2)
    throw std::invalid_argument("--slot-ms must be >= 2");
  if (o.lead_us < 0 || o.lead_us * 2 >= o.slot_ms * 1000)
    throw std::invalid_argument("--lead-us must be >= 0 and < half a slot");
  if (o.guard_us < 0 || o.guard_us * 2 >= o.slot_ms * 1000)
    throw std::invalid_argument("--guard-us must be < half a slot");
  return o;
}

/* Create the TUN interface and give it an address. Returns a non-blocking fd,
 * or -1 when --tun off. Throws with a useful message otherwise. */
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
  std::fprintf(stderr, "fpv_ssh_multi: %s up, %s, mtu %d\n", o.tun.c_str(),
               o.tun_addr.c_str(), o.tun_mtu);
  return fd;
}

/* radiotap + 802.11 header for our frames, with the given SA. */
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

/* Parse one of our frames. Returns the link type ('H'/'T') and sets p/n to
 * the payload, or 0 when the frame is not ours / damaged / truncated. */
inline char parse_frame(const Packet &pkt, const uint8_t sa[6],
                        const uint8_t *&p, size_t &n) {
  if (pkt.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return 0;
  const uint8_t *d = pkt.Data.data();
  size_t len = pkt.Data.size();
  if (len < kHdr80211 + kLinkHdr || std::memcmp(d + 10, sa, 6) != 0)
    return 0;
  if (pkt.RxAtrib.crc_err || pkt.RxAtrib.icv_err)
    return 0;
  if (pkt.RxAtrib.fcs_present && len >= 4)
    len -= 4;
  const uint8_t *lh = d + kHdr80211;
  if (lh[0] != 'F')
    return 0;
  n = lh[2] | (static_cast<size_t>(lh[3]) << 8);
  if (kHdr80211 + kLinkHdr + n > len)
    return 0;
  p = lh + kLinkHdr;
  return static_cast<char>(lh[1]);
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
    fprintf(stderr, "fpv_ssh_multi air: %s\n", e.what());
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

  /* IP link: TUN up, and an RX loop beside the TX loop on the same handle
   * (devourer's InitWrite + StartRxLoop pattern) for the ground's frames. */
  int tun_fd = -1;
  try {
    tun_fd = fhss::open_tun(opt);
  } catch (const std::exception &e) {
    logger->error("{}", e.what());
    g_devourer_should_stop = true;
    usb_thread.join();
    return 1;
  }
  static std::atomic<unsigned long> up_rx{0}, up_bytes{0};
  static int s_tun_fd;
  static uint8_t s_up_sa[6];
  s_tun_fd = tun_fd;
  fhss::link_sa(opt.link, /*ground=*/true, s_up_sa);
  std::atomic<bool> rx_ended{false};
  std::thread rx_thread([radio, &rx_ended, logger]() {
    try {
      /* Callback rule (IRadio.h): no device calls and no locks in here. */
      radio->StartRxLoop([](const Packet &pkt) {
        const uint8_t *p = nullptr;
        size_t n = 0;
        if (fhss::parse_frame(pkt, s_up_sa, p, n) == 'T' && n &&
            s_tun_fd >= 0) {
          if (::write(s_tun_fd, p, n) > 0) {
            up_rx.fetch_add(1, std::memory_order_relaxed);
            up_bytes.fetch_add(n, std::memory_order_relaxed);
          }
        }
      });
    } catch (const std::exception &e) {
      logger->error("air RX loop died: {} (video TX continues)", e.what());
    }
    rx_ended = true;
  });
  auto stop_rx = [&]() {
    radio->StopRxLoop();
    if (rx_thread.joinable())
      rx_thread.join();
  };

  devourer::TxMode mode;
  try {
    mode = fhss::tx_mode(opt);
  } catch (const std::exception &e) {
    logger->error("--rate {}: {}", opt.rate, e.what());
    stop_rx();
    g_devourer_should_stop = true;
    usb_thread.join();
    return 2;
  }
  radio->SetTxMode(mode);

  static uint8_t rxbuf_stale[65536];

  /* Frozen frame prefix: radiotap + 802.11 header. Payload and marker are
   * appended per frame. */
  uint8_t air_sa[6];
  fhss::link_sa(opt.link, /*ground=*/false, air_sa);
  const std::vector<uint8_t> prefix = fhss::make_prefix(mode, air_sa);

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
      logger->info("fpv_ssh_multi air: dropped {} stale UDP packets from startup", stale);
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
  auto send_frame = [&](const uint8_t *p, size_t n, char type = 'H') -> bool {
    frame.assign(prefix.begin(), prefix.end());
    frame.push_back('F');
    frame.push_back(static_cast<uint8_t>(type));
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

  logger->info("fpv_ssh_multi air, link {}: {} channels, slot {} ms, {} hop, rate {}, udp :{}",
               opt.link, opt.channels.size(), opt.slot_ms,
               opt.seed.empty() ? "sequential" : "keyed", opt.rate,
               opt.udp_port);

  std::deque<std::vector<uint8_t>> queue;
  const size_t kQueueMax = 256;
  /* IP packets from the TUN, sent ahead of video (small, and ssh is
   * interactive). Bounded: TCP retransmits what we drop. */
  std::deque<std::vector<uint8_t>> tunq;
  const size_t kTunQueueMax = 64;
  unsigned long dn_sent = 0, dn_drop = 0;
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
    stop_rx();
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

    /* 2b. pull IP packets from the TUN (non-blocking) */
    if (tun_fd >= 0) {
      for (;;) {
        const ssize_t r = ::read(tun_fd, rxbuf, sizeof(rxbuf));
        if (r <= 0)
          break;
        if (static_cast<size_t>(r) > fhss::kMaxPayload)
          continue;
        if (tunq.size() >= kTunQueueMax) {
          tunq.pop_front();
          ++dn_drop;
        }
        tunq.emplace_back(rxbuf, rxbuf + r);
      }
    }

    /* 3. air payload outside the guard band around slot edges; the ground
     * retunes on an estimate of our clock, so edges are where frames die */
    const uint64_t phase = us % slot_us;
    const bool in_guard = phase < static_cast<uint64_t>(opt.guard_us) ||
                          phase + opt.guard_us >= slot_us;
    if (!in_guard) {
      while (!tunq.empty()) {
        const auto &p = tunq.front();
        if (send_frame(p.data(), p.size(), 'T'))
          ++dn_sent;
        tunq.pop_front();
        last_tx_us = now_us();
        const uint64_t ph = last_tx_us % slot_us;
        if (last_tx_us / slot_us != cur_slot || ph + opt.guard_us >= slot_us)
          break;
      }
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
    pollfd pfd[2] = {{sock, POLLIN, 0}, {tun_fd, POLLIN, 0}};
    if (queue.empty() && tunq.empty())
      poll(pfd, tun_fd >= 0 ? 2 : 1, timeout_ms);

    if (opt.verbose && us >= next_stat) {
      next_stat = us + 1000000;
      fprintf(stderr,
              "air%d: sent=%lu fail=%lu drop=%lu toobig=%lu hops=%lu "
              "switch_us avg=%lld max=%lld queue=%zu | ip down=%lu drop=%lu "
              "up=%lu (%lu B)%s\n",
              opt.link, n_sent, n_fail, n_drop, n_big, n_hops,
              n_hops ? sw_sum / static_cast<long long>(n_hops) : 0, sw_max,
              queue.size(), dn_sent, dn_drop, up_rx.load(), up_bytes.load(),
              rx_ended ? " RX-DEAD" : "");
    }
  }

  trace_close_slot(queue.size());
  if (trace)
    std::fclose(trace);
  stop_rx();
  g_devourer_should_stop = true;
  usb_thread.join();
  radio->Stop();
  session.close();
  close(sock);
  if (tun_fd >= 0)
    ::close(tun_fd);
  return 0;
}

/* ======================================================================== */
/* ground (two receivers, one per adapter)                                  */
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

/* One USB adapter found on the bus. */
struct FoundAdapter {
  uint16_t vid, pid;
  uint8_t bus;
  std::string port; /* dotted libusb port path, as lsusb -t */
  std::string name;
};

/* Every known RTL8812AU adapter plugged in (or every --vid/--pid match),
 * sorted by bus then port so "adapter 0" is stable across runs. */
static std::vector<FoundAdapter> find_adapters(libusb_context *ctx,
                                               const fhss::Options &o) {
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
      for (const auto &k : fhss::kKnownAdapters)
        if (dd.idVendor == k.vid && dd.idProduct == k.pid)
          name = k.name;
    }
    if (!name)
      continue;
    uint8_t ports[8];
    const int pc = libusb_get_port_numbers(list[i], ports, sizeof(ports));
    std::string path;
    for (int p = 0; p < pc; ++p)
      path += (path.empty() ? "" : ".") + std::to_string(ports[p]);
    out.push_back({dd.idVendor, dd.idProduct, libusb_get_bus_number(list[i]),
                   path, name});
  }
  if (list)
    libusb_free_device_list(list, 1);
  std::sort(out.begin(), out.end(), [](const FoundAdapter &a, const FoundAdapter &b) {
    return a.bus != b.bus ? a.bus < b.bus : a.port < b.port;
  });
  return out;
}

/* Open the adapter at bus `bus`, port path `port` on `ctx`. */
static libusb_device_handle *open_at(libusb_context *ctx, uint8_t bus,
                                     const std::string &port) {
  libusb_device_handle *h = nullptr;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n && !h; ++i) {
    if (libusb_get_bus_number(list[i]) != bus)
      continue;
    uint8_t ports[8];
    const int pc = libusb_get_port_numbers(list[i], ports, sizeof(ports));
    std::string path;
    for (int p = 0; p < pc; ++p)
      path += (path.empty() ? "" : ".") + std::to_string(ports[p]);
    if (path == port && libusb_open(list[i], &h) != 0)
      h = nullptr;
  }
  if (list)
    libusb_free_device_list(list, 1);
  return h;
}

/* One ground receiver: an adapter, a hopset, a TUN and a video port, paired
 * with one drone. It is fpv_ssh's ground with its globals made members, so
 * two of them run side by side in one process. */
class GroundLink {
public:
  GroundLink(int link, fhss::Options opt, std::shared_ptr<Logger> logger)
      : link_(link), opt_(std::move(opt)), sched_(fhss::make_schedule(opt_)),
        logger_(std::move(logger)), session_(logger_) {
    fp_ = sched_.fingerprint();
    slot_us_ = static_cast<uint64_t>(opt_.slot_ms) * 1000;
    fhss::link_sa(link_, false, air_sa_);
    fhss::link_sa(link_, true, up_sa_);
  }

  /* USB open + driver bring-up, on the main thread (sequential per link). */
  bool open(uint8_t bus, const std::string &port) {
    out_sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    out_addr_.sin_family = AF_INET;
    out_addr_.sin_port = htons(static_cast<uint16_t>(opt_.udp_port));
    if (out_sock_ < 0 ||
        inet_pton(AF_INET, opt_.udp_host.c_str(), &out_addr_.sin_addr) != 1) {
      logger_->error("link {}: bad --udp-out host {}", link_, opt_.udp_host);
      return false;
    }
    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) < 0)
      return false;
    session_.adopt_context(ctx);
    libusb_device_handle *handle = open_at(ctx, bus, port);
    if (!handle) {
      logger_->error("link {}: cannot open adapter on bus {} port {}", link_,
                     bus, port);
      return false;
    }
    std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
    if (devourer::claim_interface_reset_reopen(ctx, handle, logger_, true,
                                               usb_lock) != 0) {
      session_.adopt_handle(handle);
      return false;
    }
    session_.adopt_handle(handle);
    session_.adopt_lock(usb_lock);
    auto owned = driver_.CreateRadio(handle, ctx, usb_lock,
                                     devourer_config_from_env());
    if (!owned) {
      logger_->error("no driver for this chip in this libdevourer build");
      return false;
    }
    session_.adopt_device(std::move(owned));
    radio_ = session_.device();
    return true;
  }

  /* Hop loop. Runs on its own thread until Ctrl-C. */
  void run();

  void print_stats() const;
  void close();

private:
  void on_packet(const Packet &pkt);

  const int link_;
  const fhss::Options opt_;
  const devourer::HopSchedule sched_;
  std::shared_ptr<Logger> logger_;
  devourer::DeviceSession session_;
  WiFiDriver driver_{fhss::driver_logger()};
  IRadio *radio_ = nullptr;
  std::thread rx_;
  uint8_t air_sa_[6], up_sa_[6];

  /* state shared between the RX callback thread and the hop loop */
  uint32_t fp_ = 0;
  uint64_t slot_us_ = 0;
  std::atomic<long long> anchor_us_{0}; /* local time of air slot 0 */
  std::atomic<long long> last_marker_us_{0};
  std::atomic<uint32_t> epoch_{0};
  std::atomic<int> rx_any_{0};
  std::atomic<bool> rx_ended_{false};
  std::atomic<bool> tracking_{false};
  int far_run_ = 0; /* RX thread only */
  std::atomic<unsigned long> rx_payload_{0}, rx_bytes_{0}, rx_crc_{0},
      rx_markers_{0};
  std::atomic<unsigned long> d_frames_{0}, d_payload_{0}, d_bytes_{0},
      d_crc_{0}, d_markers_{0};
  std::atomic<long> d_rssi_{0}, d_snr_{0};
  std::atomic<unsigned long> dn_rx_{0}, dn_bytes_{0};
  std::atomic<unsigned long> up_sent_{0}, up_fail_{0}, up_drop_{0}, n_hops_{0},
      n_lost_{0};
  std::atomic<size_t> upq_size_{0};
  int out_sock_ = -1;
  int tun_fd_ = -1;
  sockaddr_in out_addr_{};
};

void GroundLink::on_packet(const Packet &pkt) {
  if (pkt.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return;
  rx_any_.fetch_add(1, std::memory_order_relaxed);
  const uint8_t *d = pkt.Data.data();
  size_t n = pkt.Data.size();
  /* Only this link's drone. The other link is on other channels, but the
   * adapters sit side by side and can still hear each other's drones. */
  if (n < fhss::kHdr80211 + fhss::kLinkHdr || std::memcmp(d + 10, air_sa_, 6) != 0)
    return;
  /* Only the FCS protects the marker and the payload: drop flagged frames. */
  if (pkt.RxAtrib.crc_err || pkt.RxAtrib.icv_err) {
    rx_crc_.fetch_add(1, std::memory_order_relaxed);
    d_crc_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  d_frames_.fetch_add(1, std::memory_order_relaxed);
  d_rssi_.fetch_add(pkt.RxAtrib.rssi[0], std::memory_order_relaxed);
  d_snr_.fetch_add(pkt.RxAtrib.snr[0], std::memory_order_relaxed);
  if (pkt.RxAtrib.fcs_present && n >= 4)
    n -= 4;

  /* 1. hop clock: fit the air's slot-0 instant, slewed (max 2 ms jump,
   * 1/4 gain); snap after 3 markers in a row more than 2 ms off. */
  devourer::HopSyncMarker m;
  if (devourer::HopSyncMarker::decode(d, n, m) && m.fingerprint == fp_ &&
      m.phase_us < slot_us_) {
    const long long now = steady_us();
    const long long observed = now - static_cast<long long>(m.phase_us) -
                               static_cast<long long>(m.slot * slot_us_);
    long long anchor = anchor_us_.load();
    const long long err = anchor ? observed - anchor : 0;
    far_run_ = (err > 2000 || err < -2000) ? far_run_ + 1 : 0;
    if (!anchor || epoch_.load() != m.epoch || far_run_ >= 3) {
      anchor = observed;
      far_run_ = 0;
    } else {
      long long e = err;
      if (e > 2000) e = 2000;
      if (e < -2000) e = -2000;
      anchor += e / 4;
    }
    anchor_us_.store(anchor);
    epoch_.store(m.epoch);
    last_marker_us_.store(now);
    rx_markers_.fetch_add(1, std::memory_order_relaxed);
    d_markers_.fetch_add(1, std::memory_order_relaxed);
  }

  /* 2. payload: video to UDP, tunnel packets to this link's TUN */
  const uint8_t *lh = d + fhss::kHdr80211;
  if (lh[0] != 'F' || (lh[1] != 'H' && lh[1] != 'T'))
    return;
  const size_t len = lh[2] | (static_cast<size_t>(lh[3]) << 8);
  if (len == 0 || fhss::kHdr80211 + fhss::kLinkHdr + len > n)
    return;
  if (lh[1] == 'T') {
    if (tun_fd_ >= 0 && ::write(tun_fd_, lh + fhss::kLinkHdr, len) > 0) {
      dn_rx_.fetch_add(1, std::memory_order_relaxed);
      dn_bytes_.fetch_add(len, std::memory_order_relaxed);
    }
    return;
  }
  sendto(out_sock_, lh + fhss::kLinkHdr, len, 0,
         reinterpret_cast<sockaddr *>(&out_addr_), sizeof(out_addr_));
  rx_payload_.fetch_add(1, std::memory_order_relaxed);
  rx_bytes_.fetch_add(len, std::memory_order_relaxed);
  d_payload_.fetch_add(1, std::memory_order_relaxed);
  d_bytes_.fetch_add(len, std::memory_order_relaxed);
}

void GroundLink::run() {
  /* Init() brings the chip up and then blocks in the RX loop: own thread. */
  const SelectedChannel first{static_cast<uint8_t>(opt_.channels[0]), 0,
                              CHANNEL_WIDTH_20};
  rx_ = std::thread([this, first]() {
    try {
      radio_->Init([this](const Packet &p) { on_packet(p); }, first);
    } catch (const std::exception &e) {
      logger_->error("link {}: RX failed: {}", link_, e.what());
    }
    rx_ended_ = true;
  });

  /* Don't FastRetune while firmware/calibration is still running: wait for
   * the first frame of any kind (or 10 s on a silent band). */
  for (int w = 0; w < 10000 && !g_devourer_should_stop && !rx_ended_ &&
                  rx_any_ == 0;
       w += 50)
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

  if (!rx_ended_ && !g_devourer_should_stop)
    fhss::prewarm(radio_, opt_.channels, opt_.channels[0]);

  /* IP link: TUN up, and the uplink frame prefix (this link's ground SA). */
  devourer::TxMode up_mode;
  try {
    tun_fd_ = fhss::open_tun(opt_);
    up_mode = fhss::tx_mode(opt_);
  } catch (const std::exception &e) {
    logger_->error("link {}: {}", link_, e.what());
    g_devourer_should_stop = true;
  }
  const std::vector<uint8_t> up_prefix = fhss::make_prefix(up_mode, up_sa_);
  std::vector<uint8_t> up_frame;
  std::deque<std::vector<uint8_t>> upq;
  const size_t kUpQueueMax = 64;
  std::vector<uint8_t> tunbuf(65536);

  logger_->info("link {}: {} channels, slot {} ms, {} hop, out {}:{}, tun {} {}",
                link_, opt_.channels.size(), opt_.slot_ms,
                opt_.seed.empty() ? "sequential" : "keyed", opt_.udp_host,
                opt_.udp_port, opt_.tun, opt_.tun_addr);

  /* Acquire: sit on each channel for 2 rounds' worth of slots. */
  const long long acquire_us =
      static_cast<long long>(slot_us_) * 2 * opt_.channels.size();
  size_t scan = 0;
  long long next_scan = steady_us() + acquire_us;
  uint64_t tuned_slot = UINT64_MAX;
  bool tracking = false;

  FILE *trace = nullptr;
  try {
    trace = fhss::open_trace(opt_.trace,
                             "t_us,slot,channel,state,retune_us,frames,payload,"
                             "bytes,crc_drop,markers,rssi,snr");
  } catch (const std::exception &e) {
    logger_->error("{}", e.what());
    g_devourer_should_stop = true;
  }
  const long long t_start = steady_us();
  struct {
    long long t_us = -1, slot = -1, retune_us = 0;
    int ch = 0;
    bool lock = false;
  } dw;
  auto retune = [&](int ch, long long slot, bool lock, bool tune = true) {
    const long long t0 = steady_us();
    const unsigned long fr = d_frames_.exchange(0), pl = d_payload_.exchange(0),
                        by = d_bytes_.exchange(0), crc = d_crc_.exchange(0),
                        mk = d_markers_.exchange(0);
    const long rs = d_rssi_.exchange(0), sn = d_snr_.exchange(0);
    if (trace && dw.t_us >= 0)
      std::fprintf(trace, "%lld,%lld,%d,%s,%lld,%lu,%lu,%lu,%lu,%lu,%.1f,%.1f\n",
                   dw.t_us, dw.slot, dw.ch, dw.lock ? "lock" : "scan",
                   dw.retune_us, fr, pl, by, crc, mk,
                   fr ? double(rs) / fr : 0.0, fr ? double(sn) / fr : 0.0);
    if (tune)
      radio_->FastRetune(static_cast<uint8_t>(ch), true);
    const long long t1 = steady_us();
    dw.t_us = t0 - t_start;
    dw.slot = slot;
    dw.ch = ch;
    dw.lock = lock;
    dw.retune_us = t1 - t0;
  };

  while (!g_devourer_should_stop && !rx_ended_) {
    const long long now = steady_us();
    const long long last = last_marker_us_.load();
    if (last && now - last < static_cast<long long>(3 * slot_us_)) {
      if (!tracking) {
        tracking = true;
        logger_->info("link {}: locked (epoch {:08x})", link_, epoch_.load());
      }
      const long long anchor = anchor_us_.load();
      const long long t = now + opt_.lead_us;
      if (anchor > 0 && t >= anchor) {
        const uint64_t slot = static_cast<uint64_t>(
            (t - anchor) / static_cast<long long>(slot_us_));
        if (tuned_slot == UINT64_MAX || slot > tuned_slot) {
          retune(sched_.channel(slot, opt_.channels),
                 static_cast<long long>(slot), true);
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
        scan = (scan + 1) % opt_.channels.size();
        retune(opt_.channels[scan], -1, false);
        next_scan = now + acquire_us;
      }
    }
    tracking_ = tracking;

    /* Uplink: IP packets from this link's TUN, only while locked, inside the
     * tuned slot and clear of both edges. */
    if (tun_fd_ >= 0) {
      for (;;) {
        const ssize_t r = ::read(tun_fd_, tunbuf.data(), tunbuf.size());
        if (r <= 0)
          break;
        if (static_cast<size_t>(r) > fhss::kMaxPayload)
          continue;
        if (upq.size() >= kUpQueueMax) {
          upq.pop_front();
          ++up_drop_;
        }
        upq.emplace_back(tunbuf.begin(), tunbuf.begin() + r);
      }
      const long long anchor = anchor_us_.load();
      while (tracking && anchor > 0 && !upq.empty()) {
        const long long t = steady_us() + opt_.lead_us;
        if (t < anchor)
          break;
        const uint64_t slot =
            static_cast<uint64_t>((t - anchor) / static_cast<long long>(slot_us_));
        const long long phase = (t - anchor) % static_cast<long long>(slot_us_);
        if (slot != tuned_slot || phase < opt_.guard_us ||
            phase + opt_.guard_us >= static_cast<long long>(slot_us_))
          break;
        const auto &pk = upq.front();
        up_frame.assign(up_prefix.begin(), up_prefix.end());
        up_frame.push_back('F');
        up_frame.push_back('T');
        up_frame.push_back(static_cast<uint8_t>(pk.size() & 0xff));
        up_frame.push_back(static_cast<uint8_t>(pk.size() >> 8));
        up_frame.insert(up_frame.end(), pk.begin(), pk.end());
        if (radio_->send_packet(up_frame.data(), up_frame.size()))
          ++up_sent_;
        else
          ++up_fail_;
        upq.pop_front();
      }
      upq_size_ = upq.size();
    }
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  if (trace) {
    retune(dw.ch, -1, false, /*tune=*/false); /* flush the last dwell's row */
    std::fclose(trace);
  }
}

void GroundLink::print_stats() const {
  fprintf(stderr,
          "ground%d: %s payload=%lu bytes=%lu markers=%lu crc_drop=%lu "
          "hops=%lu lost=%lu | ip up=%lu fail=%lu drop=%lu q=%zu down=%lu (%lu B)%s\n",
          link_, tracking_ ? "LOCK" : "scan", rx_payload_.load(),
          rx_bytes_.load(), rx_markers_.load(), rx_crc_.load(), n_hops_.load(),
          n_lost_.load(), up_sent_.load(), up_fail_.load(), up_drop_.load(),
          upq_size_.load(), dn_rx_.load(), dn_bytes_.load(),
          rx_ended_ ? " RX-DEAD" : "");
}

void GroundLink::close() {
  if (radio_) {
    radio_->StopRxLoop();
    if (rx_.joinable())
      rx_.join();
    radio_->Stop();
  }
  session_.close();
  if (out_sock_ >= 0)
    ::close(out_sock_);
  if (tun_fd_ >= 0)
    ::close(tun_fd_);
}

/* --trace run11 -> run11_ground0.csv / run11_ground1.csv */
static std::string link_trace_name(const std::string &base, int link) {
  if (base.empty())
    return base;
  std::string stem = base;
  if (stem.size() > 4 && stem.compare(stem.size() - 4, 4, ".csv") == 0)
    stem.resize(stem.size() - 4);
  return stem + "_ground" + std::to_string(link) + ".csv";
}

static int run_ground(int argc, char **argv) {
  fhss::Options opt;
  try {
    opt = fhss::parse_args(argc, argv, /*air=*/false);
  } catch (const std::exception &e) {
    fprintf(stderr, "fpv_ssh_multi ground: %s\n", e.what());
    return 2;
  }

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger);
  install_devourer_signal_handlers();

  /* Pick the two adapters: --usb0/--usb1 BUS:PORT, else the first two known
   * adapters by bus/port order (adapter 0 = link 0). */
  std::vector<std::pair<uint8_t, std::string>> where(fhss::kLinks);
  {
    libusb_context *ctx = nullptr;
    if (libusb_init(&ctx) < 0)
      return 1;
    const auto found = find_adapters(ctx, opt);
    libusb_exit(ctx);
    for (const auto &f : found)
      fprintf(stderr, "fpv_ssh_multi: found %s %04x:%04x bus %u port %s\n",
              f.name.c_str(), f.vid, f.pid, f.bus, f.port.c_str());
    size_t next = 0;
    for (int k = 0; k < fhss::kLinks; ++k) {
      if (!opt.usb[k].empty()) {
        const auto c = opt.usb[k].find(':');
        where[k] = {static_cast<uint8_t>(std::atoi(opt.usb[k].c_str())),
                    opt.usb[k].substr(c + 1)};
        continue;
      }
      /* skip adapters claimed explicitly by the other link */
      while (next < found.size()) {
        const auto &f = found[next];
        bool taken = false;
        for (int j = 0; j < fhss::kLinks; ++j)
          if (j != k && !opt.usb[j].empty() &&
              opt.usb[j] == std::to_string(f.bus) + ":" + f.port)
            taken = true;
        if (!taken)
          break;
        ++next;
      }
      if (next >= found.size()) {
        fprintf(stderr,
                "fpv_ssh_multi ground: need %d adapters, found %zu "
                "(see --usb0/--usb1, --vid/--pid)\n",
                fhss::kLinks, found.size());
        return 1;
      }
      where[k] = {found[next].bus, found[next].port};
      ++next;
    }
    if (where[0] == where[1]) {
      fprintf(stderr, "fpv_ssh_multi ground: both links on the same adapter\n");
      return 2;
    }
  }

  /* Per-link options: own hopset, TUN, video port, trace file. */
  std::vector<std::unique_ptr<GroundLink>> links;
  for (int k = 0; k < fhss::kLinks; ++k) {
    fhss::Options lo = opt;
    lo.channels = opt.link_channels[k];
    lo.udp_port = opt.udp_port + k;
    lo.tun = opt.tun == "off" ? "off" : opt.tun + std::to_string(k);
    lo.tun_addr = opt.link_tun_addr[k];
    lo.trace = link_trace_name(opt.trace, k);
    links.push_back(std::make_unique<GroundLink>(k, lo, logger));
    logger->info("link {}: adapter bus {} port {}", k, where[k].first,
                 where[k].second);
    if (!links.back()->open(where[k].first, where[k].second)) {
      for (auto &l : links)
        l->close();
      return 1;
    }
  }

  std::vector<std::thread> threads;
  for (auto &l : links)
    threads.emplace_back([&l]() { l->run(); });

  long long next_stat = steady_us() + 1000000;
  while (!g_devourer_should_stop) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (opt.verbose && steady_us() >= next_stat) {
      next_stat += 1000000;
      for (auto &l : links)
        l->print_stats();
    }
  }
  for (auto &t : threads)
    t.join();
  for (auto &l : links)
    l->close();
  return 0;
}
/* ======================================================================== */
int main(int argc, char **argv) {
  const std::string role = argc >= 2 ? argv[1] : "";
  if (role == "air")
    return run_air(argc - 1, argv + 1);
  if (role == "ground")
    return run_ground(argc - 1, argv + 1);
  fprintf(stderr, "usage: fpv_ssh_multi air|ground [options]   (fpv_ssh_multi air --help)\n");
  return 2;
}

#ifndef __LOAD_GENERATOR_MICA_HH__
#define __LOAD_GENERATOR_MICA_HH__

#include <queue>
#include <cmath>
#include <cstring>

#include "base/statistics.hh"
#include "dev/net/etherint.hh"
#include "params/LoadGeneratorMica.hh"
#include "sim/eventq.hh"
#include "sim/sim_object.hh"

namespace gem5 {

// ============================================================
// CityHash64 (from Google CityHash, must match MICA server)
// ============================================================
namespace cityhash {

struct uint128_t {
  uint64_t first;
  uint64_t second;
};

static inline uint64_t UNALIGNED_LOAD64(const char *p) {
  uint64_t result;
  memcpy(&result, p, sizeof(result));
  return result;
}

static inline uint32_t UNALIGNED_LOAD32(const char *p) {
  uint32_t result;
  memcpy(&result, p, sizeof(result));
  return result;
}

static inline uint64_t Fetch64(const char *p) { return UNALIGNED_LOAD64(p); }
static inline uint32_t Fetch32(const char *p) { return UNALIGNED_LOAD32(p); }

static const uint64_t k0 = 0xc3a5c85c97cb3127ULL;
static const uint64_t k1 = 0xb492b66fbe98f273ULL;
static const uint64_t k2 = 0x9ae16a3b2f90404fULL;
static const uint64_t k3 = 0xc949d7c7509e6557ULL;

static inline uint64_t Hash128to64(const uint128_t x) {
  const uint64_t kMul = 0x9ddfea08eb382d69ULL;
  uint64_t a = (x.first ^ x.second) * kMul;
  a ^= (a >> 47);
  uint64_t b = (x.second ^ a) * kMul;
  b ^= (b >> 47);
  b *= kMul;
  return b;
}

static inline uint64_t Rotate(uint64_t val, int shift) {
  return shift == 0 ? val : ((val >> shift) | (val << (64 - shift)));
}

static inline uint64_t RotateByAtLeast1(uint64_t val, int shift) {
  return (val >> shift) | (val << (64 - shift));
}

static inline uint64_t ShiftMix(uint64_t val) {
  return val ^ (val >> 47);
}

static inline uint64_t HashLen16(uint64_t u, uint64_t v) {
  uint128_t result = {u, v};
  return Hash128to64(result);
}

static inline uint64_t HashLen0to16(const char *s, size_t len) {
  if (len > 8) {
    uint64_t a = Fetch64(s);
    uint64_t b = Fetch64(s + len - 8);
    return HashLen16(a, RotateByAtLeast1(b + len, (int)len)) ^ b;
  }
  if (len >= 4) {
    uint64_t a = Fetch32(s);
    return HashLen16(len + (a << 3), Fetch32(s + len - 4));
  }
  if (len > 0) {
    uint8_t a = (uint8_t)s[0];
    uint8_t b = (uint8_t)s[len >> 1];
    uint8_t c = (uint8_t)s[len - 1];
    uint32_t y = (uint32_t)(a) + ((uint32_t)(b) << 8);
    uint32_t z = (uint32_t)len + ((uint32_t)(c) << 2);
    return ShiftMix(y * k2 ^ z * k3) * k2;
  }
  return k2;
}

static inline uint64_t HashLen17to32(const char *s, size_t len) {
  uint64_t a = Fetch64(s) * k1;
  uint64_t b = Fetch64(s + 8);
  uint64_t c = Fetch64(s + len - 8) * k2;
  uint64_t d = Fetch64(s + len - 16) * k0;
  return HashLen16(Rotate(a - b, 43) + Rotate(c, 30) + d,
                   a + Rotate(b ^ k3, 20) - c + len);
}

// CityHash64 for short keys (up to 64 bytes — sufficient for our 8-byte key_index)
static inline uint64_t CityHash64(const char *s, size_t len) {
  if (len <= 16) {
    return HashLen0to16(s, len);
  } else if (len <= 32) {
    return HashLen17to32(s, len);
  }
  // We only hash 8-byte key_index, so longer paths are not needed.
  // But include for safety:
  return HashLen0to16(s, len);  // fallback
}

} // namespace cityhash


// ============================================================
// Zipf distribution generator (ported from MICA zipf.h)
// ============================================================
struct ZipfState {
  uint64_t n;
  double theta;
  double alpha;
  double thres;
  uint64_t last_n;
  double dbl_n;
  double zetan;
  double eta;
  uint64_t rand_state;
};

static inline double
zipf_pow_approx(double a, double b)
{
  int e = (int)b;
  union { double d; int x[2]; } u = { a };
  u.x[1] = (int)((b - (double)e) * (double)(u.x[1] - 1072632447) + 1072632447.);
  u.x[0] = 0;
  double r = 1.;
  while (e) {
    if (e & 1) r *= a;
    a *= a;
    e >>= 1;
  }
  return r * u.d;
}

static inline uint32_t
mica_rand(uint64_t *state)
{
  *state = (*state * 0x5deece66dUL + 0xbUL) & ((1UL << 48) - 1);
  return (uint32_t)(*state >> (48 - 32));
}

static inline double
mica_rand_d(uint64_t *state)
{
  *state = (*state * 0x5deece66dUL + 0xbUL) & ((1UL << 48) - 1);
  return (double)*state / (double)((1UL << 48) - 1);
}

static inline double
zipf_zeta(uint64_t last_n, double last_sum, uint64_t n, double theta)
{
  if (last_n > n) { last_n = 0; last_sum = 0.; }
  while (last_n < n) {
    last_sum += 1. / zipf_pow_approx((double)last_n + 1., theta);
    last_n++;
  }
  return last_sum;
}

static inline void
zipf_init(ZipfState *state, uint64_t n, double theta, uint64_t rand_seed)
{
  memset(state, 0, sizeof(ZipfState));
  state->n = n;
  state->theta = theta;
  if (theta > 0. && theta < 1.) {
    state->alpha = 1. / (1. - theta);
    state->thres = 1. + zipf_pow_approx(0.5, theta);
  }
  state->last_n = 0;
  state->zetan = 0.;
  state->rand_state = rand_seed & ((1UL << 48) - 1);
}

static inline uint64_t
zipf_next(ZipfState *state)
{
  if (state->last_n != state->n) {
    if (state->theta > 0. && state->theta < 1.) {
      state->zetan = zipf_zeta(state->last_n, state->zetan, state->n, state->theta);
      state->eta = (1. - zipf_pow_approx(2. / (double)state->n, 1. - state->theta)) /
                   (1. - zipf_zeta(0, 0., 2, state->theta) / state->zetan);
    }
    state->last_n = state->n;
    state->dbl_n = (double)state->n;
  }

  if (state->theta == 0.) {
    double u = mica_rand_d(&state->rand_state);
    return (uint64_t)(state->dbl_n * u);
  } else if (state->theta >= 40.) {
    return 0UL;
  } else {
    double u = mica_rand_d(&state->rand_state);
    double uz = u * state->zetan;
    if (uz < 1.) return 0UL;
    else if (uz < state->thres) return 1UL;
    else return (uint64_t)(state->dbl_n * zipf_pow_approx(state->eta * (u - 1.) + 1., state->alpha));
  }
}


// ============================================================
// MICA protocol constants
// ============================================================
#define MICA_ROUNDUP8(x) (((x) + 7UL) & (~7UL))
#define MICA_KV_LENGTH_VEC(key_length, value_length) \
    (((uint32_t)(key_length) << 24) | (uint32_t)(value_length))

enum MicaOperation {
  MICA_NOOP_READ = 0,
  MICA_NOOP_WRITE = 1,
  MICA_ADD = 2,
  MICA_SET = 3,
  MICA_GET = 4,
  MICA_TEST = 5,
  MICA_DELETE = 6,
  MICA_INCREMENT = 7,
};

// Result codes
static const uint8_t MICA_NOT_PROCESSED = 0;


// ============================================================
// LoadGeneratorMica class
// ============================================================
class LoadGenMicaInt;

class LoadGeneratorMica : public SimObject {
  enum class ReplayMode {
    ConstThroughput,
    ReplayAndAdjustThroughput
  };

 private:
  const uint8_t loadgenId;

  // General configs
  LoadGenMicaInt *interface;
  const Tick startTick;
  const Tick stopTick;
  ReplayMode replayMode;
  uint32_t packetRate;
  Tick incrementInterval;
  std::queue<Tick> packetSendTimes;

  // Stats for loss checking
  uint64_t lastRxCount;
  uint64_t lastTxCount;
  uint64_t prevRxCount = 0;
  Tick prevRxTick = 0;

  // Max packets to send (0 = unlimited)
  const uint64_t maxPackets;
  uint64_t totalSentPackets;

  // MICA-specific parameters
  const uint16_t numPartitions;
  const size_t keyLength;
  const size_t valueLength;
  const uint64_t numItems;
  const double getRatio;
  const double zipfTheta;

  // Packet generation state
  ZipfState zipfState;
  uint64_t opTypeRandState;
  uint32_t getThreshold;

  // SOFT_FDIR: partition → thread mapping (fixed after first assignment)
  uint16_t partitionToThread[1024];  // max 1024 partitions
  uint16_t nextThreadForSpread;

  // Network addresses
  uint8_t srcMac[6];
  uint8_t dstMac[6];
  uint8_t srcIP[4];
  uint8_t dstIP[4];

  // Max packet buffer
  static constexpr size_t kMaxPacketSize = 2048;

  // Scheduling events
  EventFunctionWrapper sendPacketEvent;
  EventFunctionWrapper checkLossEvent;

  struct LoadGeneratorMicaStats : public statistics::Group {
    LoadGeneratorMicaStats(statistics::Group *parent);
    statistics::Scalar sentPackets;
    statistics::Scalar recvPackets;
    statistics::Histogram latency;
  } loadGeneratorMicaStats;

  // Callbacks
  void sendPacket();
  void checkLoss();
  Tick frequency();

  // Build a single MICA packet, returns packet size
  uint16_t buildMicaPacket(uint8_t *buf, size_t bufSize);

 public:
  LoadGeneratorMica(const LoadGeneratorMicaParams &p);
  ~LoadGeneratorMica();

  Port &getPort(const std::string &if_name, PortID idx);
  void startup();

  bool processRxPkt(EthPacketPtr pkt);
};

class LoadGenMicaInt : public EtherInt {
 private:
  LoadGeneratorMica *dev;

 public:
  LoadGenMicaInt(const std::string &name, LoadGeneratorMica *d)
      : EtherInt(name), dev(d) {}

  virtual bool recvPacket(EthPacketPtr pkt) { return dev->processRxPkt(pkt); }
  virtual void sendDone() { return; }
};

}  // namespace gem5

#endif  // __LOAD_GENERATOR_MICA_HH__

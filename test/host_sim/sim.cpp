// Host simulator: runs the real firmware setup()/loop() against a scripted sensor scenario.
#include "Arduino.h"
#include "SPI.h"
#include "FatFS.h"
#include "FatFSUSB.h"
#include "SparkFun_BMP581_Arduino_Library.h"
#include "hardware_control.h"
#include "otp_memory.h"
#include "flash_identity.h"
#include <functional>
#include <random>
uint64_t simUs = 0;
SerialPort Serial; RP2040 rp2040; SPIClass SPI; FatFSClass FatFS; FatFSUSBClass FatFSUSB;
std::map<std::string, std::shared_ptr<MemFile>> gFs;
struct Truth { float ax, ay, az, gx, gy, gz, altM; };
std::function<Truth(double)> scenario;
std::mt19937 rng(1);
float noise(float s) { std::normal_distribution<float> d(0, s); return d(rng); }
double pyroHighS = -1; double trueApogeeS = -1, trueApogeeM = -1;
void simAdvanceUs(uint64_t us) { simUs += us; }
static uint8_t pinState[64];
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t p, uint8_t v) { if (p == PIN_PYRO && v && !pinState[p] && pyroHighS < 0) pyroHighS = simUs / 1e6; pinState[p] = v; }
int digitalRead(uint8_t p) { return pinState[p]; }
int analogRead(uint8_t) { return (int)(7.6 / 3.0 / 3.3 * 4095); }
long random(long a, long b) { return a + (long)(rng() % (uint32_t)(b - a)); }
bool readImuFrameAttempt(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Truth t = scenario(simUs / 1e6);
  if (getenv("NOGYRO")) { t.gx = t.gy = t.gz = 0; }
  ax = t.ax + noise(0.005f); ay = t.ay + noise(0.005f); az = t.az + noise(0.005f);
  gx = t.gx + noise(0.2f); gy = t.gy + noise(0.2f); gz = t.gz + noise(0.2f);
  return true;
}
int8_t BMP581::getSensorData(bmp5_sensor_data *d) {
  Truth t = scenario(simUs / 1e6);
  float alt = t.altM + noise(0.08f);
  d->pressure = 101325.0f * powf(1.0f - alt / 44330.0f, 5.255f);
  d->temperature = 20.0f;
  return BMP5_OK;
}
bool configureImu() { boardHealth.spiOk = boardHealth.imuWhoAmIOk = boardHealth.imuConfigOk = true; imuGyroLpfOk = true; return true; }
bool verifyImuStream() { return true; }
bool configureGyroUiLowPass() { return true; }
// OTP / flash identity stubs
static AstroNavOtpStatus otpStatus = {};
void initializeAstroNavOtp() {}
bool readAstroNavOtpData(AstroNav_OTP_Data &) { return false; }
bool astroNavOtpHasValidHeader() { return false; }
bool astroNavOtpGetSerialNumber(uint32_t &s) { s = 1; return true; }
void formatAstroNavDisplaySerial(uint32_t s, char *b, size_t n) { snprintf(b, n, "%lu", (unsigned long)s); }
void formatAstroNavOtpInitialFirmwareVersion(const AstroNav_OTP_Data &, char *b, size_t n) { snprintf(b, n, "1.3.1"); }
bool astroNavOtpWasProgrammedThisBoot() { return false; }
void printAstroNavOtpSummary() {}
const AstroNavOtpStatus &getAstroNavOtpStatus() { return otpStatus; }
static FlashIdentity flashId = {};
void readFlashIdentityAtStartup() {}
const FlashIdentity &getFlashIdentity() { return flashId; }
void printFlashIdentity() {}

void setup(); void loop();
extern FlightState flightState; extern bool apogeeDetected; extern const char *apogeeTrigger; extern const char *pyroBlockedReason;
// Weak: firmware before v1.3.0 has no inertial estimate; the simulator still runs it.
extern float inertialPeakAttitudeMps __attribute__((weak));
extern float inertialPeakPadAxisMps __attribute__((weak));
static float inertialPeak(float *v) { return v ? *v : 0.0f; }
extern uint32_t falseLaunchCount;
const char *stName(FlightState s) { const char *n[] = {"Booting","Calibrating","Idle","UsbMode","Armed","Boost","Coast","Descent","Landed","Fault"}; return n[(int)s]; }

// ---------- scenarios ----------
const float G = 9.81f;
Truth still(float alt = 0) { return {1, 0, 0, 0, 0, 0, alt}; }   // board X up, standing still
std::function<Truth(double)> throwOnBed(double t0) {
  // Picked up from a table, thrown sideways onto a bed 0.5 m lower, lands lying on its side.
  return [t0](double t) -> Truth {
    double u = t - t0;
    if (u < 0) return still(0);
    if (u < 0.5) return {1.0f, 0.3f, 0, 0, 0, 0, (float)(0.6 * u)};          // lifted 0.3 m
    if (u < 0.8) return {1.0f, 3.0f, 0.2f, 0, 0, 0, 0.3f};                   // throw: 3 g sideways
    if (u < 1.2) { double f = u - 0.8; return {0, 0, 0, 0, 0, 225, (float)(0.3 - 0.8 * f - 0.5 * G * f * f)}; } // flight, tumbling
    if (u < 1.25) return {2.0f, 4.0f, 1.0f, 50, 0, 0, -0.5f};                // hits the pillow
    if (u < 1.6) return {0.1f, 1.0f + 0.3f * (float)sin(u * 40), 0, 0, 0, 0, -0.5f}; // bounces
    return {0, 1, 0, 0, 0, 0, -0.5f};                                        // lies on its side
  };
}
// Walking with the rocket: physically consistent. The board frame is rotated by a tilt angle
// about board Z (0 = standing, 90 deg = carried horizontally under the arm), the gyro reports
// that rotation, and the accelerometer reads gravity reaction + the real (zero-mean) vertical
// accelerations of walking and of the height profile.
struct CarryPlan { double t0, dur, tiltDeg, liftM, stairsM; };
std::function<Truth(double)> carryAround(CarryPlan c) {
  return [c](double t) -> Truth {
    double u = t - c.t0;
    auto tiltAt = [&](double x) { if (x < 0 || x > c.dur + 1.5) return 0.0; double r = std::max(0.0, std::min({1.0, x / 1.0, (c.dur + 1.5 - x) / 1.0})); return c.tiltDeg * r * r * (3 - 2 * r); };
    auto ss = [](double r) { r = std::max(0.0, std::min(1.0, r)); return r * r * (3 - 2 * r); };
    auto heightAt = [&](double x) {
      if (x < 0) return 0.0;
      double h = c.liftM * ss(x / 1.0);
      if (x > c.dur * 0.5) h -= c.stairsM * ss((x - c.dur * 0.5) / 4.0);
      if (x > c.dur + 0.5) h -= c.liftM * ss((x - c.dur - 0.5) / 1.0);
      return h;
    };
    double walk = (u > 1 && u < c.dur) ? 1.0 : 0.0;
    double stepZ = 0.04 * sin(u * 2 * M_PI * 1.8) * walk;                  // 4 cm bob per step
    auto posAt = [&](double x) { return heightAt(x) + 0.04 * sin(x * 2 * M_PI * 1.8) * ss(x - 1) * ss(c.dur - x); };
    const double h = 0.002;
    double vertAcc = (posAt(u + h) - 2 * posAt(u) + posAt(u - h)) / (h * h);   // m/s^2
    double tilt = tiltAt(u) * M_PI / 180, tiltRate = (tiltAt(u + h) - tiltAt(u - h)) / (2 * h);
    double up = 1.0 + vertAcc / G;                                         // specific force, world up, g
    // world up expressed in board axes after rotating by tilt about board Z: (cos, sin, 0)
    float ax = (float)(up * cos(tilt)), ay = (float)(-up * sin(tilt));   // body turned +tilt about Z
    // hand shake: small zero-mean lateral jiggle
    ax += (float)(0.05 * sin(u * 23) * walk); ay += (float)(0.05 * cos(u * 19) * walk);
    if (u > c.dur + 1.5 && u < c.dur + 1.6) ax += 1.6f;                     // set down with a thump
    (void)stepZ;
    return {ax, ay, 0, 0, 0, (float)tiltRate, (float)posAt(u)};
  };
}
std::function<Truth(double)> realFlight(double t0, bool ventBlocked, float thrustG = 9, float burnS = 1.0f) {
  // 1D flight: thrust, drag, coast, apogee; after the pyro a parachute (6 m/s), then landing.
  struct S { double lastT = -1, h = 0, v = 0; bool chute = false; double landT = -1; };
  auto s = std::make_shared<S>();
  return [=](double t) -> Truth {
    double u = t - t0;
    if (u < 0) return still(0);
    if (s->lastT < 0) s->lastT = u;
    double specific = 0;   // sensed along X, g
    while (s->lastT < u) {
      double dt = std::min(0.001, u - s->lastT); s->lastT += dt;
      if (s->landT >= 0) break;
      double thrust = (s->lastT < burnS) ? thrustG * G : 0;
      double drag = 0.004 * s->v * fabs(s->v);
      if (!s->chute && pyroHighS >= 0 && s->lastT > 0.5) s->chute = true;
      double a;
      if (s->chute) { double target = -6; a = (target - s->v) * 3.0; specific = (a + G) / G; }
      else { a = thrust - drag - G; specific = (thrust - drag) / G; }
      s->v += a * dt; s->h += s->v * dt;
      if (s->h > trueApogeeM) { trueApogeeM = s->h; trueApogeeS = t0 + s->lastT; }
      if (s->h <= 0 && s->lastT > 0.5) { s->h = 0; s->v = 0; s->landT = s->lastT; }
    }
    if (s->landT >= 0) return {0, 1, 0, 0, 0, 0, ventBlocked ? 0.0f : 0.0f};
    double thrustNow = (u < burnS) ? thrustG * G : 0;
    double dragNow = 0.004 * s->v * fabs(s->v);
    if (s->chute) specific = ((-6 - s->v) * 3.0 + G) / G; else specific = (thrustNow - dragNow) / G;
    return {(float)specific, 0, 0, 0, 0, 0, ventBlocked ? 0.0f : (float)s->h};
  };
}


// Replays a logged flight (AltimeterCloud CSV: time ms, altitude m, accel x/y/z mG, gyro x/y/z deg/s).
// Log time 0 is placed at sim time `at`; before the first row the first row is held (pad).
struct LogRow { double t; float alt, ax, ay, az, gx, gy, gz; };
std::function<Truth(double)> replayCsv(const std::string &path, double at) {
  auto rows = std::make_shared<std::vector<LogRow>>();
  FILE *f = fopen(path.c_str(), "r"); char line[1024]; fgets(line, sizeof line, f);
  while (fgets(line, sizeof line, f)) {
    double v[12] = {0}; int n = 0; char *p = line;
    for (; n < 10 && *p; n++) { v[n] = atof(p); char *c = strchr(p, ','); if (!c) { n++; break; } p = c + 1; }
    if (v[3] == 0 && v[4] == 0 && v[5] == 0) continue;
    rows->push_back({v[0] / 1000.0, (float)v[1], (float)(v[3] / 1000), (float)(v[4] / 1000), (float)(v[5] / 1000), (float)v[7], (float)v[8], (float)v[9]});
  }
  fclose(f);
  float a0 = rows->front().alt;
  double peakT = 0; float peakA = -1e9; for (auto &r : *rows) if (r.alt > peakA) { peakA = r.alt; peakT = r.t; }
  trueApogeeS = at + peakT; trueApogeeM = peakA - a0;
  return [rows, at, a0](double t) -> Truth {
    double lt = t - at;
    auto &R = *rows;
    if (lt <= R.front().t) { auto &r = R.front(); return {r.ax, r.ay, r.az, 0, 0, 0, 0}; }
    if (lt >= R.back().t) { auto &r = R.back(); return {r.ax, r.ay, r.az, 0, 0, 0, r.alt - a0}; }
    size_t lo = 0, hi = R.size() - 1;
    while (hi - lo > 1) { size_t m = (lo + hi) / 2; if (R[m].t <= lt) lo = m; else hi = m; }
    auto &A = R[lo]; auto &B = R[hi]; float k = (float)((lt - A.t) / (B.t - A.t));
    auto L = [k](float x, float y) { return x + (y - x) * k; };
    return {L(A.ax, B.ax), L(A.ay, B.ay), L(A.az, B.az), L(A.gx, B.gx), L(A.gy, B.gy), L(A.gz, B.gz), L(A.alt, B.alt) - a0};
  };
}

// A real log of putting the rocket together (a pressure pop of 6 m), optionally with a kick while
// it is set down and followed by a real launch at `flyAt`.
std::function<Truth(double)> pressurePop(double at, double flyAt, bool thump) {
  const char *dir = getenv("SIM_DATA");
  std::string path = std::string(dir ? dir : "test/host_sim/data") + "/pressure_pop.txt";
  auto rows = std::make_shared<std::vector<LogRow>>();
  FILE *f = fopen(path.c_str(), "r"); char line[256];
  if (!f) { fprintf(stderr, "cannot open %s\n", path.c_str()); exit(2); }
  while (fgets(line, sizeof line, f)) {
    LogRow q;
    if (line[0] != '#' && sscanf(line, "%lf %f %f %f %f %f %f %f", &q.t, &q.alt, &q.ax, &q.ay, &q.az, &q.gx, &q.gy, &q.gz) == 8) rows->push_back(q);
  }
  fclose(f);
  if (rows->empty()) { fprintf(stderr, "no rows in %s\n", path.c_str()); exit(2); }
  auto fly = realFlight(flyAt, false);
  return [=](double t) -> Truth {
    double lt = t - at;
    if (t >= flyAt) return fly(t);
    if (lt < 0 || lt >= rows->back().t) return still(0);
    size_t i = 0;
    while (i + 1 < rows->size() && (*rows)[i + 1].t <= lt) i++;
    const LogRow &r = (*rows)[i];
    float kick = (thump && lt > 9.0 && lt < 9.1) ? 4.0f : 0.0f;
    return {r.ax + kick, r.ay, r.az, r.gx, r.gy, r.gz, r.alt};
  };
}

enum class Expect { Handling, Flight, NoBaroFlight };
struct Case { std::string name; Expect expect; double maxLateS; };

int main(int argc, char **argv) {
  std::string which = argc > 1 ? argv[1] : "throw";
  bool verbose = argc > 2 && std::string(argv[2]) == "-v";
  double endS = 120;
  Case c{which, Expect::Handling, 0};
  if (which == "throw") scenario = throwOnBed(20);
  else if (which == "carry") scenario = carryAround({20, 40, 0, 1.0, 2.5});
  else if (which == "carry_flat") scenario = carryAround({20, 40, 90, 1.0, 2.5});
  else if (which == "carry_tilt") scenario = carryAround({20, 60, 45, 1.2, 3.0});
  else if (which == "hop") scenario = realFlight(20, false, 2.2f, 0.4f);
  else if (which == "flight") { scenario = realFlight(20, false); c = {which, Expect::Flight, 1.0}; }
  else if (which == "vent") { scenario = realFlight(20, true); c = {which, Expect::NoBaroFlight, 0}; }
  else if (which == "relaunch") {
    // After a real landing the board stays in Landed until a power cycle, whatever happens next.
    auto first = realFlight(20, false); auto second = realFlight(100, false);
    scenario = [=](double t) { return t < 100 ? first(t) : second(t); };
    endS = 160; c = {which, Expect::Flight, 1.0};
  }
  else if (which == "pop") scenario = pressurePop(25, 1e9, false);
  else if (which == "pop_thump") scenario = pressurePop(25, 1e9, true);
  else if (which == "pop_flight") { scenario = pressurePop(25, 60, false); c = {which, Expect::Flight, 1.0}; }
  else if (which.rfind("log:", 0) == 0) { scenario = replayCsv(which.substr(4), 25); endS = 100; c = {which, Expect::Flight, 2.5}; }
  else { fprintf(stderr, "unknown scenario %s\n", which.c_str()); return 2; }
  Serial.echo = verbose;
  setup();
  FlightState last = flightState;
  std::string path = stName(flightState);
  while (simUs / 1e6 < endS) {
    loop();
    if (flightState != last) {
      if (verbose) {
        Truth tr = scenario(simUs / 1e6);
        printf("[sim] t=%7.2f %s -> %s  (true alt %.1f m, apogee=%s trigger=%s, inertial peak %.1f/%.1f m/s)\n", simUs / 1e6, stName(last), stName(flightState), tr.altM, apogeeDetected ? "yes" : "no", apogeeTrigger, inertialPeak(&inertialPeakAttitudeMps), inertialPeak(&inertialPeakPadAxisMps));
      }
      path += std::string(">") + stName(flightState);
      last = flightState;
    }
  }
  int logs = 0; for (auto &kv : gFs) if (kv.first.rfind("/logs/Flight_", 0) == 0) logs++;
  bool fired = pyroHighS >= 0;
  double rel = (fired && trueApogeeS >= 0) ? pyroHighS - trueApogeeS : NAN;
  std::string why;
  switch (c.expect) {
    case Expect::Handling:
      if (fired) why += "pyro fired; ";
      if (flightState != FlightState::Idle) why += std::string("ended in ") + stName(flightState) + " (want Idle); ";
      if (logs) why += "log saved; ";
      break;
    case Expect::Flight:
      if (!fired) why += std::string("pyro did not fire (") + pyroBlockedReason + "); ";
      else if (rel < 0) why += "pyro BEFORE apogee; ";
      else if (rel > c.maxLateS) why += "pyro too late; ";
      if (flightState != FlightState::Landed) why += std::string("ended in ") + stName(flightState) + "; ";
      if (path.find("Landed>") != std::string::npos) why += "left Landed without a power cycle; ";
      if (logs != 1) why += "log not saved; ";
      break;
    case Expect::NoBaroFlight:
      if (fired) why += "pyro fired without a barometer climb; ";
      if (flightState != FlightState::Landed) why += std::string("ended in ") + stName(flightState) + "; ";
      if (logs != 1) why += "log not saved; ";
      break;
  }
  char timing[64] = "-";
  if (!std::isnan(rel)) snprintf(timing, sizeof timing, "%+.2f s", rel);
  printf("RESULT %-4s %-22s states=%s pyro_vs_apogee=%s trigger=%s logs=%d%s%s\n", why.empty() ? "PASS" : "FAIL",
         which.c_str(), path.c_str(), timing, apogeeTrigger, logs, why.empty() ? "" : "  -> ", why.c_str());
  return why.empty() ? 0 : 1;
}

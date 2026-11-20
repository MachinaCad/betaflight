/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <errno.h>
#include <time.h>

#include "common/maths.h"

#include "build/debug.h"

#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/dma.h"
#include "drivers/motor_impl.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/usb_io.h"
#include "drivers/pwm_output.h"
#include "drivers/servo_impl.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/light_led.h"

#include "drivers/timer.h"
#include "timer_def.h"

#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/compass/compass_virtual.h"
#include "flight/imu.h"
#include "flight/position.h"

#include "config/feature.h"
#include "config/config.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/config_eeprom_impl.h"

#include "scheduler/scheduler.h"

#include "pg/rx.h"
#include "pg/motor.h"

#include "rx/rx.h"
#include "rx/spektrum.h"

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "sensors/sensors.h"
#include "pg/flight_plan.h"

#include "io/gps.h"
#include "io/gps_virtual.h"

#include "dyad.h"
#include "udplink.h"
#include "sitl_gyro.h"

// Machina lockstep fork. With --lockstep the simulator owns the clock: each state packet
// sets virtual time, the main loop runs a fixed number of scheduler passes, replies with
// the motor outputs and blocks for the next packet. Per-motor eRPM in the state packet is
// injected as bidirectional DShot telemetry, so the RPM filter runs.
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/adc.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/rpm_filter.h"
#include "sensors/adcinternal.h"
#include "sensors/battery.h"
#include "sensors/current.h"
#include "sensors/voltage.h"
#include "sensors/gyro.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include "common/utils.h"
#include "flight/pid.h"
#include "msp/msp.h"
#include "sensors/acceleration.h"

typedef struct {
    fdm_packet fdm;
    double erpm[4];
    uint16_t rc[SIMULATOR_MAX_RC_CHANNELS];
    uint32_t flags;  // bit 0: rc[] holds a fresh RC frame
    uint32_t spare;
} lockstepStatePacket_t;

typedef struct {
    double timestamp;  // echo of the state packet this reply answers
    float motor[4];    // normalised DShot throttle, 0..1
    float motorHz[4];  // filtered motor frequency the RPM filter uses
    float notchHz[4];  // first-harmonic notch centre per motor
    float gyro[3];     // gyro.gyroADC, deg/s
    float gyroFiltered[3];
    uint32_t armingDisableFlags;
    uint32_t armed;
} lockstepReplyPacket_t;

// Version 1 of the lockstep packets (Machina fork). Version 0 above, the spike's 216-byte packet,
// stays accepted and answered as before. A version 1 datagram starts with LOCKSTEP_MAGIC, its
// version and its size; the fork answers each packet with a reply of the same version.
#define LOCKSTEP_MAGIC          0x3146424dU  // "MBF1" in little-endian byte order
#define LOCKSTEP_VERSION_1      1
#define LOCKSTEP_MOTORS         8
#define LOCKSTEP_FLAG_RC_FRESH  (1U << 0)    // rc[] holds a new RC frame
#define LOCKSTEP_FLAG_BATTERY   (1U << 1)    // batteryVoltage and batteryCurrent hold the pack's state
#define LOCKSTEP_FLAG_RC_LOST   (1U << 2)    // the receiver has lost the link: no frame reaches the firmware

// Reply status bits. The three error bits latch for the rest of the run; the bridge treats any
// of them as a failed attempt (D3: a gap or a repeat is an error).
#define LOCKSTEP_STATUS_ARMED           (1U << 0)
#define LOCKSTEP_STATUS_FAILSAFE        (1U << 1)  // failsafeIsActive()
#define LOCKSTEP_STATUS_RX_RECEIVING    (1U << 2)  // isRxReceivingSignal()
#define LOCKSTEP_STATUS_SEQUENCE_ERROR  (1U << 3)  // seq is not the previous one's + 1, or the first is not 0
#define LOCKSTEP_STATUS_TIME_ERROR      (1U << 4)  // off its tick: t_ns != t0 + floor(seq * 1e9 / gyro rate)
#define LOCKSTEP_STATUS_VERSION_ERROR   (1U << 5)  // another version than the run's first, or no state packet
#define LOCKSTEP_STATUS_IMU_CLAMPED     (1U << 6)  // this packet: a rate or force beyond the virtual sensors' range
#define LOCKSTEP_STATUS_BATTERY_CLAMPED (1U << 7)  // this packet: a voltage or current beyond the virtual ADC's range

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint64_t seq;           // 0 for the first packet of a run, then + 1 per packet
    int64_t tNs;            // the sample's tick in integer ns; fdm.timestamp is not read
    fdm_packet fdm;
    double electricalSpeed[LOCKSTEP_MOTORS];  // rad/s: each ESC's electrical angular speed, from its model
    double batteryVoltage;  // V at the flight controller's battery input, with LOCKSTEP_FLAG_BATTERY
    double batteryCurrent;  // A drawn from the pack, positive when discharging, with LOCKSTEP_FLAG_BATTERY
    uint16_t rc[SIMULATOR_MAX_RC_CHANNELS];
    uint32_t flags;         // LOCKSTEP_FLAG_*
    uint32_t telemetryValid;  // bit i: ESC i answered this frame; otherwise the decoder counts an invalid frame
} lockstepStateV1_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint64_t seq;           // echo of the state packet this reply answers
    int64_t tNs;            // echo
    float motor[LOCKSTEP_MOTORS];    // normalised DShot throttle, 0..1
    float motorHz[LOCKSTEP_MOTORS];  // filtered motor frequency the RPM filter uses
    float notchHz[LOCKSTEP_MOTORS];  // first-harmonic notch centre per motor
    float gyro[3];          // gyro.gyroADC, deg/s
    float gyroFiltered[3];
    uint32_t armingDisableFlags;
    uint32_t status;        // LOCKSTEP_STATUS_*
    uint32_t packetErrors;  // packets with a sequence, time or version error so far
    uint32_t motorCount;
    // The battery and status extension: what the firmware makes of the pack, and its own state.
    float attitude[3];      // degrees: Betaflight's attitude estimate, attitude.values / 10 (roll, pitch, yaw)
    uint32_t flightModeFlags;  // Betaflight's flightModeFlags (fc/runtime_config.h: ANGLE_MODE, HORIZON_MODE, ...)
    uint16_t batteryVoltage;   // 0.01 V: getBatteryVoltage(), the filtered value MSP reports
    uint16_t batteryVoltageLatest;  // 0.01 V: getBatteryVoltageLatest(), unfiltered
    int32_t amperage;       // 0.01 A: getAmperage(), the filtered value MSP reports
    int32_t amperageLatest;  // 0.01 A: getAmperageLatest()
    int32_t mAhDrawn;       // getMAhDrawn()
    uint8_t failsafePhase;  // failsafePhase_e (flight/failsafe.h)
    uint8_t batteryState;   // batteryState_e (sensors/battery.h)
    uint8_t batteryCellCount;
    uint8_t reserved0;
    uint32_t reserved1;
} lockstepReplyV1_t;

STATIC_ASSERT(sizeof(lockstepStatePacket_t) == 216, lockstep_v0_state_is_216_bytes);
STATIC_ASSERT(sizeof(lockstepStateV1_t) == 288, lockstep_v1_state_is_288_bytes);
STATIC_ASSERT(sizeof(lockstepReplyV1_t) == 200, lockstep_v1_reply_is_200_bytes);

// The bridge's extension (w1-s7-betaflight-bridge: Machina's plugins/core_autopilot/betaflight,
// patches/0002-machina-extension.patch), accepted beside version 1 so that the merged bridge runs
// on this fork unchanged: a version 0 packet followed by an "MBXT" block of version 1, told apart
// by size (216 + 92 bytes in, 88 + 284 out). In: a sequence number the reply echoes (not checked:
// the bridge's guard checks it), the pack's voltage and current, C2's attitude quaternion, an MSP
// request. Out: the firmware's arming, mode, failsafe and battery state, its attitude estimate,
// accelerometer, setpoints, PID sums, the mixer's input and the MSP response. With it the battery
// meters take the pack's voltage and current as their samples, unfiltered, from the packet that
// changes them on (the bridge's form); version 1 reads them through the virtual ADC instead.
#define MACHINA_EXT_VERSION 1
#define MACHINA_EXT_BATTERY 1      // batteryV and batteryA are the pack's
#define MACHINA_EXT_C2_ATTITUDE 2  // the quaternion is C2's FLU->ENU, not the Gazebo plugin's
#define MACHINA_EXT_MSP 4          // run mspCmd through the firmware's MSP handler

typedef struct {
    char magic[4];  // "MBXT"
    uint16_t version;
    uint16_t size;
    uint32_t seq;
    uint32_t flags;
    float batteryV;
    float batteryA;
    uint16_t mspCmd;
    uint16_t mspLen;
    uint8_t mspPayload[64];
} machinaStateExt_t;

typedef struct {
    char magic[4];
    uint16_t version;
    uint16_t size;
    uint32_t seq;  // echo of the state block's
    uint32_t armingFlags;
    uint32_t flightModeFlags;
    uint32_t failsafePhase;
    uint32_t rxFlags;  // bit 0 receiving, bit 1 failsafe active
    uint32_t batteryState;
    uint32_t cellCount;
    uint32_t vbatCv;
    uint32_t vbatLatestCv;
    int32_t amperageCa;
    int32_t amperageLatestCa;
    int32_t mahDrawn;
    float q[4];  // imu attitude, FLU body to NWU world
    int16_t attitude[3];  // decidegrees
    int16_t pad0;
    float accADC[3];
    float acc1G;
    float setpoint[3];  // deg/s
    float pidSum[3];  // native diagnostics: pidData[].Sum, unconstrained
    float mixerInput[3];  // the mixer's input, FLU, normalised (mixerInputFlu)
    float rcCommand[4];
    int16_t mspCmd;
    int16_t mspResult;
    uint16_t mspLen;
    uint16_t pad1;
    uint8_t mspData[128];
} machinaReplyExt_t;

#define LOCKSTEP_V0_EXT_SIZE (sizeof(lockstepStatePacket_t) + sizeof(machinaStateExt_t))

STATIC_ASSERT(sizeof(fdm_packet) == 144, fdm_packet_is_144_bytes);
STATIC_ASSERT(sizeof(machinaStateExt_t) == 92, machina_state_ext_is_92_bytes);
STATIC_ASSERT(sizeof(machinaReplyExt_t) == 284, machina_reply_ext_is_284_bytes);
STATIC_ASSERT(LOCKSTEP_V0_EXT_SIZE == 308, lockstep_v0_ext_state_is_308_bytes);
STATIC_ASSERT(sizeof(lockstepReplyPacket_t) == 88, lockstep_v0_reply_is_88_bytes);

typedef union {
    lockstepStatePacket_t v0;
    lockstepStateV1_t v1;
    uint8_t raw[512];
} lockstepDatagram_t;

static bool lockstepEnabled = false;
static bool lockstepStarted = false;
static unsigned lockstepPasses = 16;
static uint64_t lockstepInitUs = 0;
static uint64_t lockstepNowUs = 0;
static int64_t lockstepOffsetUs = 0;
static lockstepStatePacket_t lockstepState;
static lockstepStateV1_t lockstepStateV1;
static int lockstepVersion = -1;        // the version of the packet being answered
static int lockstepRunVersion = -1;     // the version of the run's first packet
static uint64_t lockstepNextSeq = 0;
static int64_t lockstepT0Ns = 0;
static uint32_t lockstepErrorBits = 0;  // latched LOCKSTEP_STATUS_*_ERROR bits
static uint32_t lockstepPacketErrors = 0;
static bool lockstepImuClamped = false;
static bool lockstepBatteryClamped = false;
static const char *lockstepSocketPath = NULL;  // --lockstep-socket: AF_UNIX SOCK_SEQPACKET, not UDP
static int lockstepSocket = -1;
static bool lockstepHasExt = false;       // this packet carries the bridge's MBXT block
static bool lockstepC2Attitude = false;   // this packet's quaternion is C2's (MACHINA_EXT_C2_ATTITUDE)
static machinaStateExt_t lockstepExt;
float mixerInputFlu[3];
static float lockstepMotorValue[MAX_SUPPORTED_MOTORS];
static void lockstepTick(void);

bool simulatorLockstepActive(void)
{
    return lockstepEnabled;
}

// The scheduler runs the realtime tasks when the virtual gyro holds a sample it has not read:
// one per state packet (scheduler.c).
bool simulatorLockstepGyroSampleReady(void)
{
    return virtualGyroDev && virtualGyroDev->dataReady;
}

static uint64_t lockstepMicros(void)
{
    if (!lockstepStarted) {
        return lockstepInitUs++;  // deterministic boot clock: one microsecond per read
    }
    return lockstepNowUs;
}

// ENABLE_GAZEBO_BRIDGE is a boolean selector for the gyro yaw sign (passed to
// sitlGyroBodyFromSim below). target.h defaults it to 1; configs set 0 for the
// legacy bridges. Require it to be explicitly 0 or 1 so an accidental non-boolean
// value (which would quietly read as "Gazebo") fails the build instead (see #15294).
STATIC_ASSERT((ENABLE_GAZEBO_BRIDGE) == 0 || (ENABLE_GAZEBO_BRIDGE) == 1,
              ENABLE_GAZEBO_BRIDGE_must_be_0_or_1);

uint32_t SystemCoreClock;

static fdm_packet fdmPkt;
static rc_packet rcPkt;
static servo_packet pwmPkt;
static servo_packet_raw pwmRawPkt;

static bool rc_received = false;
static bool fdm_received = false;

static struct timespec start_time;
static double simRate = 1.0;
static pthread_t tcpWorker, udpWorker, udpWorkerRC;
static bool workerRunning = true;
static udpLink_t stateLink, pwmLink, pwmRawLink, rcLink;
static pthread_mutex_t updateLock;
static pthread_mutex_t mainLoopLock;
static char simulator_ip[32] = "127.0.0.1";

static const char *configFilePath = NULL;

// GPX track logging for post-flight visualisation (enabled with --gpx)
static FILE *gpxTrackFile = NULL;
static bool gpxHeaderWritten = false;
static bool gpxEnabled = false;

#if ENABLE_FLIGHT_PLAN
static const char *gpxWaypointTypeName(uint8_t type)
{
    switch (type) {
    case WAYPOINT_TYPE_FLYOVER: return "FLYOVER";
    case WAYPOINT_TYPE_FLYBY:   return "FLYBY";
    case WAYPOINT_TYPE_HOLD:    return "HOLD";
    case WAYPOINT_TYPE_LAND:    return "LAND";
    default:                    return "UNKNOWN";
    }
}
#endif

static void gpxTrackOpen(void)
{
    gpxTrackFile = fopen("sitl_track.gpx", "w");
    if (gpxTrackFile) {
        fprintf(gpxTrackFile,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<gpx version=\"1.1\" creator=\"Betaflight SITL\"\n"
            "     xmlns=\"http://www.topografix.com/GPX/1/1\">\n");

#if ENABLE_FLIGHT_PLAN
        // Flight plan waypoints as GPX points of interest
        const flightPlanConfig_t *plan = flightPlanConfig();
        for (uint8_t i = 0; i < plan->waypointCount && i < MAX_WAYPOINTS; i++) {
            const waypoint_t *wp = &plan->waypoints[i];
            fprintf(gpxTrackFile,
                "  <wpt lat=\"%.7f\" lon=\"%.7f\">\n"
                "    <ele>%.2f</ele>\n"
                "    <name>WP%d %s</name>\n"
                "  </wpt>\n",
                (double)wp->latitude / 1e7,
                (double)wp->longitude / 1e7,
                (double)wp->altitude / 100.0,
                i, gpxWaypointTypeName(wp->type));
        }
#endif

        fprintf(gpxTrackFile,
            "  <trk>\n"
            "    <name>SITL Flight Track</name>\n"
            "    <trkseg>\n");
        gpxHeaderWritten = true;
    }
}

static void gpxTrackWrite(double lat, double lon, double altM)
{
    if (!gpxTrackFile) {
        gpxTrackOpen();
    }
    if (!gpxTrackFile) {
        return;
    }
    char iso[32];
    const time_t now = time(NULL);
    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
    fprintf(gpxTrackFile,
        "      <trkpt lat=\"%.7f\" lon=\"%.7f\">\n"
        "        <ele>%.2f</ele>\n"
        "        <time>%s</time>\n"
        "      </trkpt>\n",
        lat, lon, altM, iso);
    fflush(gpxTrackFile);
}

static void gpxTrackClose(void)
{
    if (gpxTrackFile && gpxHeaderWritten) {
        fprintf(gpxTrackFile,
            "    </trkseg>\n"
            "  </trk>\n"
            "</gpx>\n");
        fclose(gpxTrackFile);
        gpxTrackFile = NULL;
        gpxHeaderWritten = false;
        printf("[SITL] GPS track written to sitl_track.gpx\n");
    }
}

#define PORT_PWM_RAW    9001    // Out
#define PORT_PWM        9002    // Out
#define PORT_STATE      9003    // In
#define PORT_RC         9004    // In
#define PORT_OFFSET_MAX 50000   // keeps 9004 + offset and the TCP ports below 65536

// --port-offset adds one offset to every UDP link above and to the TCP serial ports
// (5761 for UART1 and so on), so several instances can share one network namespace.
static int portOffset = 0;

// Parse an integer option value, or exit: a typo must never start a run with a default.
static long parseLongArg(const char *name, const char *value, long min, long max)
{
    char *end = NULL;
    errno = 0;
    const long v = strtol(value, &end, 10);
    if (errno != 0 || end == value || *end != '\0' || v < min || v > max) {
        fprintf(stderr, "[SITL] %s: expected an integer from %ld to %ld, got '%s'\n", name, min, max, value);
        exit(1);
    }
    return v;
}

int targetParseArgs(int argc, char * argv[])
{
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Betaflight SITL\n");
            printf("Usage: %s [options]\n", argv[0]);
            printf("Options:\n");
            printf("  --ip <address>     Simulator IP address (default: %s)\n", simulator_ip);
#ifdef CONFIG_IN_FILE
            printf("  --config <file>    Load CLI config file, save to EEPROM, and exit\n");
#endif
            printf("  --lockstep         Wait for each state packet; no wall clock\n");
            printf("  --lockstep-socket <path>  Lockstep over an AF_UNIX seqpacket socket instead of UDP\n");
            printf("  --port-offset <n>  Add n to every UDP port (9001-9004) and TCP port (5761-)\n");
            printf("  --gyro-rate <Hz>   Lockstep: the board's gyro rate, one state packet per sample:\n"
                   "                     1000 (default), 3200, 6400, 6664, 8000 or 9000\n");
            printf("  --dshot-detect-ms <ms>  The ESCs' DShot protocol detection after power-on,\n"
                   "                     which arming waits for (default 3000; 0: ready at once)\n");
            printf("  --gpx              Write GPS track to sitl_track.gpx\n");
            printf("  --help, -h         Show this help message\n");
            exit(0);
#ifdef CONFIG_IN_FILE
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            configFilePath = argv[++i];
#endif
        } else if (strcmp(argv[i], "--ip") == 0 && i + 1 < argc) {
            strncpy(simulator_ip, argv[++i], sizeof(simulator_ip) - 1);
            simulator_ip[sizeof(simulator_ip) - 1] = '\0';
        } else if (strcmp(argv[i], "--lockstep") == 0) {
            lockstepEnabled = true;
        } else if (strcmp(argv[i], "--lockstep-passes") == 0 && i + 1 < argc) {
            lockstepPasses = (unsigned)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--lockstep-socket") == 0 && i + 1 < argc) {
            lockstepSocketPath = argv[++i];
        } else if (strcmp(argv[i], "--port-offset") == 0 && i + 1 < argc) {
            portOffset = (int)parseLongArg("--port-offset", argv[++i], 0, PORT_OFFSET_MAX);
        } else if (strcmp(argv[i], "--gyro-rate") == 0 && i + 1 < argc) {
            const char *value = argv[++i];
            if (!virtualGyroSetSampleRateHz((uint16_t)parseLongArg("--gyro-rate", value, 1, 65535))) {
                fprintf(stderr, "[SITL] --gyro-rate: %s Hz is not a rate Betaflight's gyro drivers sample at"
                        " (1000, 3200, 6400, 6664, 8000, 9000)\n", value);
                exit(1);
            }
        } else if (strcmp(argv[i], "--dshot-detect-ms") == 0 && i + 1 < argc) {
            dshotSetProtocolDetectionDelayMs((int32_t)parseLongArg("--dshot-detect-ms", argv[++i], 0, 60000));
        } else if (strcmp(argv[i], "--gpx") == 0) {
            gpxEnabled = true;
        } else {
            fprintf(stderr, "[SITL] Unknown argument: %s (use --help for usage)\n", argv[i]);
            exit(1);
        }
    }

#ifdef CONFIG_IN_FILE
    if (configFilePath) {
        FILE *fp = fopen(configFilePath, "r");
        if (!fp) {
            fprintf(stderr, "[SITL] Config file not found: %s\n", configFilePath);
            exit(1);
        }
        fclose(fp);
        printf("[SITL] Config file: %s (will load, save to EEPROM, and exit)\n", configFilePath);
    }
#endif

    if (!lockstepEnabled && virtualGyroSampleRateHz() != VIRTUAL_GYRO_SAMPLE_RATE_HZ) {
        // Paced, the simulator sends state at its own rate: a faster virtual gyro only re-reads
        // held samples (accgyro_virtual.h).
        fprintf(stderr, "[SITL] --gyro-rate needs --lockstep\n");
        exit(1);
    }
    if (!lockstepEnabled && lockstepSocketPath) {
        fprintf(stderr, "[SITL] --lockstep-socket needs --lockstep\n");
        exit(1);
    }
    if (lockstepEnabled) {
        setvbuf(stdout, NULL, _IOLBF, 0);  // a run's log survives a kill, line by line
    }
    serTcpSetPortOffset((uint16_t)portOffset);
    printf("[SITL] The SITL will output to IP %s:%d (Gazebo) and %s:%d (RealFlightBridge)\n",
           simulator_ip, PORT_PWM + portOffset, simulator_ip, PORT_PWM_RAW + portOffset);
    return 0;
}

#ifdef CONFIG_IN_FILE
const char *targetGetConfigFile(void)
{
    return configFilePath;
}
#endif

int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y);

int lockMainPID(void)
{
    return pthread_mutex_trylock(&mainLoopLock);
}

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)

static void sendMotorUpdate(void)
{
    udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet));
}

static void updateState(const fdm_packet* pkt)
{
    static double last_timestamp = 0; // in seconds
    static uint64_t last_realtime = 0; // in uS
    static struct timespec last_ts; // last packet

    struct timespec now_ts;
    clock_gettime(CLOCK_MONOTONIC, &now_ts);

    const uint64_t realtime_now = micros64_real();
    if (!lockstepEnabled && realtime_now > last_realtime + 500*1e3) { // 500ms timeout
        last_timestamp = pkt->timestamp;
        last_realtime = realtime_now;
        sendMotorUpdate();
        return;
    }

    const double deltaSim = pkt->timestamp - last_timestamp;  // in seconds
    if (deltaSim < 0) { // don't use old packet
        return;
    }

    int16_t x,y,z;
    x = constrain(-pkt->imu_linear_acceleration_xyz[0] * ACC_SCALE, -32767, 32767);
    y = constrain(-pkt->imu_linear_acceleration_xyz[1] * ACC_SCALE, -32767, 32767);
    z = constrain(-pkt->imu_linear_acceleration_xyz[2] * ACC_SCALE, -32767, 32767);
    virtualAccSet(virtualAccDev, x, y, z);

    // Map simulator IMU angular velocity onto Betaflight gyro axes. The yaw (Z)
    // polarity is bridge-specific (see sitlGyroBodyFromSim() for the FRD/legacy
    // rationale); ENABLE_GAZEBO_BRIDGE selects it. Keeping the mapping in one
    // helper prevents the bridge split from being silently dropped by edits to
    // this function, which is what caused regression #15294.
    double gyroRoll, gyroPitch, gyroYaw;
    sitlGyroBodyFromSim(pkt->imu_angular_velocity_rpy, ENABLE_GAZEBO_BRIDGE, &gyroRoll, &gyroPitch, &gyroYaw);
    x = constrain(gyroRoll  * GYRO_SCALE * RAD2DEG, -32767, 32767);
    y = constrain(gyroPitch * GYRO_SCALE * RAD2DEG, -32767, 32767);
    z = constrain(gyroYaw   * GYRO_SCALE * RAD2DEG, -32767, 32767);
    virtualGyroSet(virtualGyroDev, x, y, z);
#if ENABLE_GAZEBO_BRIDGE
    // Gazebo plugin doesn't fill pkt->pressure; derive from altitude using the
    // standard atmosphere model: P = 101325 * (1 - 2.25577e-5 * h)^5.25588
    const double altMeters = pkt->position_xyz[2];
    const int32_t pressure = (int32_t)(101325.0 * pow(1.0 - 2.25577e-5 * altMeters, 5.25588));
    virtualBaroSet(pressure, 2500);
#else
    // Legacy bridges (X-Plane, RealFlight) supply pressure directly in fdm_packet
    virtualBaroSet((int32_t)pkt->pressure, 2500);
#endif
    // Reconstruct the body-to-world (NWU) attitude quaternion from the packet.
    // Consumed by the direct-attitude path and by the virtual mag feed, which
    // must use the same rotation or mag fusion fights the fed attitude.
    float attQw, attQx, attQy, attQz;
    if (lockstepC2Attitude) {
        // Machina's bridge (MBXT): C2's FLU->ENU quaternion; Betaflight's world is NWU, Rz(-90 deg)
        // of ENU
        static const float h = 0.70710678f;
        const float w = pkt->imu_orientation_quat[0];
        const float qx = pkt->imu_orientation_quat[1];
        const float qy = pkt->imu_orientation_quat[2];
        const float qz = pkt->imu_orientation_quat[3];
        attQw = h * (w + qz);
        attQx = h * (qx + qy);
        attQy = h * (qy - qx);
        attQz = h * (qz - w);
    } else {
#if ENABLE_GAZEBO_BRIDGE
        // The Gazebo BetaflightPlugin sends the quaternion conjugated by Rx(π)
        // (q_plugin = Rx(π) * M * Rx(π), with M the FLU-body to ENU-world
        // attitude). Undo the conjugation (negate qy/qz), then rotate the world
        // frame by Rz(π/2) (ENU -> NWU): q = Rz(π/2) * Rx(π) * q_plugin * Rx(π).
        // FLU body equals Betaflight's internal NWU body, so the result is the
        // proper body-to-world rotation - the Euler display and every rMat
        // vector consumer (position estimator, mag fusion) agree at any heading.
        const float pktQw = pkt->imu_orientation_quat[0];
        const float pktQx = pkt->imu_orientation_quat[1];
        const float pktQy = -pkt->imu_orientation_quat[2];
        const float pktQz = -pkt->imu_orientation_quat[3];
        static const float k = 0.70710678f; // cos(π/4) = sin(π/4) = √2/2
        attQw = k * (pktQw - pktQz);
        attQx = k * (pktQx - pktQy);
        attQy = k * (pktQy + pktQx);
        attQz = k * (pktQz + pktQw);
#else
        // Legacy bridges send the body-to-world quaternion directly
        attQw = pkt->imu_orientation_quat[0];
        attQx = pkt->imu_orientation_quat[1];
        attQy = pkt->imu_orientation_quat[2];
        attQz = pkt->imu_orientation_quat[3];
#endif
    }

#if defined(USE_VIRTUAL_MAG)
    {
        // Synthetic earth field, NWU, 4096 counts: 60° inclination and 2° east
        // declination so every body component is generically nonzero
        // (compassEnabledAndCalibrated requires nonzero x, y and z). The 2°
        // heading bias is negligible against scenario tolerances; the vertical
        // component is ignored by imuCalcMagErr's horizontal projection.
        static const float fieldN = 2046.8f;
        static const float fieldW = -71.5f;
        static const float fieldU = -3547.2f;
        // v_body = R(q)^T * v_world
        const float r00 = 1.0f - 2.0f * (attQy * attQy + attQz * attQz);
        const float r01 = 2.0f * (attQx * attQy - attQw * attQz);
        const float r02 = 2.0f * (attQx * attQz + attQw * attQy);
        const float r10 = 2.0f * (attQx * attQy + attQw * attQz);
        const float r11 = 1.0f - 2.0f * (attQx * attQx + attQz * attQz);
        const float r12 = 2.0f * (attQy * attQz - attQw * attQx);
        const float r20 = 2.0f * (attQx * attQz - attQw * attQy);
        const float r21 = 2.0f * (attQy * attQz + attQw * attQx);
        const float r22 = 1.0f - 2.0f * (attQx * attQx + attQy * attQy);
        const float magX = r00 * fieldN + r10 * fieldW + r20 * fieldU;
        const float magY = r01 * fieldN + r11 * fieldW + r21 * fieldU;
        const float magZ = r02 * fieldN + r12 * fieldW + r22 * fieldU;
        virtualMagSet(lrintf(magX), lrintf(magY), lrintf(magZ));
    }
#endif

#if !defined(USE_IMU_CALC)
#if defined(SET_IMU_FROM_EULER)
    // set from Euler
    double qw = pkt->imu_orientation_quat[0];
    double qx = pkt->imu_orientation_quat[1];
    double qy = pkt->imu_orientation_quat[2];
    double qz = pkt->imu_orientation_quat[3];
    double ysqr = qy * qy;
    double xf, yf, zf;

    // roll (x-axis rotation)
    double t0 = +2.0 * (qw * qx + qy * qz);
    double t1 = +1.0 - 2.0 * (qx * qx + ysqr);
    xf = atan2(t0, t1) * RAD2DEG;

    // pitch (y-axis rotation)
    double t2 = +2.0 * (qw * qy - qz * qx);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    yf = asin(t2) * RAD2DEG; // from wiki

    // yaw (z-axis rotation)
    double t3 = +2.0 * (qw * qz + qx * qy);
    double t4 = +1.0 - 2.0 * (ysqr + qz * qz);
    zf = atan2(t3, t4) * RAD2DEG;
    imuSetAttitudeRPY(xf, -yf, zf); // yes! pitch was inverted!!
#else
    imuSetAttitudeQuat(attQw, attQx, attQy, attQz);
#endif
#endif

#if defined(USE_VIRTUAL_GPS)
    const double longitude = pkt->position_xyz[0];
    const double latitude = pkt->position_xyz[1];
    const double altitude = pkt->position_xyz[2];


#if ENABLE_GAZEBO_BRIDGE
    // Gazebo Harmonic's SphericalFromLocalPosition inverts horizontal position
    // deltas: moving East in the ENU world frame produces DECREASING longitude,
    // and moving North produces DECREASING latitude. Mirror the GPS position
    // around the initial origin to correct this 180° horizontal inversion.
    // Assumes the first FDM packet arrives while the vehicle is at its spawn
    // position; attach the simulator before starting the world to guarantee
    // this. A cleaner fix is to have the Gazebo plugin pass the world origin
    // in fdm_packet — left as a follow-up.
    static double originLat = 0, originLon = 0;
    static bool gpsOriginSet = false;
    if (!gpsOriginSet) {
        originLat = latitude;
        originLon = longitude;
        gpsOriginSet = true;
    }
    const double correctedLat = 2.0 * originLat - latitude;
    const double correctedLon = 2.0 * originLon - longitude;
#else
    const double correctedLat = latitude;
    const double correctedLon = longitude;
#endif

    const double speed = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]));
    const double speed3D = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]) + sq(pkt->velocity_xyz[2]));
    // Plugin provides ENU velocity when spherical coords configured: [0]=East, [1]=North.
    // Course = atan2(East, North) gives standard aviation bearing from North, clockwise.
    double course = atan2(pkt->velocity_xyz[0], pkt->velocity_xyz[1]) * RAD2DEG;
    if (course < 0.0) {
        course += 360.0;
    }
    // velocity_xyz is ENU: NED velN = [1], velE = [0], velD = -[2]
    // Out-of-range lat/lon is a test-harness sentinel for GPS loss: skip the
    // update so the virtual GPS goes stale. Kept as a range check because
    // -ffast-math folds isnan() to false. Real bridges send valid coordinates.
    if (fabs(latitude) <= 90.0 && fabs(longitude) <= 180.0) {
        setVirtualGPS(correctedLat, correctedLon, altitude, speed, speed3D, course,
                      pkt->velocity_xyz[1], pkt->velocity_xyz[0], -pkt->velocity_xyz[2]);
    }

    if (gpxEnabled) {
        static uint64_t lastGpxTimeUs = 0;
        if (realtime_now - lastGpxTimeUs >= 1000000) {
            lastGpxTimeUs = realtime_now;
            gpxTrackWrite(correctedLat, correctedLon, altitude);
        }
    }
#endif

#if ENABLE_SIMULATOR_IMU_SYNC
    imuSetHasNewData(deltaSim*1e6);
    imuUpdateAttitude(micros());
#endif

    if (!lockstepEnabled && deltaSim < 0.02 && deltaSim > 0) { // simulator should run faster than 50Hz
//        simRate = simRate * 0.5 + (1e6 * deltaSim / (realtime_now - last_realtime)) * 0.5;
        struct timespec out_ts;
        timeval_sub(&out_ts, &now_ts, &last_ts);
        simRate = deltaSim / (out_ts.tv_sec + 1e-9*out_ts.tv_nsec);
    }
//    printf("simRate = %lf, millis64 = %lu, millis64_real = %lu, deltaSim = %lf\n", simRate, millis64(), millis64_real(), deltaSim*1e6);

    last_timestamp = pkt->timestamp;
    last_realtime = micros64_real();

    last_ts.tv_sec = now_ts.tv_sec;
    last_ts.tv_nsec = now_ts.tv_nsec;

    // Periodic status (about 1 Hz)
    static uint64_t lastDebugTimeUs = 0;
    if (realtime_now - lastDebugTimeUs >= 1000000) {
        lastDebugTimeUs = realtime_now;

        const armingDisableFlags_e flags = getArmingDisableFlags();
        if (flags) {
            printf("[SITL] t=%dms Arming disabled:", (int)millis());
            for (unsigned i = 0; i < ARMING_DISABLE_FLAGS_COUNT; i++) {
                const armingDisableFlags_e flag = (1 << i);
                if (flags & flag) {
                    printf(" %s", getArmingDisableFlagName(flag));
                }
            }
            printf("\n");
        }

#if defined(USE_GPS)
        printf("[SITL] t=%dms  spd=%.2fm/s  pos=(%d,%d)  alt=%.2fm  att=(%.1f,%.1f,%.1f)",
            (int)millis(),
            (double)gpsSol.groundSpeed * 0.01,
            gpsSol.llh.lat, gpsSol.llh.lon,
            (double)getAltitudeCm() * 0.01,
            (double)attitude.values.roll * 0.1,
            (double)attitude.values.pitch * 0.1,
            (double)attitude.values.yaw * 0.1);
        printf("\n");
#endif
    }

    pthread_mutex_unlock(&updateLock); // can send PWM output now

#if ENABLE_SIMULATOR_GYROPID_SYNC
    pthread_mutex_unlock(&mainLoopLock); // can run main loop
#endif
}

static void* udpThread(void* data)
{
    UNUSED(data);
    int n = 0;

    while (workerRunning) {
        n = udpRecv(&stateLink, &fdmPkt, sizeof(fdm_packet), 100);
        if (n == sizeof(fdm_packet)) {
            if (!fdm_received) {
                printf("[SITL] new fdm %d t:%f from %s:%d\n", n, fdmPkt.timestamp, inet_ntoa(stateLink.recv.sin_addr), stateLink.recv.sin_port);
                fdm_received = true;
            }
            updateState(&fdmPkt);
        }
    }

    printf("udpThread end!!\n");
    return NULL;
}

static void *udpRCThread(void *data)
{
    UNUSED(data);
    int n = 0;

    while (workerRunning) {
        n = udpRecv(&rcLink, &rcPkt, sizeof(rc_packet), 100);
        if (n == sizeof(rc_packet)) {
            if (!rc_received) {
                printf("[SITL] new rc %d: t:%f AETR: %d %d %d %d AUX1-4: %d %d %d %d\n", n, rcPkt.timestamp,
                    rcPkt.channels[0], rcPkt.channels[1],rcPkt.channels[2],rcPkt.channels[3],
                    rcPkt.channels[4], rcPkt.channels[5],rcPkt.channels[6],rcPkt.channels[7]);

                rc_received = true;
            }
            rxUpdateUdpChannels(rcPkt.channels, SIMULATOR_MAX_RC_CHANNELS);
        }
    }

    printf("udpRCThread end!!\n");
    return NULL;
}

static void* tcpThread(void* data)
{
    UNUSED(data);

    dyad_init();
    dyad_setTickInterval(0.2f);
    dyad_setUpdateTimeout(0.01f);

    while (workerRunning) {
        dyad_update();
    }

    dyad_shutdown();
    printf("tcpThread end!!\n");
    return NULL;
}

// system
void systemInit(void)
{
    int ret;

    clock_gettime(CLOCK_MONOTONIC, &start_time);
    printf("[system]Init...\n");

    // Close the GPX track file cleanly on exit
    atexit(gpxTrackClose);

    SystemCoreClock = 500 * 1e6; // virtual 500MHz

    if (pthread_mutex_init(&updateLock, NULL) != 0) {
        printf("Create updateLock error!\n");
        exit(1);
    }

    if (pthread_mutex_init(&mainLoopLock, NULL) != 0) {
        printf("Create mainLoopLock error!\n");
        exit(1);
    }

    ret = pthread_create(&tcpWorker, NULL, tcpThread, NULL);
    if (ret != 0) {
        printf("Create tcpWorker error!\n");
        exit(1);
    }

#ifdef CONFIG_IN_FILE
    if (configFilePath) {
        // --config loads, saves and exits: no simulator links, so provisioning never takes the
        // ports of an instance running beside it.
        return;
    }
#endif

    ret = udpInit(&pwmLink, simulator_ip, PORT_PWM + portOffset, false);
    printf("[SITL] init PwmOut UDP link to gazebo %s:%d...%d\n", simulator_ip, PORT_PWM + portOffset, ret);

    ret = udpInit(&pwmRawLink, simulator_ip, PORT_PWM_RAW + portOffset, false);
    printf("[SITL] init PwmOut UDP link to RF9 %s:%d...%d\n", simulator_ip, PORT_PWM_RAW + portOffset, ret);

    ret = udpInit(&stateLink, NULL, PORT_STATE + portOffset, true);
    printf("[SITL] start UDP server @%d...%d\n", PORT_STATE + portOffset, ret);
    if (ret != 0) {
        fprintf(stderr, "[SITL] cannot bind UDP port %d: %s\n", PORT_STATE + portOffset, strerror(errno));
        exit(1);
    }

    ret = udpInit(&rcLink, NULL, PORT_RC + portOffset, true);
    printf("[SITL] start UDP server for RC input @%d...%d\n", PORT_RC + portOffset, ret);
    if (ret != 0) {
        fprintf(stderr, "[SITL] cannot bind UDP port %d: %s\n", PORT_RC + portOffset, strerror(errno));
        exit(1);
    }

    if (lockstepEnabled) {
        return;  // the main loop receives state packets itself
    }
    ret = pthread_create(&udpWorker, NULL, udpThread, NULL);
    if (ret != 0) {
        printf("Create udpWorker error!\n");
        exit(1);
    }

    ret = pthread_create(&udpWorkerRC, NULL, udpRCThread, NULL);
    if (ret != 0) {
        printf("Create udpRCThread error!\n");
        exit(1);
    }
}

void systemReset(void)
{
    printf("[system]Reset!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    exit(0);
}
void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);

    printf("[system]ResetToBootloader!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    exit(0);
}

void timerInit(void)
{
    printf("[timer]Init...\n");
}

void failureMode(failureMode_e mode)
{
    printf("[failureMode]!!! %d\n", mode);
    while (1);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

// Time part
// Thanks ArduPilot
uint64_t nanos64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec*1e9 + ts.tv_nsec) - (start_time.tv_sec*1e9 + start_time.tv_nsec);
}

uint64_t micros64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e6*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t millis64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e3*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t micros64(void)
{
    if (lockstepEnabled) {
        return lockstepMicros();
    }
    static uint64_t last = 0;
    static uint64_t out = 0;
    uint64_t now = nanos64_real();

    out += (now - last) * simRate;
    last = now;

    return out / 1000;
}

uint64_t millis64(void)
{
    if (lockstepEnabled) {
        return lockstepMicros() / 1000;
    }
    static uint64_t last = 0;
    static uint64_t out = 0;
    uint64_t now = nanos64_real();

    out += (now - last) * simRate;
    last = now;

    return out / (1000 * 1000);
}

uint32_t micros(void)
{
    return micros64() & 0xFFFFFFFF;
}

uint32_t millis(void)
{
    return millis64() & 0xFFFFFFFF;
}

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
    return (uint32_t) (micros64() & 0xFFFFFFFF);
}

static void microsleep(uint32_t usec)
{
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec*1000UL;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
}

void delayMicroseconds(uint32_t us)
{
    if (lockstepEnabled) {
        return;
    }
    microsleep(us / simRate);
}

void delayMicroseconds_real(uint32_t us)
{
    if (lockstepEnabled) {
        lockstepTick();
        return;
    }
    microsleep(us);
}

void delay(uint32_t ms)
{
    if (lockstepEnabled) {
        if (!lockstepStarted) {
            lockstepInitUs += 1000 * (uint64_t)ms;
        }
        return;
    }
    uint64_t start = millis64();

    while ((millis64() - start) < ms) {
        microsleep(1000);
    }
}

// Subtract the ‘struct timespec’ values X and Y,  storing the result in RESULT.
// Return 1 if the difference is negative, otherwise 0.
// result = x - y
// from: http://www.gnu.org/software/libc/manual/html_node/Elapsed-Time.html
int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y)
{
    unsigned int s_carry = 0;
    unsigned int ns_carry = 0;
    // Perform the carry for the later subtraction by updating y.
    if (x->tv_nsec < y->tv_nsec) {
        int nsec = (y->tv_nsec - x->tv_nsec) / 1000000000 + 1;
        ns_carry += 1000000000 * nsec;
        s_carry += nsec;
    }

    // Compute the time remaining to wait. tv_usec is certainly positive.
    result->tv_sec = x->tv_sec - y->tv_sec - s_carry;
    result->tv_nsec = x->tv_nsec - y->tv_nsec + ns_carry;

    // Return 1 if result is negative.
    return x->tv_sec < y->tv_sec;
}

// PWM part
static pwmOutputPort_t servos[MAX_SUPPORTED_SERVOS];

// real value to send
static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    printf("[SITL] Init servos num %d rate %d center %d\n", MAX_SUPPORTED_SERVOS,
           servoConfig->servoPwmRate, servoConfig->servoCenterPulse);
    for (uint8_t servoIndex = 0; servoIndex < MAX_SUPPORTED_SERVOS; servoIndex++) {
        servos[servoIndex].enabled = true;
    }
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
    // NOOP
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        motorsPwm[index] = value - idlePulse;
    }

    if (index < pwmRawPkt.motorCount) {
        pwmRawPkt.pwm_output_raw[index] = value;
    }
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
    // NOOP
}

static void pwmCompleteMotorUpdate(void)
{
    // send to simulator
    // for gazebo8 ArduCopterPlugin remap, normal range = [0.0, 1.0], 3D rang = [-1.0, 1.0]

    double outScale = 1000.0;
    if (featureIsEnabled(FEATURE_3D)) {
        outScale = 500.0;
    }

    for (int i = 0; i < 4; i++) {
        pwmPkt.motor_speed[i] = motorsPwm[i] / outScale;
    }

    if (lockstepEnabled) {
        return;
    }
    // get one "fdm_packet" can only send one "servo_packet"!!
    if (pthread_mutex_trylock(&updateLock) != 0) return;
    udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet));
    udpSend(&pwmRawLink, &pwmRawPkt, sizeof(servo_packet_raw));
}

void servoWrite(uint8_t index, float value)
{
    servosPwm[index] = value;
    if (index + pwmRawPkt.motorCount < SIMULATOR_MAX_PWM_CHANNELS) {
        // In pwmRawPkt, we put servo right after the motors.
        pwmRawPkt.pwm_output_raw[index + pwmRawPkt.motorCount] = value;
    }
}

static const motorVTable_t vTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    device->vTable = &vTable;

    printf("Initialized motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;

    idlePulse = _idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}

bool useDshotTelemetry = false;
FAST_DATA_ZERO_INIT dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters;

static void sitlDshotWrite(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        const float throttle = value < 48.0f ? 0.0f : (value - 48.0f) / 1999.0f;
        lockstepMotorValue[index] = throttle;
        motorsPwm[index] = (int16_t)lrintf(throttle * 1000.0f);
    }
}

static void sitlDshotWriteInt(uint8_t index, uint16_t value)
{
    sitlDshotWrite(index, (float)value);
}

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = sitlDshotWrite,
    .writeInt = sitlDshotWriteInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig)
{
    if (!device) {
        return false;
    }
    pwmMotorCount = device->count;
    dshotMotorCount = device->count;
    device->vTable = &dshotVTable;
    useDshotTelemetry = motorConfig->useDshotTelemetry;
    for (int i = 0; i < MAX_SUPPORTED_MOTORS && i < pwmMotorCount; i++) {
        pwmMotors[i].enabled = true;
    }
    return true;
}

// Encode eRPM the way a bidirectional-DShot ESC does (GCR period, eeem mmmm mmmm) and
// hand it to the stock decoder, which updateDshotTelemetry() runs in the filter task. An ESC
// that did not answer (its bit clear in validMask) leaves a frame the decoder rejects, so its
// last value holds and the frame counts as invalid, as a frame with a bad checksum does.
static void lockstepInjectTelemetry(const double erpm[], unsigned count, uint32_t validMask)
{
    for (unsigned i = 0; i < count && i < MAX_SUPPORTED_MOTORS; i++) {
        uint16_t raw = 0x0fff;  // zero eRPM
        if (!(validMask & (1U << i))) {
            raw = 0;  // a zero period: dshot_decode_eRPM_telemetry_value() returns DSHOT_TELEMETRY_INVALID
            dshotTelemetryState.invalidPacketCount++;
        } else if (erpm[i] > 1000.0) {
            const uint32_t period = (uint32_t)llround(60e6 / erpm[i]);
            unsigned e = 0;
            while ((period >> e) >= 512 && e < 7) {
                e++;
            }
            if ((period >> e) < 512) {
                raw = (uint16_t)((e << 9) | (period >> e));
            }
        }
        dshotTelemetryState.motorState[i].rawValue = raw;
    }
    dshotTelemetryState.readCount++;
    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;
}

static void lockstepInjectErpm(void)
{
    lockstepInjectTelemetry(lockstepState.erpm, 4, 0xf);
}

// Virtual ADC. The battery voltage and current of a version 1 packet reach the firmware through its
// own ADC meters (battery_meter = ADC, current_meter = ADC), as a board's divider and current sensor
// deliver them: each becomes the 12-bit count that the firmware's configured calibration (vbat_scale,
// vbat_divider, vbat_multiplier, ibata_scale, ibata_offset) turns back into it, within one count, so
// the firmware's own filters, cell-count detection and warnings run on it. A value outside the
// converter's range saturates, as it would on the board. The firmware converts counts in integer
// arithmetic (whole millivolts for the current sensor), so the fork picks the count whose reading
// is nearest the value rather than the nearest count.
static uint16_t virtualAdcCounts[ADC_SOURCE_COUNT];

void adcInit(const struct adcConfig_s *config)
{
    UNUSED(config);
}

uint16_t adcGetValue(adcSource_e source)
{
    return (source >= 0 && source < ADC_SOURCE_COUNT) ? virtualAdcCounts[source] : 0;
}

// The firmware's own conversions, in its integer arithmetic: voltage.c voltageAdcToVoltage() in
// 0.01 V, and current.c currentMeterADCToCentiamps() in 0.01 A.
static int32_t adcCentivolts(uint32_t counts, const voltageSensorADCConfig_t *v, uint32_t vrefMv)
{
    return (int32_t)((((uint32_t)counts * v->vbatscale * vrefMv / 10 + (0xFFF * 5)) / (0xFFF * v->vbatresdivval))
                     / v->vbatresdivmultiplier);
}

static int32_t adcCentiamps(uint32_t counts, const currentSensorADCConfig_t *c, uint32_t vrefMv)
{
    const int32_t millivolts = (int32_t)(((uint32_t)counts * vrefMv) / 4096);
    return c->scale ? (millivolts * 10000 / (int32_t)c->scale + (int32_t)c->offset) / 10 : 0;
}

// The count whose reading is nearest the target (0.01 V or 0.01 A), searched around the
// continuous estimate, so the firmware reads the closest value its converter and integer
// arithmetic can represent. A target outside the converter's range saturates.
static uint16_t adcBestCounts(double estimate, double target, bool *clamped,
                              int32_t (*reading)(uint32_t, const void *, uint32_t), const void *cfg, uint32_t vrefMv)
{
    if (!(estimate >= -0.5)) {  // also catches NaN
        *clamped = true;
        return 0;
    }
    if (estimate > 0xFFF + 0.5) {
        *clamped = true;
        return 0xFFF;
    }
    const long c0 = lrint(estimate);
    long best = c0 < 0 ? 0 : (c0 > 0xFFF ? 0xFFF : c0);
    double bestErr = fabs(reading((uint32_t)best, cfg, vrefMv) - target);
    for (long c = c0 - 3; c <= c0 + 3; c++) {
        if (c < 0 || c > 0xFFF) {
            continue;
        }
        const double err = fabs(reading((uint32_t)c, cfg, vrefMv) - target);
        if (err < bestErr) {
            best = c;
            bestErr = err;
        }
    }
    return (uint16_t)best;
}

static int32_t voltageReading(uint32_t counts, const void *cfg, uint32_t vrefMv)
{
    return adcCentivolts(counts, cfg, vrefMv);
}

static int32_t currentReading(uint32_t counts, const void *cfg, uint32_t vrefMv)
{
    return adcCentiamps(counts, cfg, vrefMv);
}

static bool lockstepSetBattery(bool present, double volts, double amps)
{
    bool clamped = false;
    if (!present) {
        virtualAdcCounts[ADC_BATTERY] = 0;
        virtualAdcCounts[ADC_CURRENT] = 0;
        return false;
    }
    const uint32_t vrefMv = getVrefMv();
    const voltageSensorADCConfig_t *v = voltageSensorADCConfig(VOLTAGE_SENSOR_ADC_VBAT);
    if (v->vbatscale > 0) {
        const double estimate = volts * 100.0 * 0xFFF * v->vbatresdivval * v->vbatresdivmultiplier
                                / (v->vbatscale * vrefMv / 10.0);
        virtualAdcCounts[ADC_BATTERY] = adcBestCounts(estimate, volts * 100.0, &clamped, voltageReading, v, vrefMv);
    }
    const currentSensorADCConfig_t *c = currentSensorADCConfig();
    if (c->scale != 0) {
        const double millivolts = (amps * 1000.0 - c->offset) * c->scale / 10000.0;
        virtualAdcCounts[ADC_CURRENT] = adcBestCounts(millivolts * 4096.0 / vrefMv, amps * 100.0, &clamped,
                                                      currentReading, c, vrefMv);
    }
    return clamped;
}

static void lockstepError(uint32_t bit, const char *what)
{
    lockstepErrorBits |= bit;
    lockstepPacketErrors++;
    printf("[SITL] lockstep error: %s\n", what);
}

// Version 1: check the sequence and the tick, then as version 0, with the electrical speeds of
// the ESC models as telemetry.
static void lockstepAcceptV1(void)
{
    const lockstepStateV1_t *st = &lockstepStateV1;
    char what[160];
    const uint64_t rateHz = virtualGyroSampleRateHz();
    if (!lockstepStarted) {
        lockstepT0Ns = st->tNs - (int64_t)(st->seq * 1000000000ULL / rateHz);
    }
    if (st->seq != lockstepNextSeq) {
        snprintf(what, sizeof(what), "seq %llu, expected %llu",
                 (unsigned long long)st->seq, (unsigned long long)lockstepNextSeq);
        lockstepError(LOCKSTEP_STATUS_SEQUENCE_ERROR, what);
    }
    lockstepNextSeq = st->seq + 1;
    const int64_t tickNs = lockstepT0Ns + (int64_t)(st->seq * 1000000000ULL / rateHz);
    if (st->tNs != tickNs || st->tNs < 0) {
        snprintf(what, sizeof(what), "seq %llu at %lld ns, its tick at %llu Hz is %lld ns",
                 (unsigned long long)st->seq, (long long)st->tNs, (unsigned long long)rateHz, (long long)tickNs);
        lockstepError(LOCKSTEP_STATUS_TIME_ERROR, what);
    }
    const int64_t simUs = (st->tNs < 0 ? 0 : st->tNs) / 1000;
    if (!lockstepStarted) {
        lockstepOffsetUs = (int64_t)lockstepInitUs - simUs;
        lockstepStarted = true;
    }
    lockstepNowUs = (uint64_t)(simUs + lockstepOffsetUs);

    fdm_packet fdm = st->fdm;
    fdm.timestamp = (double)st->tNs * 1e-9;  // updateState() refuses a packet older than the last
    const double gyroLimit = 32767.0 / (GYRO_SCALE * RAD2DEG);
    const double accLimit = 32767.0 / ACC_SCALE;
    lockstepImuClamped = false;
    for (int a = 0; a < 3; a++) {
        lockstepImuClamped |= fabs(fdm.imu_angular_velocity_rpy[a]) > gyroLimit;
        lockstepImuClamped |= fabs(fdm.imu_linear_acceleration_xyz[a]) > accLimit;
    }
    updateState(&fdm);
    lockstepBatteryClamped = lockstepSetBattery(st->flags & LOCKSTEP_FLAG_BATTERY, st->batteryVoltage, st->batteryCurrent);
    if ((st->flags & LOCKSTEP_FLAG_RC_FRESH) && !(st->flags & LOCKSTEP_FLAG_RC_LOST)) {
        rxUpdateUdpChannels(st->rc, SIMULATOR_MAX_RC_CHANNELS);
    }
    double erpm[LOCKSTEP_MOTORS];
    for (int i = 0; i < LOCKSTEP_MOTORS; i++) {
        erpm[i] = fabs(st->electricalSpeed[i]) * 60.0 / (2.0 * M_PI);
    }
    // only the mixer's motors have ESCs: slots past them are ignored, not counted as silent ESCs
    lockstepInjectTelemetry(erpm, MIN(LOCKSTEP_MOTORS, getMotorCount()), st->telemetryValid);
}

// The lockstep transport: UDP (state in on 9003, replies out to 9002, both moved by --port-offset),
// or, with --lockstep-socket, one AF_UNIX SOCK_SEQPACKET connection the firmware accepts on its
// first receive (the bridge's container needs no network). On the socket a closed peer ends the
// run (exit 0) and a datagram that is no state packet is refused (exit 2), as the bridge expects.
static int lockstepSocketAccept(void)
{
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    if (strlen(lockstepSocketPath) >= sizeof(addr.sun_path)) {
        fprintf(stderr, "[SITL] lockstep socket path too long: %s\n", lockstepSocketPath);
        exit(1);
    }
    strncpy(addr.sun_path, lockstepSocketPath, sizeof(addr.sun_path) - 1);
    unlink(lockstepSocketPath);
    const int s = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (s < 0 || bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(s, 1) < 0) {
        perror("[SITL] lockstep socket");
        exit(1);
    }
    printf("[SITL] lockstep socket %s\n", lockstepSocketPath);
    fflush(stdout);
    const int c = accept(s, NULL, NULL);
    if (c < 0) {
        perror("[SITL] lockstep accept");
        exit(1);
    }
    close(s);
    return c;
}

static void lockstepSend(const void *data, size_t len)
{
    if (!lockstepSocketPath) {
        udpSend(&pwmLink, data, len);
    } else if (send(lockstepSocket, data, len, MSG_NOSIGNAL) != (ssize_t)len) {
        printf("[SITL] the bridge has gone\n");
        exit(0);
    }
}

static int lockstepRecv(void *buf, size_t size)
{
    if (!lockstepSocketPath) {
        return udpRecv(&stateLink, buf, size, 1000);
    }
    if (lockstepSocket < 0) {
        lockstepSocket = lockstepSocketAccept();
    }
    const ssize_t n = recv(lockstepSocket, buf, size, 0);
    if (n <= 0) {
        printf("[SITL] the bridge closed the lockstep socket\n");
        exit(0);
    }
    return (int)n;
}

static void lockstepReplyV1(void)
{
    lockstepReplyV1_t r;
    memset(&r, 0, sizeof(r));
    r.magic = LOCKSTEP_MAGIC;
    r.version = LOCKSTEP_VERSION_1;
    r.size = sizeof(r);
    r.seq = lockstepStateV1.seq;
    r.tNs = lockstepStateV1.tNs;
    for (int i = 0; i < LOCKSTEP_MOTORS && i < MAX_SUPPORTED_MOTORS; i++) {
        r.motor[i] = lockstepMotorValue[i];
        r.motorHz[i] = getMotorFrequencyHz(i);
        r.notchHz[i] = rpmFilterGetNotchHz(i);
    }
    for (int a = 0; a < 3; a++) {
        r.gyro[a] = gyro.gyroADC[a];
        r.gyroFiltered[a] = gyro.gyroADCf[a];
    }
    r.armingDisableFlags = (uint32_t)getArmingDisableFlags();
    r.status = lockstepErrorBits
        | (ARMING_FLAG(ARMED) ? LOCKSTEP_STATUS_ARMED : 0)
        | (failsafeIsActive() ? LOCKSTEP_STATUS_FAILSAFE : 0)
        | (isRxReceivingSignal() ? LOCKSTEP_STATUS_RX_RECEIVING : 0)
        | (lockstepImuClamped ? LOCKSTEP_STATUS_IMU_CLAMPED : 0)
        | (lockstepBatteryClamped ? LOCKSTEP_STATUS_BATTERY_CLAMPED : 0);
    r.packetErrors = lockstepPacketErrors;
    r.motorCount = getMotorCount();
    r.attitude[0] = attitude.values.roll / 10.0f;
    r.attitude[1] = attitude.values.pitch / 10.0f;
    r.attitude[2] = attitude.values.yaw / 10.0f;
    r.flightModeFlags = flightModeFlags;
    r.batteryVoltage = getBatteryVoltage();
    r.batteryVoltageLatest = getBatteryVoltageLatest();
    r.amperage = getAmperage();
    r.amperageLatest = getAmperageLatest();
    r.mAhDrawn = getMAhDrawn();
    r.failsafePhase = (uint8_t)failsafePhase();
    r.batteryState = (uint8_t)getBatteryState();
    r.batteryCellCount = getBatteryCellCount();
    lockstepSend(&r, sizeof(r));
}

// The bridge's extension (MBXT): one MSP request through the firmware's own handler.
static void lockstepMsp(machinaReplyExt_t *e)
{
    static bool allocated = false;
    static mspDescriptor_t descriptor;
    if (!allocated) {
        descriptor = mspDescriptorAlloc();
        allocated = true;
    }
    static uint8_t in[sizeof(lockstepExt.mspPayload)];
    static uint8_t out[512];
    const size_t inLen = lockstepExt.mspLen < sizeof(in) ? lockstepExt.mspLen : sizeof(in);
    memcpy(in, lockstepExt.mspPayload, inLen);
    mspPacket_t cmd = { .buf = { .ptr = in, .end = in + inLen }, .cmd = (int16_t)lockstepExt.mspCmd, .result = 0, .flags = 0, .direction = 0 };
    mspPacket_t reply = { .buf = { .ptr = out, .end = out + sizeof(out) }, .cmd = -1, .result = 0, .flags = 0, .direction = 0 };
    mspPostProcessFnPtr post = NULL;
    const mspResult_e result = mspFcProcessCommand(descriptor, &cmd, &reply, &post);
    const size_t n = (size_t)(reply.buf.ptr - out);
    e->mspCmd = (int16_t)lockstepExt.mspCmd;
    e->mspResult = (int16_t)result;
    e->mspLen = (uint16_t)(n < sizeof(e->mspData) ? n : sizeof(e->mspData));
    memcpy(e->mspData, out, e->mspLen);
}

// The bridge's extension (MBXT): the firmware's own state after the step.
static void lockstepFillExt(machinaReplyExt_t *e)
{
    memset(e, 0, sizeof(*e));
    memcpy(e->magic, "MBXT", 4);
    e->version = MACHINA_EXT_VERSION;
    e->size = sizeof(*e);
    e->seq = lockstepExt.seq;
    e->armingFlags = armingFlags;
    e->flightModeFlags = flightModeFlags;
    e->failsafePhase = (uint32_t)failsafePhase();
    e->rxFlags = (isRxReceivingSignal() ? 1u : 0u) | (failsafeIsActive() ? 2u : 0u);
    e->batteryState = (uint32_t)getBatteryState();
    e->cellCount = getBatteryCellCount();
    e->vbatCv = getBatteryVoltage();
    e->vbatLatestCv = getBatteryVoltageLatest();
    e->amperageCa = getAmperage();
    e->amperageLatestCa = getAmperageLatest();
    e->mahDrawn = getMAhDrawn();
    quaternion_t q;
    getQuaternion(&q);
    e->q[0] = q.w;
    e->q[1] = q.x;
    e->q[2] = q.y;
    e->q[3] = q.z;
    for (int a = 0; a < 3; a++) {
        e->attitude[a] = attitude.raw[a];
        e->accADC[a] = acc.accADC.v[a];
        e->setpoint[a] = getSetpointRate(a);
        e->pidSum[a] = pidData[a].Sum;
        e->mixerInput[a] = mixerInputFlu[a];
    }
    e->acc1G = acc.dev.acc_1G;
    for (int a = 0; a < 4; a++) {
        e->rcCommand[a] = rcCommand[a];
    }
    if (lockstepExt.flags & MACHINA_EXT_MSP) {
        lockstepMsp(e);
    }
}

// The bridge's extension (MBXT): a change of the pack's voltage or current is the board's sample
// from this packet on; the battery tasks run at 50 Hz, so the meters are refreshed now rather than
// up to 20 ms later.
static void lockstepInjectBattery(void)
{
    const long cv = lrintf(lockstepExt.batteryV * 100.0f);
    const uint16_t voltage = (uint16_t)(cv < 0 ? 0 : (cv > 65535 ? 65535 : cv));
    const int32_t current = (int32_t)lrintf(lockstepExt.batteryA * 100.0f);
    if (voltage != simulatorBatteryVoltageCv || current != simulatorBatteryCurrentCa) {
        simulatorBatteryVoltageCv = voltage;
        simulatorBatteryCurrentCa = current;
        batteryUpdateVoltage(micros());
        batteryUpdateCurrentMeter(micros());
    }
}

// Wait for the next state packet: version 0 (alone, or with the bridge's MBXT block) or version 1.
// Anything else is reported and dropped on UDP, and refused on the bridge's socket.
static void lockstepReceive(void)
{
    static lockstepDatagram_t d;
    while (true) {
        const int n = lockstepRecv(&d, sizeof(d));
        if (n < 0) {
            continue;  // the simulator owns the clock: wait for it
        }
        int version = -1;
        if (n == (int)sizeof(lockstepStatePacket_t)) {
            version = 0;
            lockstepState = d.v0;
            lockstepHasExt = false;
        } else if (n == (int)LOCKSTEP_V0_EXT_SIZE) {
            machinaStateExt_t ext;
            memcpy(&ext, d.raw + sizeof(lockstepStatePacket_t), sizeof(ext));
            if (memcmp(ext.magic, "MBXT", 4) == 0 && ext.version == MACHINA_EXT_VERSION && ext.size == sizeof(ext)) {
                version = 0;
                lockstepState = d.v0;
                lockstepExt = ext;
                lockstepHasExt = true;
            }
        } else if (n == (int)sizeof(lockstepStateV1_t) && d.v1.magic == LOCKSTEP_MAGIC
                   && d.v1.version == LOCKSTEP_VERSION_1 && d.v1.size == sizeof(lockstepStateV1_t)) {
            version = LOCKSTEP_VERSION_1;
            lockstepStateV1 = d.v1;
            lockstepHasExt = false;
        }
        if (version < 0) {
            if (lockstepSocketPath) {
                fprintf(stderr, "[SITL] refused a state packet of %d bytes\n", n);
                exit(2);
            }
            char what[96];
            snprintf(what, sizeof(what), "dropped a %d-byte datagram that is no state packet", n);
            lockstepError(LOCKSTEP_STATUS_VERSION_ERROR, what);
            continue;
        }
        if (lockstepRunVersion < 0) {
            lockstepRunVersion = version;
        } else if (version != lockstepRunVersion) {
            char what[96];
            snprintf(what, sizeof(what), "a version %d packet in a version %d run", version, lockstepRunVersion);
            lockstepError(LOCKSTEP_STATUS_VERSION_ERROR, what);
        }
        lockstepVersion = version;
        return;
    }
}

static void lockstepTick(void)
{
    static unsigned passes = 0;
    if (lockstepStarted) {
        if (++passes < lockstepPasses) {
            return;
        }
        passes = 0;
    }
    if (lockstepStarted && lockstepVersion == LOCKSTEP_VERSION_1) {
        lockstepReplyV1();
    } else if (lockstepStarted) {
        lockstepReplyPacket_t r;
        memset(&r, 0, sizeof(r));
        r.timestamp = lockstepState.fdm.timestamp;
        for (int i = 0; i < 4; i++) {
            r.motor[i] = lockstepMotorValue[i];
            r.motorHz[i] = getMotorFrequencyHz(i);
            r.notchHz[i] = rpmFilterGetNotchHz(i);
        }
        for (int a = 0; a < 3; a++) {
            r.gyro[a] = gyro.gyroADC[a];
            r.gyroFiltered[a] = gyro.gyroADCf[a];
        }
        r.armingDisableFlags = (uint32_t)getArmingDisableFlags();
        r.armed = ARMING_FLAG(ARMED) ? 1 : 0;
        static uint8_t out[sizeof(lockstepReplyPacket_t) + sizeof(machinaReplyExt_t)];
        memcpy(out, &r, sizeof(r));
        size_t len = sizeof(r);
        if (lockstepHasExt) {
            machinaReplyExt_t e;
            lockstepFillExt(&e);
            memcpy(out + len, &e, sizeof(e));
            len += sizeof(e);
        }
        lockstepSend(out, len);
    }
    lockstepReceive();
    if (lockstepVersion == LOCKSTEP_VERSION_1) {
        lockstepC2Attitude = false;
        lockstepAcceptV1();
        return;
    }
    const int64_t simUs = llround(lockstepState.fdm.timestamp * 1e6);
    if (!lockstepStarted) {
        lockstepOffsetUs = (int64_t)lockstepInitUs - simUs;
        lockstepStarted = true;
    }
    lockstepNowUs = (uint64_t)(simUs + lockstepOffsetUs);
    lockstepC2Attitude = lockstepHasExt && (lockstepExt.flags & MACHINA_EXT_C2_ATTITUDE);
    if (lockstepHasExt) {
        simulatorBatteryDirect = true;  // the bridge's form: the pack's samples, not the virtual ADC's
    }
    updateState(&lockstepState.fdm);
    if (lockstepState.flags & 1) {
        rxUpdateUdpChannels(lockstepState.rc, SIMULATOR_MAX_RC_CHANNELS);
    }
    lockstepInjectErpm();
    if (lockstepHasExt && (lockstepExt.flags & MACHINA_EXT_BATTERY)) {
        lockstepInjectBattery();
    }
}

// stack part
char _estack;
char _Min_Stack_Size;

// virtual EEPROM
static FILE *eepromFd = NULL;

bool loadEEPROMFromFile(void)
{
    if (eepromFd != NULL) {
        fprintf(stderr, "[FLASH_Unlock] eepromFd != NULL\n");
        return false;
    }

    // open or create
    eepromFd = fopen(EEPROM_FILENAME, "r+");
    if (eepromFd != NULL) {
        // obtain file size:
        fseek(eepromFd, 0, SEEK_END);
        size_t lSize = ftell(eepromFd);
        rewind(eepromFd);

        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (n == lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %ld / %ld\n", EEPROM_FILENAME, lSize, sizeof(eepromData));
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s'\n", EEPROM_FILENAME);
            return false;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %ld\n", EEPROM_FILENAME, sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "w+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return false;
        }

        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
            return false;
        }
    }
    return true;
}

void configUnlock(void)
{
    loadEEPROMFromFile();
}

void configLock(void)
{
    // flush & close
    if (eepromFd != NULL) {
        fseek(eepromFd, 0, SEEK_SET);
        fwrite(eepromData, 1, sizeof(eepromData), eepromFd);
        fclose(eepromFd);
        eepromFd = NULL;
        printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
    } else {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
    }
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    STATIC_ASSERT(CONFIG_STREAMER_BUFFER_SIZE == sizeof(uint32_t), "CONFIG_STREAMER_BUFFER_SIZE does not match written size");

    if ((address >= (uintptr_t)eepromData) && (address + sizeof(uint32_t) <= (uintptr_t)ARRAYEND(eepromData))) {
        memcpy((void*)address, buffer, sizeof(config_streamer_buffer_type_t));
        printf("[FLASH_ProgramWord]%p = %08x\n", (void*)address, *((uint32_t*)address));
    } else {
        printf("[FLASH_ProgramWord]%p out of range!\n", (void*)address);
    }
    return CONFIG_RESULT_SUCCESS;
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
    printf("IOConfigGPIO\n");
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
    printf("spektrumBind\n");
}

void debugInit(void)
{
    printf("debugInit\n");
}

void unusedPinsInit(void)
{
    printf("unusedPinsInit\n");
}

void IOHi(IO_t io)
{
    UNUSED(io);
}

void IOLo(IO_t io)
{
    UNUSED(io);
}

void IOInitGlobal(void)
{
    // NOOP
}

IO_t IOGetByTag(ioTag_t tag)
{
    UNUSED(tag);
    return NULL;
}

bool usbCableIsInserted(void)
{
    return false;
}

bool usbCableIsActive(void)
{
    return false;
}

void EXTIInit(void)
{
    // NOOP
}

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig)
{
    UNUSED(pSerialPinConfig);
}

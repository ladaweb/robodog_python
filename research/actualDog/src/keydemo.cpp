#include <unitree/robot/client/client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/ros2_idl/String_.hpp>

// LowState_ (battery, motor temperature, IMU) feeds the safety watcher.
// The header lives in different places depending on the Unitree SDK layout,
// so try the known ones. If none is found the program still builds and runs,
// but the safety watcher is disabled and says so at startup.
// Build with -DKEYDEMO_NO_LOWSTATE to force it off.
#if !defined(KEYDEMO_NO_LOWSTATE) && __has_include(<unitree/go2_idl/LowState_.hpp>)
#include <unitree/go2_idl/LowState_.hpp>
#define KEYDEMO_HAVE_LOWSTATE 1
#elif !defined(KEYDEMO_NO_LOWSTATE) && __has_include(<unitree/idl/go2/LowState_.hpp>)
#include <unitree/idl/go2/LowState_.hpp>
#define KEYDEMO_HAVE_LOWSTATE 1
#else
#define KEYDEMO_HAVE_LOWSTATE 0
#endif

#include <json.hpp>
#include <termio.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <future>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <iostream>
#include <chrono>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <unordered_map>
#include <cmath>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>

#define SlamInfoTopic     "rt/slam_info"
#define SlamKeyInfoTopic  "rt/slam_key_info"
#define LowStateTopic     "rt/lowstate"

using namespace unitree::robot;
using namespace unitree::common;

unsigned char currentKey;

// ===========================================================================
// Tunable parameters
// ===========================================================================

// Arrival test (paper Sec. 3.4): within 0.2 m of the goal for 3 s.
constexpr float ARRIVAL_RADIUS_M = 0.20f;
constexpr int   ARRIVAL_DWELL_S  = 3;
constexpr int   GOAL_TIMEOUT_S   = 120;

// 's' refuses a pose closer than this to any existing waypoint. Two
// waypoints at the same spot make SLAM plan a path from a point to itself.
constexpr float MIN_WAYPOINT_SEPARATION_M = 0.30f;

// Station gating (paper Sec. 5): during a patrol, a QR pose only counts as a
// station record when the robot is within this distance of the marker's
// registered waypoint. Same 0.5 m used for station grouping in Sec. 3.6.
constexpr float STATION_GATE_RADIUS_M = 0.50f;

// Measurement dwell: the run is flagged as disturbed if the robot drifts
// more than this from where the measurement started.
constexpr float MEASURE_MAX_DRIFT_M = 0.10f;

// Safety limits. WARN logs a warning; STOP pauses navigation and ends the
// patrol. Check these against the robot manual before relying on them.
constexpr int    BATTERY_WARN_SOC_PCT = 30;
constexpr int    BATTERY_STOP_SOC_PCT = 20;
constexpr int    MOTOR_TEMP_WARN_C    = 65;
constexpr int    MOTOR_TEMP_STOP_C    = 75;
constexpr float  TILT_WARN_RAD        = 0.35f;   // ~20 deg roll or pitch
constexpr float  TILT_STOP_RAD        = 0.60f;   // ~34 deg roll or pitch
constexpr double LOWSTATE_STALE_S     = 2.0;
constexpr int    HEALTH_LOG_PERIOD_S  = 30;
constexpr int    SAFETY_WARN_REPEAT_S = 30;
constexpr int    NUM_LEG_MOTORS       = 12;

const std::string METRICS_ROOT = "/home/unitree/metrics";

// ===========================================================================
// Helpers
// ===========================================================================

static uint64_t nowNanos() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

// Quote a CSV field only when it needs it (QR text can contain commas/quotes).
static std::string csvEscape(const std::string &s) {
    if (s.find_first_of(",\"\n\r") == std::string::npos) return s;
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += "\"\"";
        else out += c;
    }
    out += "\"";
    return out;
}

static std::string timestampForFilename() {
    std::time_t t = std::time(nullptr);
    std::tm tmLocal{};
    localtime_r(&t, &tmLocal);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tmLocal);
    return std::string(buf);
}

static bool makeDir(const std::string &path) {
    if (mkdir(path.c_str(), 0755) == 0 || errno == EEXIST) return true;
    std::cerr << "[ERROR] Cannot create " << path << ": "
              << std::strerror(errno) << std::endl;
    return false;
}

// Thread-safe CSV file. Rows are flushed every `flushEvery` rows (1 = every
// row) so the file is complete, or nearly so, after Ctrl+C.
class CsvLog {
public:
    bool open(const std::string &path, const std::string &header,
              int flushEveryRows = 1) {
        std::lock_guard<std::mutex> lock(m);
        flushEvery = std::max(1, flushEveryRows);
        f.open(path, std::ios::out | std::ios::trunc);
        if (!f.is_open()) return false;
        f << header << '\n';
        f.flush();
        return true;
    }
    void writeRow(const std::string &row) {
        std::lock_guard<std::mutex> lock(m);
        if (!f.is_open()) return;
        f << row << '\n';
        if (++rows % flushEvery == 0) f.flush();
    }
    void flush() {
        std::lock_guard<std::mutex> lock(m);
        if (f.is_open()) f.flush();
    }
private:
    std::ofstream f;
    std::mutex    m;
    uint64_t      rows = 0;
    int           flushEvery = 1;
};

// Where the robot is in the patrol. loopId/visitInLoop are 1-based;
// 0 means no patrol is running (teaching pass or idle).
struct PatrolProgress {
    int      patrolId      = 0;     // increments on every 'd' press
    int      loopId        = 0;     // which pass through the circuit
    int      visitInLoop   = 0;     // position in the circuit order (A,B,C,B -> 1..4)
    int      visitsPerLoop = 0;
    int      waypointIdx   = -1;    // waypoint currently being navigated to
    uint64_t goalSeq       = 0;
    bool     atStop        = false; // inside the arrival radius of the target
    bool     measuring     = false; // inside a measurement dwell
};

// Latest low-level robot state used by the safety watcher.
struct HealthSnapshot {
    bool  valid = false;
    std::chrono::steady_clock::time_point updated{};
    int   socPct        = -1;
    float voltageV      = 0.0f;
    int   currentMa     = 0;
    int   maxMotorTempC = -128;
    int   hottestMotor  = -1;
    float roll  = 0.0f;
    float pitch = 0.0f;
    float yaw   = 0.0f;
};

class poseDate {
public:
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float q_x = 0.0f;
    float q_y = 0.0f;
    float q_z = 0.0f;
    float q_w = 1.0f;
    int   mode = 0;
    float speed = 0.8f;

    std::string toJsonStr() const {
        nlohmann::json j;
        j["data"]["targetPose"]["x"]   = x;
        j["data"]["targetPose"]["y"]   = y;
        j["data"]["targetPose"]["z"]   = z;
        j["data"]["targetPose"]["q_x"] = q_x;
        j["data"]["targetPose"]["q_y"] = q_y;
        j["data"]["targetPose"]["q_z"] = q_z;
        j["data"]["targetPose"]["q_w"] = q_w;
        j["data"]["mode"]  = mode;
        j["data"]["speed"] = speed;
        return j.dump(4);
    }

    void printInfo() const {
        std::cout << "x:"   << x   << " y:"   << y   << " z:"   << z
                  << " q_x:" << q_x << " q_y:" << q_y
                  << " q_z:" << q_z << " q_w:" << q_w << std::endl;
    }
};

static float planarDist(const poseDate &a, const poseDate &b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

// One QR frame taken while the robot was stopped at the marker's station.
struct VisitSample {
    uint64_t ts = 0;
    poseDate pose;
    bool     measuring   = false;
    float    stationDist = 0.0f;
};

// One QR code. firstPose is the first sighting. lastPose is the latest
// sighting that counts: every sighting during teaching, and during a patrol
// only sightings from within STATION_GATE_RADIUS_M of the marker's station.
class QrPoseRecord {
public:
    std::string qrText;
    poseDate    firstPose;
    poseDate    lastPose;
    uint64_t    firstSeenNs     = 0;
    uint64_t    lastSeenNs      = 0;
    uint64_t    hitCount        = 0;   // every decoded frame
    uint64_t    stationHits     = 0;   // patrol sightings at the station
    uint64_t    offStationHits  = 0;   // patrol sightings away from it
    int         taskIndex       = -1;
    std::string photo;                 // first-sighting photo, relative to the session dir

    nlohmann::json toJson() const {
        nlohmann::json j;
        j["qrText"]         = qrText;
        j["taskIndex"]      = taskIndex;
        j["hitCount"]       = hitCount;
        j["stationHits"]    = stationHits;
        j["offStationHits"] = offStationHits;
        j["firstSeenNs"]    = firstSeenNs;
        j["lastSeenNs"]     = lastSeenNs;
        j["photo"]          = photo;

        auto poseToJson = [](const poseDate &p) {
            nlohmann::json pj;
            pj["x"] = p.x;   pj["y"] = p.y;   pj["z"] = p.z;
            pj["q_x"] = p.q_x; pj["q_y"] = p.q_y;
            pj["q_z"] = p.q_z; pj["q_w"] = p.q_w;
            pj["mode"]  = p.mode;
            pj["speed"] = p.speed;
            return pj;
        };
        j["firstPose"] = poseToJson(firstPose);
        j["lastPose"]  = poseToJson(lastPose);
        return j;
    }
};

namespace unitree::robot::slam {

const std::string TEST_SERVICE_NAME = "slam_operate";
const std::string TEST_API_VERSION  = "1.0.0.1";

const int32_t ROBOT_API_ID_STOP_NODE            = 1901;
const int32_t ROBOT_API_ID_START_MAPPING_PL     = 1801;
const int32_t ROBOT_API_ID_END_MAPPING_PL       = 1802;
const int32_t ROBOT_API_ID_START_RELOCATION_PL  = 1804;
const int32_t ROBOT_API_ID_POSE_NAV_PL          = 1102;
const int32_t ROBOT_API_ID_PAUSE_NAV            = 1201;
const int32_t ROBOT_API_ID_RESUME_NAV           = 1202;

const std::string QR_POSE_FILE = "/home/unitree/qr_poses.json";

// Every CSV starts with the same patrol columns so rows can be joined.
#define PATROL_COLS "timestamp_ns,patrol_id,loop_id,visit_in_loop,visits_per_loop,goal_seq,"

const char *const POSE_CSV_HEADER =
    PATROL_COLS "waypoint_idx,at_stop,measuring,x,y,z,q_x,q_y,q_z,q_w";
const char *const QR_CSV_HEADER =
    PATROL_COLS "target_waypoint_idx,at_stop,measuring,phase,qr_text,event_type,"
    "hit_count,task_index,task_list_locked,"
    "station_dist_m,at_station,nearest_station_idx,nearest_station_dist_m,"
    "x,y,z,q_x,q_y,q_z,q_w,photo";
const char *const NAV_CSV_HEADER =
    PATROL_COLS "waypoint_idx,event,goal_x,goal_y,robot_x,robot_y,robot_z,"
    "dist_to_goal_m,elapsed_s,detail";
const char *const SESSION_CSV_HEADER =
    PATROL_COLS "event,detail";
// One row per marker per station visit: the clean repeatability record.
const char *const VISIT_CSV_HEADER =
    PATROL_COLS "waypoint_idx,qr_text,outcome,frames,measuring_frames,"
    "first_frame_ns,last_frame_ns,"
    "median_x,median_y,median_z,half_range_x,half_range_y,half_range_z,"
    "last_x,last_y,last_z,last_q_x,last_q_y,last_q_z,last_q_w,"
    "median_station_dist_m";

#if KEYDEMO_HAVE_LOWSTATE
using LowState = ::unitree_go::msg::dds_::LowState_;
#endif

class TestClient : public Client {
private:
    ChannelSubscriberPtr<std_msgs::msg::dds_::String_> subSlamInfo;
    ChannelSubscriberPtr<std_msgs::msg::dds_::String_> subSlamKeyInfo;
#if KEYDEMO_HAVE_LOWSTATE
    ChannelSubscriberPtr<LowState> subLowState;
    void lowStateHandler(const void *message);
#endif

    void slamInfoHandler(const void *message);
    void slamKeyInfoHandler(const void *message);

    poseDate curPose;
    std::vector<poseDate>     poseList;
    std::vector<QrPoseRecord> qrPoseList;

    std::atomic<uint64_t> goalSeq{0};
    std::atomic<uint64_t> arrivedSeq{0};
    std::atomic<bool>     threadControl{false};

    std::future<void> futThread;
    std::promise<void> prom;
    std::thread controlThread;

    std::string networkInterface;
    int measureSeconds = 0;   // 0 = no measurement dwell

    std::atomic<bool> qrThreadRunning{false};
    std::atomic<bool> navigationActive{false};
    std::atomic<bool> taskListLocked{false};
    std::thread qrThread;

    std::mutex poseMutex;
    std::mutex taskMutex;

    std::mutex     progressMutex;
    PatrolProgress progress;
    int            patrolCounter = 0;

    // Metrics CSVs, one directory per keyDemo start.
    std::string metricsDir;
    CsvLog poseCsv;
    CsvLog qrCsv;
    CsvLog navCsv;
    CsvLog sessionCsv;
    CsvLog visitCsv;

    // QR frames collected during the current station visit, per marker.
    std::mutex visitMutex;
    uint64_t   visitSeq          = 0;   // goal seq the samples belong to
    uint64_t   lastFinalizedSeq  = 0;   // visits already written
    std::unordered_map<std::string, std::vector<VisitSample>> visitSamples;

    // Safety watcher.
    std::mutex        healthMutex;
    HealthSnapshot    health;
    std::atomic<bool> safetyRunning{false};
    std::atomic<bool> safetyTripped{false};
    std::mutex        tripMutex;
    std::string       safetyTripReason;
    std::thread       safetyThread;

    void openMetrics();
    PatrolProgress getProgress();
    void setProgress(const PatrolProgress &pp);
    std::string progressCols(const PatrolProgress &pp);
    std::string progressTag();
    poseDate getCurPose();
    void logPoseTrace(const poseDate &p);
    void logNavEvent(const PatrolProgress &pp, const char *event,
                     const poseDate &goal, const poseDate &robot,
                     double elapsedS, const std::string &detail = "");
    void logSession(const std::string &event, const std::string &detail = "");

    void runMeasurementDwell(PatrolProgress pp, const poseDate &goal);
    void addVisitSample(const PatrolProgress &pp, const std::string &qrText,
                        const poseDate &pose, float stationDist, uint64_t ts);
    void finalizeVisit(const PatrolProgress &pp, const char *outcome);

    void startSafetyWatcher();
    void stopSafetyWatcher();
    void safetyLoop();
    int  evaluateHealth(const HealthSnapshot &h, std::string &reason);
    std::string healthDetail(const HealthSnapshot &h);
    bool preflightSafetyCheck();

    void startQrScanner();
    void stopQrScanner();
    void qrScanLoop();
    void saveOrUpdatePoseForQr(const std::string &qrText, const cv::Mat &frame);
    std::string saveFirstSightingPhoto(const std::string &qrText, uint64_t ts,
                                       const cv::Mat &frame);
    void saveQrPoseListToFile(bool verbose = true);
    void clearAllSavedPoses();
    void stopRobotNow();

public:
    explicit TestClient(const std::string &netIf, int measureS);
    ~TestClient();

    void Init();
    unsigned char keyDetection();
    unsigned char keyExecute();
    void stopNodeFun();
    void startMappingPlFun();
    void endMappingPlFun();
    void relocationPlFun();
    void taskLoopFun(std::promise<void> &prom);
    void pauseNavFun();
    void resumeNavFun();
    void taskThreadRun();
    void taskThreadStop();
};

TestClient::TestClient(const std::string &netIf, int measureS)
    : Client(TEST_SERVICE_NAME, false), networkInterface(netIf),
      measureSeconds(measureS) {

    subSlamInfo = ChannelSubscriberPtr<std_msgs::msg::dds_::String_>(
        new ChannelSubscriber<std_msgs::msg::dds_::String_>(SlamInfoTopic));
    subSlamInfo->InitChannel(
        std::bind(&TestClient::slamInfoHandler, this, std::placeholders::_1), 1);

    subSlamKeyInfo = ChannelSubscriberPtr<std_msgs::msg::dds_::String_>(
        new ChannelSubscriber<std_msgs::msg::dds_::String_>(SlamKeyInfoTopic));
    subSlamKeyInfo->InitChannel(
        std::bind(&TestClient::slamKeyInfoHandler, this, std::placeholders::_1), 1);

#if KEYDEMO_HAVE_LOWSTATE
    subLowState = ChannelSubscriberPtr<LowState>(
        new ChannelSubscriber<LowState>(LowStateTopic));
    subLowState->InitChannel(
        std::bind(&TestClient::lowStateHandler, this, std::placeholders::_1), 1);
#endif

    std::cout << "*********************** Unitree SLAM Demo ***********************\n";
    std::cout << "---------------          q  w             -----------------\n";
    std::cout << "---------------       a  s  d  f          -----------------\n";
    std::cout << "---------------          z  x             -----------------\n";
    std::cout << "------------------------------------------------------------------\n";
    std::cout << "------------------ q: Start mapping           -------------------\n";
    std::cout << "------------------ w: End mapping             -------------------\n";
    std::cout << "------------------ a: Start relocation        -------------------\n";
    std::cout << "------------------ s: Add pose to task list   -------------------\n";
    std::cout << "------------------ d: Execute task list       -------------------\n";
    std::cout << "------------------ f: Clear task list         -------------------\n";
    std::cout << "------------------ z: Pause navigation        -------------------\n";
    std::cout << "------------------ x: Resume navigation       -------------------\n";
    std::cout << "---------------- Press any other key to stop SLAM ----------------\n";
    std::cout << "------------------------------------------------------------------\n"
              << std::endl;
}

TestClient::~TestClient() {
    stopSafetyWatcher();
    stopQrScanner();
    stopRobotNow();
    logSession("session_end", "");
}

void TestClient::clearAllSavedPoses() {
    std::lock_guard<std::mutex> lock(taskMutex);
    poseList.clear();
    qrPoseList.clear();
    taskListLocked = false;
    std::ofstream out(QR_POSE_FILE);
    if (out.is_open()) {
        out << "[]\n";
        out.close();
    }
    std::cout << "[INFO] Cleared previous task list and QR records. Task list UNLOCKED." << std::endl;
}

void TestClient::Init() {
    SetApiVersion(TEST_API_VERSION);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_POSE_NAV_PL);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_PAUSE_NAV);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_RESUME_NAV);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_STOP_NODE);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_START_MAPPING_PL);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_END_MAPPING_PL);
    UT_ROBOT_CLIENT_REG_API_NO_PROI(ROBOT_API_ID_START_RELOCATION_PL);
    openMetrics();
    clearAllSavedPoses();

    if (measureSeconds > 0)
        std::cout << "[INFO] Measurement dwell: " << measureSeconds
                  << " s at every waypoint arrival." << std::endl;
    else
        std::cout << "[INFO] Measurement dwell OFF (pass seconds as 2nd argument to enable)."
                  << std::endl;

    startSafetyWatcher();
}

// ===========================================================================
// Metrics CSVs
// ===========================================================================

void TestClient::openMetrics() {
    makeDir(METRICS_ROOT);
    metricsDir = METRICS_ROOT + "/session_" + timestampForFilename();
    makeDir(metricsDir);
    makeDir(metricsDir + "/photos");

    struct { CsvLog *log; const char *name; const char *header; int flushEvery; } files[] = {
        {&poseCsv,    "pose_trace.csv",      POSE_CSV_HEADER,    20},  // 10 Hz, flush ~2 s
        {&qrCsv,      "qr_events.csv",       QR_CSV_HEADER,       1},
        {&navCsv,     "nav_events.csv",      NAV_CSV_HEADER,      1},
        {&sessionCsv, "session_summary.csv", SESSION_CSV_HEADER,  1},
        {&visitCsv,   "station_visits.csv",  VISIT_CSV_HEADER,    1},
    };
    for (auto &f : files) {
        std::string path = metricsDir + "/" + f.name;
        if (!f.log->open(path, f.header, f.flushEvery))
            std::cerr << "[ERROR] Failed to open " << path << std::endl;
    }
    std::cout << "\033[36m[METRICS] Logging to " << metricsDir << "\033[0m" << std::endl;

    std::ostringstream d;
    d << "dir=" << metricsDir << " measure_s=" << measureSeconds
      << " lowstate=" << (KEYDEMO_HAVE_LOWSTATE ? "built_in" : "not_built");
    logSession("session_start", d.str());
}

PatrolProgress TestClient::getProgress() {
    std::lock_guard<std::mutex> lock(progressMutex);
    return progress;
}

void TestClient::setProgress(const PatrolProgress &pp) {
    std::lock_guard<std::mutex> lock(progressMutex);
    progress = pp;
}

// The shared leading columns, ending with a comma.
std::string TestClient::progressCols(const PatrolProgress &pp) {
    std::ostringstream s;
    s << nowNanos() << ',' << pp.patrolId << ',' << pp.loopId << ','
      << pp.visitInLoop << ',' << pp.visitsPerLoop << ',' << pp.goalSeq << ',';
    return s.str();
}

// Suffix for console lines, e.g. " [patrol 1 loop 2 visit 3/4]".
std::string TestClient::progressTag() {
    PatrolProgress pp = getProgress();
    if (pp.loopId == 0) return "";
    std::ostringstream s;
    s << " [patrol " << pp.patrolId << " loop " << pp.loopId
      << " visit " << pp.visitInLoop << "/" << pp.visitsPerLoop << "]";
    return s.str();
}

poseDate TestClient::getCurPose() {
    std::lock_guard<std::mutex> lock(poseMutex);
    return curPose;
}

void TestClient::logPoseTrace(const poseDate &p) {
    PatrolProgress pp = getProgress();
    std::ostringstream row;
    row << progressCols(pp) << pp.waypointIdx << ',' << (pp.atStop ? 1 : 0) << ','
        << (pp.measuring ? 1 : 0) << ','
        << std::fixed << std::setprecision(4)
        << p.x << ',' << p.y << ',' << p.z << ','
        << p.q_x << ',' << p.q_y << ',' << p.q_z << ',' << p.q_w;
    poseCsv.writeRow(row.str());
}

void TestClient::logNavEvent(const PatrolProgress &pp, const char *event,
                             const poseDate &goal, const poseDate &robot,
                             double elapsedS, const std::string &detail) {
    std::ostringstream row;
    row << progressCols(pp) << pp.waypointIdx << ',' << event << ','
        << std::fixed << std::setprecision(4)
        << goal.x << ',' << goal.y << ','
        << robot.x << ',' << robot.y << ',' << robot.z << ','
        << planarDist(goal, robot) << ','
        << std::setprecision(2) << elapsedS << ',' << csvEscape(detail);
    navCsv.writeRow(row.str());
}

void TestClient::logSession(const std::string &event, const std::string &detail) {
    std::ostringstream row;
    row << progressCols(getProgress()) << event << ',' << csvEscape(detail);
    sessionCsv.writeRow(row.str());
}

// ===========================================================================
// Safety watcher (battery, motor temperature, IMU)
// ===========================================================================

#if KEYDEMO_HAVE_LOWSTATE
void TestClient::lowStateHandler(const void *message) {
    const LowState &ls = *static_cast<const LowState *>(message);
    HealthSnapshot h;
    h.valid     = true;
    h.updated   = std::chrono::steady_clock::now();
    h.socPct    = static_cast<int>(ls.bms_state().soc());
    h.voltageV  = ls.power_v();
    h.currentMa = static_cast<int>(ls.bms_state().current());
    for (int i = 0; i < NUM_LEG_MOTORS; ++i) {
        int t = static_cast<int>(ls.motor_state()[i].temperature());
        if (t > h.maxMotorTempC) {
            h.maxMotorTempC = t;
            h.hottestMotor  = i;
        }
    }
    h.roll  = ls.imu_state().rpy()[0];
    h.pitch = ls.imu_state().rpy()[1];
    h.yaw   = ls.imu_state().rpy()[2];

    std::lock_guard<std::mutex> lock(healthMutex);
    health = h;
}
#endif

// 0 = ok, 1 = warning, 2 = stop. `reason` lists every limit that was crossed.
int TestClient::evaluateHealth(const HealthSnapshot &h, std::string &reason) {
    int level = 0;
    std::ostringstream r;
    auto add = [&](int l, const std::string &msg) {
        level = std::max(level, l);
        if (r.tellp() > 0) r << "; ";
        r << msg;
    };

    // soc 0 means the BMS field is not filled in (a robot at a real 0 %
    // could not stand), so treat it as unknown instead of stopping.
    if (h.socPct > 0 && h.socPct <= BATTERY_STOP_SOC_PCT)
        add(2, "battery " + std::to_string(h.socPct) + "% <= stop limit " +
               std::to_string(BATTERY_STOP_SOC_PCT) + "%");
    else if (h.socPct > 0 && h.socPct <= BATTERY_WARN_SOC_PCT)
        add(1, "battery " + std::to_string(h.socPct) + "% <= warn limit " +
               std::to_string(BATTERY_WARN_SOC_PCT) + "%");

    if (h.maxMotorTempC >= MOTOR_TEMP_STOP_C)
        add(2, "motor " + std::to_string(h.hottestMotor) + " at " +
               std::to_string(h.maxMotorTempC) + "C >= stop limit " +
               std::to_string(MOTOR_TEMP_STOP_C) + "C");
    else if (h.maxMotorTempC >= MOTOR_TEMP_WARN_C)
        add(1, "motor " + std::to_string(h.hottestMotor) + " at " +
               std::to_string(h.maxMotorTempC) + "C >= warn limit " +
               std::to_string(MOTOR_TEMP_WARN_C) + "C");

    if (!std::isfinite(h.roll) || !std::isfinite(h.pitch)) {
        add(2, "IMU roll/pitch not finite");
    } else {
        float tilt = std::max(std::fabs(h.roll), std::fabs(h.pitch));
        std::ostringstream t;
        t << std::fixed << std::setprecision(2) << "tilt " << tilt << " rad";
        if (tilt >= TILT_STOP_RAD)      add(2, t.str() + " >= stop limit");
        else if (tilt >= TILT_WARN_RAD) add(1, t.str() + " >= warn limit");
    }

    reason = r.str();
    return level;
}

std::string TestClient::healthDetail(const HealthSnapshot &h) {
    double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - h.updated).count();
    std::ostringstream d;
    d << std::fixed << std::setprecision(2)
      << "soc_pct=" << h.socPct << " voltage_v=" << h.voltageV
      << " current_ma=" << h.currentMa
      << " max_motor_temp_c=" << h.maxMotorTempC << " hottest_motor=" << h.hottestMotor
      << " roll_rad=" << h.roll << " pitch_rad=" << h.pitch
      << " data_age_s=" << age;
    return d.str();
}

void TestClient::startSafetyWatcher() {
#if KEYDEMO_HAVE_LOWSTATE
    safetyRunning = true;
    safetyThread = std::thread(&TestClient::safetyLoop, this);
    std::cout << "[SAFETY] Watching battery, motor temperature and IMU on "
              << LowStateTopic << "." << std::endl;
#else
    std::cout << "\033[33m[SAFETY] Built without the LowState_ header: battery, motor "
              << "temperature and IMU are NOT monitored.\033[0m" << std::endl;
#endif
}

void TestClient::stopSafetyWatcher() {
    safetyRunning = false;
    if (safetyThread.joinable()) safetyThread.join();
}

void TestClient::safetyLoop() {
    using clock = std::chrono::steady_clock;
    auto lastHealthLog = clock::now() - std::chrono::seconds(HEALTH_LOG_PERIOD_S);
    auto lastWarnLog   = clock::time_point{};
    std::string lastWarnReason;

    while (safetyRunning) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        HealthSnapshot h;
        {
            std::lock_guard<std::mutex> lock(healthMutex);
            h = health;
        }
        if (!h.valid) continue;

        auto now = clock::now();
        std::string reason;
        int level = evaluateHealth(h, reason);

        double age = std::chrono::duration<double>(now - h.updated).count();
        if (age > LOWSTATE_STALE_S) {
            level = std::max(level, 1);
            std::ostringstream s;
            s << std::fixed << std::setprecision(1)
              << (reason.empty() ? "" : "; ") << "low-state data stale (" << age << " s)";
            reason += s.str();
        }

        if (now - lastHealthLog >= std::chrono::seconds(HEALTH_LOG_PERIOD_S)) {
            logSession("health", healthDetail(h));
            lastHealthLog = now;
        }

        if (!navigationActive.load()) continue;

        if (level == 2 && !safetyTripped.exchange(true)) {
            {
                std::lock_guard<std::mutex> lock(tripMutex);
                safetyTripReason = reason;
            }
            std::cout << "\033[31m[SAFETY] STOP: " << reason
                      << ". Pausing navigation and ending the patrol.\033[0m"
                      << progressTag() << std::endl;
            logSession("safety_stop", reason + " | " + healthDetail(h));
            threadControl = false;   // patrol loop exits and logs it
            pauseNavFun();
        } else if (level == 1 &&
                   (reason != lastWarnReason ||
                    now - lastWarnLog >= std::chrono::seconds(SAFETY_WARN_REPEAT_S))) {
            std::cout << "\033[33m[SAFETY] WARNING: " << reason << "\033[0m"
                      << progressTag() << std::endl;
            logSession("safety_warn", reason + " | " + healthDetail(h));
            lastWarnReason = reason;
            lastWarnLog    = now;
        }
    }
}

// Run before every patrol. Refuses to start if a STOP limit is already
// crossed. If no low-state data is available it warns and lets the patrol
// start, so a missing topic never blocks an experiment silently.
bool TestClient::preflightSafetyCheck() {
#if !KEYDEMO_HAVE_LOWSTATE
    std::cout << "\033[33m[SAFETY] No safety checks for this patrol (built without "
              << "LowState_).\033[0m" << std::endl;
    logSession("preflight_unavailable", "built without LowState_ header");
    return true;
#else
    HealthSnapshot h;
    {
        std::lock_guard<std::mutex> lock(healthMutex);
        h = health;
    }
    double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - h.updated).count();
    if (!h.valid || age > LOWSTATE_STALE_S) {
        std::cout << "\033[33m[SAFETY] No recent data on " << LowStateTopic
                  << ". Patrol starts WITHOUT battery/motor/IMU checks.\033[0m"
                  << std::endl;
        logSession("preflight_unavailable",
                   h.valid ? "low-state data stale" : "no low-state data received");
        return true;
    }

    std::string reason;
    int level = evaluateHealth(h, reason);
    if (level == 2) {
        std::cout << "\033[31m[SAFETY] Patrol NOT started: " << reason << "\033[0m"
                  << std::endl;
        logSession("preflight_refused", reason + " | " + healthDetail(h));
        return false;
    }
    if (level == 1) {
        std::cout << "\033[33m[SAFETY] Starting patrol with warning: " << reason
                  << "\033[0m" << std::endl;
        logSession("preflight_warn", reason + " | " + healthDetail(h));
    } else {
        std::cout << "[SAFETY] Pre-patrol check passed (battery " << h.socPct
                  << "%, hottest motor " << h.maxMotorTempC << "C)." << std::endl;
        logSession("preflight_ok", healthDetail(h));
    }
    return true;
#endif
}

// ===========================================================================
// Patrol
// ===========================================================================

void TestClient::taskThreadRun() {
    if (!preflightSafetyCheck()) return;

    taskThreadStop();
    safetyTripped = false;

    size_t n = 0;
    {
        std::lock_guard<std::mutex> lock(taskMutex);
        n = poseList.size();
    }
    {
        PatrolProgress pp;
        pp.patrolId = ++patrolCounter;
        setProgress(pp);
    }
    navigationActive = true;
    taskListLocked = true;
    std::cout << "[INFO] Task list LOCKED. QR sightings are observation-only." << std::endl;

    int visitsPerLoop = n == 0 ? 0 : (n == 1 ? 1 : static_cast<int>(2 * n - 2));
    std::ostringstream d;
    d << "task_list_size=" << n << " visits_per_loop=" << visitsPerLoop
      << " measure_s=" << measureSeconds;
    logSession("patrol_start", d.str());

    prom = std::promise<void>();
    futThread = prom.get_future();
    controlThread = std::thread(&TestClient::taskLoopFun, this, std::ref(prom));
    controlThread.detach();
}

// Hold still at a station for measureSeconds, with start/end markers.
void TestClient::runMeasurementDwell(PatrolProgress pp, const poseDate &goal) {
    pp.measuring = true;
    setProgress(pp);

    const poseDate startPose = getCurPose();
    const auto t0 = std::chrono::steady_clock::now();
    std::cout << "\033[36m[MEASURE] START at waypoint " << pp.waypointIdx
              << " for " << measureSeconds << " s\033[0m" << progressTag() << std::endl;
    logNavEvent(pp, "measure_start", goal, startPose, 0.0,
                "planned_s=" + std::to_string(measureSeconds));

    float maxDrift = 0.0f;
    bool aborted = false;
    while (true) {
        if (!threadControl) { aborted = true; break; }
        double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        if (elapsed >= measureSeconds) break;
        maxDrift = std::max(maxDrift, planarDist(getCurPose(), startPose));
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const poseDate endPose = getCurPose();
    maxDrift = std::max(maxDrift, planarDist(endPose, startPose));
    double actual = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t0).count();
    bool stationary = maxDrift <= MEASURE_MAX_DRIFT_M;

    std::ostringstream d;
    d << std::fixed << std::setprecision(3)
      << "planned_s=" << measureSeconds << " actual_s=" << actual
      << " max_drift_m=" << maxDrift << " stationary=" << (stationary ? 1 : 0);

    std::ostringstream msg;   // own stream so std::cout formatting is untouched
    msg << (aborted ? "\033[33m[MEASURE] ABORTED" : "\033[36m[MEASURE] END")
        << " at waypoint " << pp.waypointIdx << " after "
        << std::fixed << std::setprecision(1) << actual << " s, max drift "
        << std::setprecision(3) << maxDrift << " m"
        << (stationary ? "" : " (NOT stationary)") << "\033[0m";
    std::cout << msg.str() << progressTag() << std::endl;
    logNavEvent(pp, aborted ? "measure_aborted" : "measure_end", goal, endPose, actual, d.str());

    pp.measuring = false;
    setProgress(pp);
}

// Called from the QR thread for a frame taken at the marker's own station
// while the robot is stopped there. Samples are tied to the goal seq so a
// frame can never leak into the next visit.
void TestClient::addVisitSample(const PatrolProgress &pp, const std::string &qrText,
                                const poseDate &pose, float stationDist, uint64_t ts) {
    std::lock_guard<std::mutex> lock(visitMutex);
    if (pp.goalSeq <= lastFinalizedSeq) return;   // visit already written
    if (pp.goalSeq != visitSeq) {                 // first frame of a new visit
        visitSamples.clear();
        visitSeq = pp.goalSeq;
    }
    VisitSample s;
    s.ts          = ts;
    s.pose        = pose;
    s.measuring   = pp.measuring;
    s.stationDist = stationDist;
    visitSamples[qrText].push_back(s);
}

// Write one station_visits.csv row for every marker registered at this
// visit's waypoint. A marker that was not seen gets frames=0.
void TestClient::finalizeVisit(const PatrolProgress &pp, const char *outcome) {
    std::vector<std::string> markers;
    {
        std::lock_guard<std::mutex> lock(taskMutex);
        for (const auto &rec : qrPoseList)
            if (rec.taskIndex == pp.waypointIdx) markers.push_back(rec.qrText);
    }

    std::unordered_map<std::string, std::vector<VisitSample>> samples;
    {
        std::lock_guard<std::mutex> lock(visitMutex);
        if (visitSeq == pp.goalSeq) samples.swap(visitSamples);
        visitSamples.clear();
        lastFinalizedSeq = std::max(lastFinalizedSeq, pp.goalSeq);
    }

    auto median = [](std::vector<float> v) {
        std::sort(v.begin(), v.end());
        size_t n = v.size();
        return n % 2 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
    };
    auto halfRange = [](const std::vector<float> &v) {
        auto mm = std::minmax_element(v.begin(), v.end());
        return 0.5f * (*mm.second - *mm.first);
    };

    for (const auto &qrText : markers) {
        const std::vector<VisitSample> &s = samples[qrText];

        std::ostringstream row;
        row << progressCols(pp) << pp.waypointIdx << ',' << csvEscape(qrText) << ','
            << outcome << ',' << s.size() << ',';

        if (s.empty()) {
            // measuring_frames, first/last ns, 3 medians, 3 half-ranges,
            // 7 last-pose fields, median station distance: all empty.
            row << "0" << std::string(16, ',');
            visitCsv.writeRow(row.str());
            std::cout << "\033[33m[VISIT] waypoint " << pp.waypointIdx << " " << qrText
                      << ": not seen while stopped (" << outcome << ")\033[0m"
                      << progressTag() << std::endl;
            continue;
        }

        std::vector<float> xs, ys, zs, ds;
        size_t measuringFrames = 0;
        for (const auto &v : s) {
            xs.push_back(v.pose.x);
            ys.push_back(v.pose.y);
            zs.push_back(v.pose.z);
            ds.push_back(v.stationDist);
            if (v.measuring) ++measuringFrames;
        }
        const VisitSample &last = s.back();   // last frame in view (Eq. 2)

        row << measuringFrames << ',' << s.front().ts << ',' << last.ts << ','
            << std::fixed << std::setprecision(4)
            << median(xs) << ',' << median(ys) << ',' << median(zs) << ','
            << halfRange(xs) << ',' << halfRange(ys) << ',' << halfRange(zs) << ','
            << last.pose.x << ',' << last.pose.y << ',' << last.pose.z << ','
            << last.pose.q_x << ',' << last.pose.q_y << ','
            << last.pose.q_z << ',' << last.pose.q_w << ','
            << median(ds);
        visitCsv.writeRow(row.str());

        std::ostringstream msg;
        msg << std::fixed << std::setprecision(3)
            << "[VISIT] waypoint " << pp.waypointIdx << " " << qrText << ": "
            << s.size() << " frames, median x=" << median(xs) << " y=" << median(ys)
            << " (" << outcome << ")";
        std::cout << msg.str() << progressTag() << std::endl;
    }
}

void TestClient::taskLoopFun(std::promise<void> &prom) {
    std::string data;
    threadControl = true;

    std::vector<poseDate> waypoints;
    {
        std::lock_guard<std::mutex> lock(taskMutex);
        waypoints = poseList;
    }

    const int n = static_cast<int>(waypoints.size());
    std::cout << "task list num:" << n << std::endl;
    if (n == 0) {
        navigationActive = false;
        logSession("patrol_end", "loops_completed=0 reason=empty_task_list");
        prom.set_value();
        return;
    }

    std::vector<int> order;
    order.reserve(2 * n);
    for (int i = 0; i < n; ++i) order.push_back(i);
    for (int i = n - 2; i >= 1; --i) order.push_back(i);

    const int visitsPerLoop = static_cast<int>(order.size());
    const int patrolId      = getProgress().patrolId;
    int loopsCompleted      = 0;
    std::string endReason   = "operator_stop";

    auto stopDetail = [&]() -> std::string {
        if (!safetyTripped.load()) return "operator stop";
        std::lock_guard<std::mutex> lock(tripMutex);
        return "safety stop: " + safetyTripReason;
    };

    size_t step = 0;
    while (threadControl) {
        int idx = order[step % order.size()];
        const poseDate &goal = waypoints[idx];

        uint64_t mySeq = goalSeq.fetch_add(1) + 1;

        PatrolProgress pp;
        pp.patrolId      = patrolId;
        pp.loopId        = static_cast<int>(step / order.size()) + 1;
        pp.visitInLoop   = static_cast<int>(step % order.size()) + 1;
        pp.visitsPerLoop = visitsPerLoop;
        pp.waypointIdx   = idx;
        pp.goalSeq       = mySeq;
        setProgress(pp);

        std::cout << "[NAV] Dispatching goal seq=" << mySeq
                  << " to waypoint idx=" << idx
                  << " (x=" << goal.x
                  << ", y=" << goal.y << ")"
                  << progressTag() << std::endl;
        logNavEvent(pp, "dispatch", goal, getCurPose(), 0.0);

        int32_t statusCode = Call(ROBOT_API_ID_POSE_NAV_PL, goal.toJsonStr(), data);

        std::cout << "[NAV] Call returned statusCode:" << statusCode
                  << " data:" << data << std::endl;

        if (statusCode != 0) {
            std::cout << "\033[31m[NAV] Nonzero status, aborting patrol.\033[0m"
                      << std::endl;
            logNavEvent(pp, "nav_call_failed", goal, getCurPose(), 0.0,
                        "statusCode=" + std::to_string(statusCode));
            endReason = "nav_call_failed";
            break;
        }

        auto start         = std::chrono::steady_clock::now();
        auto deadline      = start + std::chrono::seconds(GOAL_TIMEOUT_S);
        auto lastHeartbeat = start;
        auto insideSince   = std::chrono::steady_clock::time_point::max();

        bool distanceArrived = false;
        while (threadControl && arrivedSeq.load() < mySeq && !distanceArrived) {
            auto now = std::chrono::steady_clock::now();
            double elapsedS = std::chrono::duration<double>(now - start).count();

            poseDate p = getCurPose();
            float dist = planarDist(p, goal);

            if (now > deadline) {
                std::cout << "\033[31m[NAV] Timeout " << GOAL_TIMEOUT_S << "s on seq=" << mySeq
                          << " waypoint=" << idx << "\033[0m"
                          << progressTag() << std::endl;
                logNavEvent(pp, "timeout", goal, p, elapsedS);
                break;
            }

            if (dist <= ARRIVAL_RADIUS_M) {
                if (insideSince == std::chrono::steady_clock::time_point::max()) {
                    insideSince = now;
                    std::cout << "[NAV] Robot within " << dist
                              << "m of waypoint " << idx
                              << ", starting dwell timer" << std::endl;
                    pp.atStop = true;
                    setProgress(pp);
                    logNavEvent(pp, "dwell_start", goal, p, elapsedS);
                }
                auto dwell = std::chrono::duration_cast<std::chrono::seconds>(
                    now - insideSince).count();
                if (dwell >= ARRIVAL_DWELL_S) {
                    std::cout << "[NAV] Distance-based arrival: "
                              << "within " << ARRIVAL_RADIUS_M << "m of waypoint "
                              << idx << " for " << dwell << "s. Advancing." << std::endl;
                    distanceArrived = true;
                    break;
                }
            } else {
                if (insideSince != std::chrono::steady_clock::time_point::max()) {
                    std::cout << "[NAV] Robot moved outside " << ARRIVAL_RADIUS_M
                              << "m (dist=" << dist << "m). Reset dwell." << std::endl;
                    pp.atStop = false;
                    setProgress(pp);
                    logNavEvent(pp, "dwell_reset", goal, p, elapsedS);
                    insideSince = std::chrono::steady_clock::time_point::max();
                }
            }

            if (std::chrono::duration_cast<std::chrono::seconds>(
                    now - lastHeartbeat).count() >= 10) {
                auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                    now - start).count();
                std::cout << "[NAV] Still waiting for arrival on seq=" << mySeq
                          << " waypoint=" << idx
                          << " (elapsed " << elapsed << "s, dist=" << dist << "m)"
                          << progressTag() << std::endl;
                logNavEvent(pp, "pending", goal, p, elapsedS);
                lastHeartbeat = now;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        double goalElapsedS = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();

        if (!threadControl) {
            logNavEvent(pp, "stopped", goal, getCurPose(), goalElapsedS,
                        stopDetail() + ", goal in progress");
            finalizeVisit(pp, "stopped");
            break;
        }

        bool arrived = false;
        if (arrivedSeq.load() >= mySeq) {
            std::cout << "[NAV] Arrived at waypoint " << idx
                      << " (seq=" << mySeq << ", via SLAM confirmation)"
                      << progressTag() << std::endl;
            logNavEvent(pp, "arrived", goal, getCurPose(), goalElapsedS, "slam_task_result");
            arrived = true;
        } else if (distanceArrived) {
            std::cout << "[NAV] Arrived at waypoint " << idx
                      << " (seq=" << mySeq << ", via distance fallback)"
                      << progressTag() << std::endl;
            logNavEvent(pp, "arrived", goal, getCurPose(), goalElapsedS, "distance_dwell");
            arrivedSeq.store(mySeq);
            arrived = true;
        }

        if (arrived && measureSeconds > 0) {
            runMeasurementDwell(pp, goal);
            if (!threadControl) {        // measure_aborted row marks the stop
                finalizeVisit(pp, "stopped_during_measurement");
                break;
            }
        }
        finalizeVisit(pp, arrived ? "arrived" : "timeout");

        if (pp.visitInLoop == visitsPerLoop) {
            ++loopsCompleted;
            std::cout << "[NAV] Completed loop " << pp.loopId
                      << " of patrol " << patrolId << std::endl;
            logNavEvent(pp, "loop_complete", goal, getCurPose(), 0.0);
        }
        ++step;
    }

    if (endReason == "operator_stop" && safetyTripped.load()) endReason = "safety_stop";
    logSession("patrol_end", "loops_completed=" + std::to_string(loopsCompleted) +
                             " reason=" + endReason);
    {
        PatrolProgress idle;
        idle.patrolId = patrolId;
        setProgress(idle);
    }
    navigationActive = false;
    prom.set_value();
    std::cout << "------>>> Execute task finished <<<------" << std::endl;
}

void TestClient::taskThreadStop() {
    threadControl = false;
    navigationActive = false;
    if (futThread.valid()) {
        auto status = futThread.wait_for(std::chrono::milliseconds(0));
        if (status != std::future_status::ready) futThread.wait();
    }
}

void TestClient::stopRobotNow() {
    threadControl = false;
    navigationActive = false;
    pauseNavFun();
    taskThreadStop();
    stopNodeFun();
    std::cout << "[INFO] Stop requested: robot halted." << std::endl;
}

// ===========================================================================
// SLAM callbacks and service calls
// ===========================================================================

void TestClient::slamInfoHandler(const void *message) {
    std_msgs::msg::dds_::String_ currentMsg = *(std_msgs::msg::dds_::String_ *)message;
    nlohmann::json jsonData = nlohmann::json::parse(currentMsg.data());

    if (jsonData["errorCode"] != 0) {
        std::cout << "\033[33m" << jsonData["info"] << "\033[0m" << std::endl;
        return;
    }
    if (jsonData["type"] == "pos_info") {
        poseDate snapshot;
        {
            std::lock_guard<std::mutex> lock(poseMutex);
            curPose.x   = jsonData["data"]["currentPose"]["x"];
            curPose.y   = jsonData["data"]["currentPose"]["y"];
            curPose.z   = jsonData["data"]["currentPose"]["z"];
            curPose.q_x = jsonData["data"]["currentPose"]["q_x"];
            curPose.q_y = jsonData["data"]["currentPose"]["q_y"];
            curPose.q_z = jsonData["data"]["currentPose"]["q_z"];
            curPose.q_w = jsonData["data"]["currentPose"]["q_w"];
            snapshot = curPose;
        }
        logPoseTrace(snapshot);
    }
}

void TestClient::slamKeyInfoHandler(const void *message) {
    std_msgs::msg::dds_::String_ currentMsg = *(std_msgs::msg::dds_::String_ *)message;
    nlohmann::json jsonData = nlohmann::json::parse(currentMsg.data());

    if (jsonData["errorCode"] != 0) {
        std::cout << "\033[33m" << jsonData["info"] << "\033[0m" << std::endl;
        return;
    }
    if (jsonData["type"] != "task_result") return;

    std::string node = jsonData["data"].value("targetNodeName", std::string());
    bool arrived = jsonData["data"]["is_arrived"];

    uint64_t currentGoal = goalSeq.load();
    uint64_t currentArr  = arrivedSeq.load();

    if (currentArr >= currentGoal) {
        std::cout << "[NAV] Ignoring task_result (no outstanding goal). node=" << node << std::endl;
        return;
    }

    if (arrived) {
        arrivedSeq.store(currentGoal);
        std::cout << "I arrived " << node << " (matched seq=" << currentGoal << ")" << std::endl;
    } else {
        std::cout << "I not arrived " << node << " Please help me!! (T_T)" << std::endl;
        arrivedSeq.store(currentGoal);
    }
}

void TestClient::stopNodeFun() {
    std::string parameter = R"({"data": {}})";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_STOP_NODE, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;
}

void TestClient::startMappingPlFun() {
    std::string parameter = R"({"data": {"slam_type": "indoor"}})";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_START_MAPPING_PL, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;
}

void TestClient::endMappingPlFun() {
    std::string parameter = R"({"data": {"address": "/home/unitree/test.pcd"}})";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_END_MAPPING_PL, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;
}

void TestClient::relocationPlFun() {
    std::string parameter = R"({
        "data": {
            "x": 0.0, "y": 0.0, "z": 0.0,
            "q_x": 0.0, "q_y": 0.0, "q_z": 0.0, "q_w": 1.0,
            "address": "/home/unitree/test.pcd"
        }
    })";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_START_RELOCATION_PL, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;

    if (statusCode != 0) {
        logSession("relocation", "rejected statusCode=" + std::to_string(statusCode));
        return;
    }

    std::this_thread::sleep_for(std::chrono::seconds(2));

    poseDate p = getCurPose();
    double dist = std::sqrt(p.x * p.x + p.y * p.y);
    std::cout << "\033[36m[DIAG-POSE] after reloc: x=" << p.x
              << " y=" << p.y << " z=" << p.z
              << " dist_from_origin=" << dist << "m\033[0m" << std::endl;

    std::ostringstream d;
    d << std::fixed << std::setprecision(4)
      << "x=" << p.x << " y=" << p.y << " dist_from_origin_m=" << dist;

    if (dist > 0.5) {
        std::cout << "\033[31m[WARN] Relocalization suspect ("
                  << dist << "m from origin). QR scanning NOT enabled.\033[0m" << std::endl;
        logSession("relocation", "rejected " + d.str());
        return;
    }
    std::cout << "[INFO] Relocation verified. QR scanning enabled. Task list UNLOCKED." << std::endl;
    logSession("relocation", "accepted " + d.str());
    taskListLocked = false;
    startQrScanner();
}

void TestClient::pauseNavFun() {
    std::string parameter = R"({"data": {}})";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_PAUSE_NAV, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;
}

void TestClient::resumeNavFun() {
    std::string parameter = R"({"data": {}})";
    std::string data;
    int32_t statusCode = Call(ROBOT_API_ID_RESUME_NAV, parameter, data);
    std::cout << "statusCode:" << statusCode << std::endl;
    std::cout << "data:" << data << std::endl;
}

// ===========================================================================
// QR detection
// ===========================================================================

void TestClient::startQrScanner() {
    if (qrThreadRunning) {
        std::cout << "[INFO] QR scanner already running." << std::endl;
        return;
    }
    qrThreadRunning = true;
    qrThread = std::thread(&TestClient::qrScanLoop, this);
}

void TestClient::stopQrScanner() {
    qrThreadRunning = false;
    if (qrThread.joinable()) qrThread.join();
}

void TestClient::saveQrPoseListToFile(bool verbose) {
    nlohmann::json j = nlohmann::json::array();
    for (const auto &rec : qrPoseList) j.push_back(rec.toJson());

    std::ofstream out(QR_POSE_FILE);
    if (!out.is_open()) {
        std::cerr << "[ERROR] Failed to open " << QR_POSE_FILE << std::endl;
        return;
    }
    out << std::setw(4) << j << std::endl;
    out.close();
    if (verbose) {
        std::cout << "[INFO] Saved QR poses to " << QR_POSE_FILE << std::endl;
    }
}

// Save the raw camera frame of a marker's first sighting as a JPEG.
// Returns the path relative to the session directory, or "" on failure.
std::string TestClient::saveFirstSightingPhoto(const std::string &qrText, uint64_t ts,
                                               const cv::Mat &frame) {
    if (frame.empty()) return "";
    std::string safe;
    for (char c : qrText) {
        bool ok = std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_';
        safe += ok ? c : '_';
        if (safe.size() >= 40) break;
    }
    if (safe.empty()) safe = "qr";
    const std::string rel = "photos/qr_" + safe + "_" + std::to_string(ts) + ".jpg";
    try {
        if (cv::imwrite(metricsDir + "/" + rel, frame)) return rel;
    } catch (const cv::Exception &e) {
        std::cerr << "[ERROR] Photo save failed: " << e.what() << std::endl;
        return "";
    }
    std::cerr << "[ERROR] Photo save failed: " << metricsDir << "/" << rel << std::endl;
    return "";
}

void TestClient::saveOrUpdatePoseForQr(const std::string &qrText, const cv::Mat &frame) {
    poseDate poseSnapshot = getCurPose();
    uint64_t ts = nowNanos();

    static std::mutex logMutex;
    static std::unordered_map<std::string, uint64_t> lastLogNs;
    bool shouldLog = false;
    {
        std::lock_guard<std::mutex> lg(logMutex);
        auto it = lastLogNs.find(qrText);
        if (it == lastLogNs.end() ||
            (ts - it->second) >= 5ULL * 1000000000ULL) {
            shouldLog = true;
            lastLogNs[qrText] = ts;
        }
    }

    std::lock_guard<std::mutex> lock(taskMutex);
    const bool locked = taskListLocked.load();

    // Distance to this marker's own station and to the nearest station.
    // Caller holds taskMutex.
    auto writeQrRow = [&](const char *eventType, uint64_t hitCount, int taskIndex,
                          const std::string &photo = std::string()) {
        float stationDist = -1.0f;
        if (taskIndex >= 0 && taskIndex < static_cast<int>(poseList.size()))
            stationDist = planarDist(poseSnapshot, poseList[taskIndex]);
        int   nearestIdx  = -1;
        float nearestDist = -1.0f;
        for (int i = 0; i < static_cast<int>(poseList.size()); ++i) {
            float d = planarDist(poseSnapshot, poseList[i]);
            if (nearestIdx < 0 || d < nearestDist) { nearestIdx = i; nearestDist = d; }
        }
        bool atStation = stationDist >= 0.0f && stationDist <= STATION_GATE_RADIUS_M;

        PatrolProgress pp = getProgress();
        const char *phase = navigationActive.load() ? "patrol"
                          : locked                  ? "locked_idle"
                                                    : "teaching";
        std::ostringstream row;
        row << progressCols(pp) << pp.waypointIdx << ',' << (pp.atStop ? 1 : 0) << ','
            << (pp.measuring ? 1 : 0) << ','
            << phase << ',' << csvEscape(qrText) << ',' << eventType << ','
            << hitCount << ',' << taskIndex << ',' << (locked ? 1 : 0) << ','
            << std::fixed << std::setprecision(4);
        if (stationDist >= 0.0f) row << stationDist;
        row << ',' << (atStation ? 1 : 0) << ',' << nearestIdx << ',';
        if (nearestDist >= 0.0f) row << nearestDist;
        row << ',' << poseSnapshot.x << ',' << poseSnapshot.y << ',' << poseSnapshot.z << ','
            << poseSnapshot.q_x << ',' << poseSnapshot.q_y << ','
            << poseSnapshot.q_z << ',' << poseSnapshot.q_w << ',' << csvEscape(photo);
        qrCsv.writeRow(row.str());
        return std::make_pair(atStation, stationDist);
    };

    for (auto &rec : qrPoseList) {
        if (rec.qrText == qrText) {
            rec.hitCount += 1;
            bool hasStation = rec.taskIndex >= 0 &&
                              rec.taskIndex < static_cast<int>(poseList.size());

            if (!locked) {
                // Teaching pass: the waypoint follows the marker (Eq. 2).
                rec.lastPose   = poseSnapshot;
                rec.lastSeenNs = ts;
                if (hasStation) poseList[rec.taskIndex] = poseSnapshot;
                writeQrRow("repeat", rec.hitCount, rec.taskIndex);
                if (shouldLog) {
                    std::cout << "[QR DETECTED] " << qrText
                              << " (hit #" << rec.hitCount << ")"
                              << progressTag() << std::endl;
                    poseSnapshot.printInfo();
                }
                saveQrPoseListToFile(shouldLog);
                return;
            }

            // Patrol: station gating. Every sighting goes to the CSV with
            // at_station, but only station sightings update the record.
            auto gate = writeQrRow(hasStation ? "repeat" : "repeat_no_station",
                                   rec.hitCount, rec.taskIndex);
            bool counts = gate.first || !hasStation;
            if (counts) {
                rec.lastPose   = poseSnapshot;
                rec.lastSeenNs = ts;
            }
            // Per-visit record: only frames taken while the robot is
            // stopped at THIS marker's own station during a patrol.
            if (hasStation && gate.first && navigationActive.load()) {
                PatrolProgress pp = getProgress();
                if (pp.waypointIdx == rec.taskIndex && (pp.atStop || pp.measuring))
                    addVisitSample(pp, qrText, poseSnapshot, gate.second, ts);
            }
            if (hasStation) {
                if (gate.first) rec.stationHits += 1;
                else            rec.offStationHits += 1;
            }
            if (shouldLog) {
                std::cout << "[QR DETECTED] " << qrText
                          << " (hit #" << rec.hitCount << ")";
                if (hasStation && !gate.first)
                    std::cout << " off-station, " << gate.second
                              << "m from its waypoint: pose not recorded";
                std::cout << progressTag() << std::endl;
                poseSnapshot.printInfo();
            }
            saveQrPoseListToFile(shouldLog && counts);
            return;
        }
    }

    if (locked) {
        QrPoseRecord newRec;
        newRec.qrText      = qrText;
        newRec.firstPose   = poseSnapshot;
        newRec.lastPose    = poseSnapshot;
        newRec.firstSeenNs = ts;
        newRec.lastSeenNs  = ts;
        newRec.hitCount    = 1;
        newRec.taskIndex   = -1;
        newRec.photo       = saveFirstSightingPhoto(qrText, ts, frame);
        qrPoseList.push_back(newRec);
        writeQrRow("first_locked", newRec.hitCount, newRec.taskIndex, newRec.photo);
        std::cout << "[QR DETECTED] " << qrText
                  << " (observation only, task list locked)"
                  << progressTag() << std::endl;
        if (!newRec.photo.empty())
            std::cout << "[QR PHOTO] " << metricsDir << "/" << newRec.photo << std::endl;
        poseSnapshot.printInfo();
        saveQrPoseListToFile(true);
        return;
    }

    QrPoseRecord newRec;
    newRec.qrText      = qrText;
    newRec.firstPose   = poseSnapshot;
    newRec.lastPose    = poseSnapshot;
    newRec.firstSeenNs = ts;
    newRec.lastSeenNs  = ts;
    newRec.hitCount    = 1;
    newRec.taskIndex   = static_cast<int>(poseList.size());
    newRec.photo       = saveFirstSightingPhoto(qrText, ts, frame);
    poseList.push_back(poseSnapshot);
    qrPoseList.push_back(newRec);
    writeQrRow("first_added", newRec.hitCount, newRec.taskIndex, newRec.photo);

    std::cout << "[QR DETECTED] " << qrText << " (first sighting, added to task list)" << std::endl;
    if (!newRec.photo.empty())
        std::cout << "[QR PHOTO] " << metricsDir << "/" << newRec.photo << std::endl;
    poseSnapshot.printInfo();
    saveQrPoseListToFile(true);
}

void TestClient::qrScanLoop() {
    std::string pipeline =
        "udpsrc address=230.1.1.1 port=1720 multicast-iface=" + networkInterface +
        " ! queue"
        " ! application/x-rtp, media=video, encoding-name=H264"
        " ! rtph264depay"
        " ! h264parse"
        " ! avdec_h264"
        " ! videoconvert"
        " ! video/x-raw,format=BGR"
        " ! appsink drop=1 sync=false";

    std::cout << "[INFO] Opening QR GStreamer pipeline" << std::endl;

    cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);
    if (!cap.isOpened()) {
        std::cerr << "[ERROR] Failed to open QR video stream." << std::endl;
        qrThreadRunning = false;
        return;
    }

    cv::QRCodeDetector qrDetector;
    uint64_t frameCount = 0;
    auto lastStatus = std::chrono::steady_clock::now();

    std::cout << "[INFO] QR detection thread started." << std::endl;

    while (qrThreadRunning) {
        cv::Mat frame;
        if (!cap.read(frame) || frame.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        frameCount++;

        cv::Mat points;
        std::string qrText = qrDetector.detectAndDecode(frame, points);

        if (!qrText.empty()) {
            saveOrUpdatePoseForQr(qrText, frame);
        }

        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - lastStatus).count() >= 10) {
            std::cout << "[INFO] QR stream active, processed frames: " << frameCount << std::endl;
            lastStatus = now;
        }
    }
    cap.release();
    std::cout << "[INFO] QR detection thread stopped." << std::endl;
}

// ===========================================================================
// Keyboard
// ===========================================================================

unsigned char TestClient::keyDetection() {
    termios tms_old, tms_new;
    tcgetattr(0, &tms_old);
    tms_new = tms_old;
    tms_new.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(0, TCSANOW, &tms_new);
    unsigned char ch = getchar();
    tcsetattr(0, TCSANOW, &tms_old);
    std::cout << "\033[1;32m" << "Key " << ch << " pressed." << "\033[0m" << std::endl;
    return ch;
}

unsigned char TestClient::keyExecute() {
    unsigned char currentKey;
    while (true) {
        currentKey = keyDetection();
        logSession("key_press", std::string(1, static_cast<char>(currentKey)));
        switch (currentKey) {
        case 'q':
            startMappingPlFun();
            break;
        case 'w':
            endMappingPlFun();
            break;
        case 'a':
            relocationPlFun();
            break;
        case 's': {
            poseDate snapshot = getCurPose();
            bool added = false;
            {
                std::lock_guard<std::mutex> taskLock(taskMutex);
                // Refuse a pose that duplicates an existing waypoint. Two
                // waypoints at the same spot make SLAM spend minutes planning
                // a path from a point to itself.
                int   closeIdx  = -1;
                float closeDist = 0.0f;
                for (int i = 0; i < static_cast<int>(poseList.size()); ++i) {
                    float d = planarDist(snapshot, poseList[i]);
                    if (d < MIN_WAYPOINT_SEPARATION_M && (closeIdx < 0 || d < closeDist)) {
                        closeIdx  = i;
                        closeDist = d;
                    }
                }
                if (closeIdx >= 0) {
                    std::cout << "\033[31m[WARN] New pose is only " << closeDist
                              << "m from waypoint #" << closeIdx
                              << " (minimum " << MIN_WAYPOINT_SEPARATION_M
                              << "m). Not adding. Move the robot first, then press 's' again."
                              << "\033[0m" << std::endl;
                    std::ostringstream d;
                    d << "dist_m=" << closeDist << " near_waypoint=" << closeIdx;
                    logSession("waypoint_rejected", d.str());
                } else {
                    poseList.push_back(snapshot);
                    added = true;
                    std::cout << "[INFO] Added waypoint #" << (poseList.size() - 1)
                              << " (" << poseList.size() << " total)" << std::endl;
                    std::ostringstream d;
                    d << std::fixed << std::setprecision(4)
                      << "waypoint=" << (poseList.size() - 1)
                      << " x=" << snapshot.x << " y=" << snapshot.y;
                    logSession("waypoint_added", d.str());
                }
            }
            if (added) snapshot.printInfo();
            break;
        }
        case 'd':
            taskThreadRun();
            break;
        case 'f':
            clearAllSavedPoses();
            std::cout << "Clear task list" << std::endl;
            break;
        case 'z':
            pauseNavFun();
            break;
        case 'x':
            resumeNavFun();
            break;
        default:
            stopRobotNow();
            break;
        }
    }
}

} // namespace unitree::robot::slam

int main(int argc, const char **argv) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " networkInterface [measure_seconds]\n"
                  << "  measure_seconds: hold still this long at every waypoint\n"
                  << "                   arrival (e.g. 60). Omit or 0 for no dwell."
                  << std::endl;
        exit(-1);
    }

    int measureS = 0;
    if (argc >= 3) {
        char *end = nullptr;
        long v = std::strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || v < 0 || v > 3600) {
            std::cerr << "[ERROR] measure_seconds must be a whole number from 0 to 3600."
                      << std::endl;
            exit(-1);
        }
        measureS = static_cast<int>(v);
    }

    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    unitree::robot::slam::TestClient tc(argv[1], measureS);
    tc.Init();
    tc.SetTimeout(10.0f);
    tc.keyExecute();
    return 0;
}

#include <unitree/robot/client/client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/ros2_idl/String_.hpp>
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
#include <cerrno>
#include <cstring>
#include <ctime>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>

#define SlamInfoTopic     "rt/slam_info"
#define SlamKeyInfoTopic  "rt/slam_key_info"

using namespace unitree::robot;
using namespace unitree::common;

unsigned char currentKey;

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

// Thread-safe CSV file. Every row is flushed so the file is complete even
// when the run is ended with Ctrl+C.
class CsvLog {
public:
    bool open(const std::string &path, const std::string &header) {
        std::lock_guard<std::mutex> lock(m);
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
        f.flush();
    }
private:
    std::ofstream f;
    std::mutex m;
};

// Where the robot is in the patrol. loopId/visitInLoop are 1-based;
// 0 means no patrol is running (teaching pass or idle).
struct PatrolProgress {
    int      patrolId      = 0;   // increments on every 'd' press
    int      loopId        = 0;   // which pass through the circuit
    int      visitInLoop   = 0;   // position in the circuit order (A,B,C,B -> 1..4)
    int      visitsPerLoop = 0;
    int      waypointIdx   = -1;  // waypoint currently being navigated to
    uint64_t goalSeq       = 0;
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

class QrPoseRecord {
public:
    std::string qrText;
    poseDate    firstPose;
    poseDate    lastPose;
    uint64_t    firstSeenNs = 0;
    uint64_t    lastSeenNs  = 0;
    uint64_t    hitCount    = 0;
    int         taskIndex   = -1;

    nlohmann::json toJson() const {
        nlohmann::json j;
        j["qrText"]      = qrText;
        j["taskIndex"]   = taskIndex;
        j["hitCount"]    = hitCount;
        j["firstSeenNs"] = firstSeenNs;
        j["lastSeenNs"]  = lastSeenNs;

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
const std::string CSV_LOG_DIR  = "/home/unitree/keydemo_logs";

const char *NAV_CSV_HEADER =
    "wall_time_ns,patrol_id,loop_id,visit_in_loop,visits_per_loop,goal_seq,"
    "waypoint_idx,event,x,y,z,dist_m,elapsed_s,note";
const char *QR_CSV_HEADER =
    "wall_time_ns,patrol_id,loop_id,visit_in_loop,visits_per_loop,goal_seq,"
    "target_waypoint_idx,phase,qr_text,hit_count,task_index,"
    "x,y,z,q_x,q_y,q_z,q_w";

class TestClient : public Client {
private:
    ChannelSubscriberPtr<std_msgs::msg::dds_::String_> subSlamInfo;
    ChannelSubscriberPtr<std_msgs::msg::dds_::String_> subSlamKeyInfo;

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

    std::atomic<bool> qrThreadRunning{false};
    std::atomic<bool> navigationActive{false};
    std::atomic<bool> taskListLocked{false};
    std::thread qrThread;

    std::mutex poseMutex;
    std::mutex taskMutex;

    std::mutex     progressMutex;
    PatrolProgress progress;
    int            patrolCounter = 0;

    CsvLog navCsv;
    CsvLog qrCsv;

    void openCsvLogs();
    PatrolProgress getProgress();
    void setProgress(const PatrolProgress &pp);
    std::string progressTag();
    poseDate getCurPose();
    void logNavEvent(const PatrolProgress &pp, const char *event,
                     const poseDate &robotPose, double distM,
                     double elapsedS, const std::string &note = "");
    void logQrDetection(const std::string &qrText, uint64_t hitCount,
                        int taskIndex, const poseDate &pose, uint64_t ts);

    void startQrScanner();
    void stopQrScanner();
    void qrScanLoop();
    void saveOrUpdatePoseForQr(const std::string &qrText);
    void saveQrPoseListToFile(bool verbose = true);
    void clearAllSavedPoses();
    void stopRobotNow();

public:
    explicit TestClient(const std::string &netIf);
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

TestClient::TestClient(const std::string &netIf)
    : Client(TEST_SERVICE_NAME, false), networkInterface(netIf) {

    subSlamInfo = ChannelSubscriberPtr<std_msgs::msg::dds_::String_>(
        new ChannelSubscriber<std_msgs::msg::dds_::String_>(SlamInfoTopic));
    subSlamInfo->InitChannel(
        std::bind(&TestClient::slamInfoHandler, this, std::placeholders::_1), 1);

    subSlamKeyInfo = ChannelSubscriberPtr<std_msgs::msg::dds_::String_>(
        new ChannelSubscriber<std_msgs::msg::dds_::String_>(SlamKeyInfoTopic));
    subSlamKeyInfo->InitChannel(
        std::bind(&TestClient::slamKeyInfoHandler, this, std::placeholders::_1), 1);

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
    stopQrScanner();
    stopRobotNow();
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
    clearAllSavedPoses();
    openCsvLogs();
}

void TestClient::openCsvLogs() {
    if (mkdir(CSV_LOG_DIR.c_str(), 0755) != 0 && errno != EEXIST) {
        std::cerr << "[ERROR] Cannot create " << CSV_LOG_DIR << ": "
                  << std::strerror(errno) << std::endl;
    }
    const std::string stamp   = timestampForFilename();
    const std::string navPath = CSV_LOG_DIR + "/nav_events_"    + stamp + ".csv";
    const std::string qrPath  = CSV_LOG_DIR + "/qr_detections_" + stamp + ".csv";

    if (navCsv.open(navPath, NAV_CSV_HEADER))
        std::cout << "[INFO] Navigation CSV: " << navPath << std::endl;
    else
        std::cerr << "[ERROR] Failed to open " << navPath << std::endl;

    if (qrCsv.open(qrPath, QR_CSV_HEADER))
        std::cout << "[INFO] QR detection CSV: " << qrPath << std::endl;
    else
        std::cerr << "[ERROR] Failed to open " << qrPath << std::endl;
}

PatrolProgress TestClient::getProgress() {
    std::lock_guard<std::mutex> lock(progressMutex);
    return progress;
}

void TestClient::setProgress(const PatrolProgress &pp) {
    std::lock_guard<std::mutex> lock(progressMutex);
    progress = pp;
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

void TestClient::logNavEvent(const PatrolProgress &pp, const char *event,
                             const poseDate &robotPose, double distM,
                             double elapsedS, const std::string &note) {
    std::ostringstream row;
    row << nowNanos() << ',' << pp.patrolId << ',' << pp.loopId << ','
        << pp.visitInLoop << ',' << pp.visitsPerLoop << ',' << pp.goalSeq << ','
        << pp.waypointIdx << ',' << event << ','
        << std::fixed << std::setprecision(4)
        << robotPose.x << ',' << robotPose.y << ',' << robotPose.z << ',';
    if (distM >= 0.0) row << distM;
    row << ',' << std::setprecision(2) << elapsedS << ',' << csvEscape(note);
    navCsv.writeRow(row.str());
}

void TestClient::logQrDetection(const std::string &qrText, uint64_t hitCount,
                                int taskIndex, const poseDate &pose, uint64_t ts) {
    PatrolProgress pp = getProgress();
    const char *phase = navigationActive.load() ? "patrol"
                      : taskListLocked.load()   ? "locked_idle"
                                                : "teaching";
    std::ostringstream row;
    row << ts << ',' << pp.patrolId << ',' << pp.loopId << ','
        << pp.visitInLoop << ',' << pp.visitsPerLoop << ',' << pp.goalSeq << ','
        << pp.waypointIdx << ',' << phase << ',' << csvEscape(qrText) << ','
        << hitCount << ',' << taskIndex << ','
        << std::fixed << std::setprecision(4)
        << pose.x << ',' << pose.y << ',' << pose.z << ','
        << pose.q_x << ',' << pose.q_y << ',' << pose.q_z << ',' << pose.q_w;
    qrCsv.writeRow(row.str());
}

void TestClient::taskThreadRun() {
    taskThreadStop();
    {
        PatrolProgress pp;
        pp.patrolId = ++patrolCounter;
        setProgress(pp);
    }
    navigationActive = true;
    taskListLocked = true;
    std::cout << "[INFO] Task list LOCKED. QR sightings are observation-only." << std::endl;
    prom = std::promise<void>();
    futThread = prom.get_future();
    controlThread = std::thread(&TestClient::taskLoopFun, this, std::ref(prom));
    controlThread.detach();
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
        prom.set_value();
        return;
    }

    std::vector<int> order;
    order.reserve(2 * n);
    for (int i = 0; i < n; ++i) order.push_back(i);
    for (int i = n - 2; i >= 1; --i) order.push_back(i);

    const float ARRIVAL_RADIUS_M = 0.20f;
    const int   ARRIVAL_DWELL_S  = 3;

    const int visitsPerLoop = static_cast<int>(order.size());
    const int patrolId      = getProgress().patrolId;

    auto distTo = [&](const poseDate &p, int i) {
        float dx = p.x - waypoints[i].x;
        float dy = p.y - waypoints[i].y;
        return std::sqrt(dx * dx + dy * dy);
    };

    size_t step = 0;
    while (threadControl) {
        int idx = order[step % order.size()];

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
                  << " (x=" << waypoints[idx].x
                  << ", y=" << waypoints[idx].y << ")"
                  << progressTag() << std::endl;
        {
            poseDate p = getCurPose();
            logNavEvent(pp, "dispatch", p, distTo(p, idx), 0.0);
        }

        int32_t statusCode = Call(
            ROBOT_API_ID_POSE_NAV_PL, waypoints[idx].toJsonStr(), data);

        std::cout << "[NAV] Call returned statusCode:" << statusCode
                  << " data:" << data << std::endl;

        if (statusCode != 0) {
            std::cout << "\033[31m[NAV] Nonzero status, aborting patrol.\033[0m"
                      << std::endl;
            poseDate p = getCurPose();
            logNavEvent(pp, "nav_call_failed", p, distTo(p, idx), 0.0,
                        "statusCode=" + std::to_string(statusCode));
            break;
        }

        auto start        = std::chrono::steady_clock::now();
        auto deadline     = start + std::chrono::seconds(120);
        auto lastHeartbeat = start;
        auto insideSince  = std::chrono::steady_clock::time_point::max();

        bool distanceArrived = false;
        while (threadControl && arrivedSeq.load() < mySeq && !distanceArrived) {
            auto now = std::chrono::steady_clock::now();
            double elapsedS = std::chrono::duration<double>(now - start).count();

            poseDate p = getCurPose();
            float dist = distTo(p, idx);

            if (now > deadline) {
                std::cout << "\033[31m[NAV] Timeout 120s on seq=" << mySeq
                          << " waypoint=" << idx << "\033[0m"
                          << progressTag() << std::endl;
                logNavEvent(pp, "timeout", p, dist, elapsedS);
                break;
            }

            if (dist <= ARRIVAL_RADIUS_M) {
                if (insideSince == std::chrono::steady_clock::time_point::max()) {
                    insideSince = now;
                    std::cout << "[NAV] Robot within " << dist
                              << "m of waypoint " << idx
                              << ", starting dwell timer" << std::endl;
                    logNavEvent(pp, "dwell_start", p, dist, elapsedS);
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
                    logNavEvent(pp, "dwell_reset", p, dist, elapsedS);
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
                logNavEvent(pp, "pending", p, dist, elapsedS);
                lastHeartbeat = now;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        if (!threadControl) {
            poseDate p = getCurPose();
            double elapsedS = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            logNavEvent(pp, "stopped", p, distTo(p, idx), elapsedS,
                        "operator stop, goal in progress");
            break;
        }

        {
            poseDate p = getCurPose();
            double elapsedS = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            if (arrivedSeq.load() >= mySeq) {
                std::cout << "[NAV] Arrived at waypoint " << idx
                          << " (seq=" << mySeq << ", via SLAM confirmation)"
                          << progressTag() << std::endl;
                logNavEvent(pp, "arrived", p, distTo(p, idx), elapsedS,
                            "slam_task_result");
            } else if (distanceArrived) {
                std::cout << "[NAV] Arrived at waypoint " << idx
                          << " (seq=" << mySeq << ", via distance fallback)"
                          << progressTag() << std::endl;
                logNavEvent(pp, "arrived", p, distTo(p, idx), elapsedS,
                            "distance_dwell");
                arrivedSeq.store(mySeq);
            }
        }

        if (pp.visitInLoop == visitsPerLoop) {
            std::cout << "[NAV] Completed loop " << pp.loopId
                      << " of patrol " << patrolId << std::endl;
            logNavEvent(pp, "loop_complete", getCurPose(), -1.0, 0.0);
        }
        ++step;
    }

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

void TestClient::slamInfoHandler(const void *message) {
    std_msgs::msg::dds_::String_ currentMsg = *(std_msgs::msg::dds_::String_ *)message;
    nlohmann::json jsonData = nlohmann::json::parse(currentMsg.data());

    if (jsonData["errorCode"] != 0) {
        std::cout << "\033[33m" << jsonData["info"] << "\033[0m" << std::endl;
        return;
    }
    if (jsonData["type"] == "pos_info") {
        std::lock_guard<std::mutex> lock(poseMutex);
        curPose.x   = jsonData["data"]["currentPose"]["x"];
        curPose.y   = jsonData["data"]["currentPose"]["y"];
        curPose.z   = jsonData["data"]["currentPose"]["z"];
        curPose.q_x = jsonData["data"]["currentPose"]["q_x"];
        curPose.q_y = jsonData["data"]["currentPose"]["q_y"];
        curPose.q_z = jsonData["data"]["currentPose"]["q_z"];
        curPose.q_w = jsonData["data"]["currentPose"]["q_w"];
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

    if (statusCode == 0) {
        std::this_thread::sleep_for(std::chrono::seconds(2));

        poseDate p;
        {
            std::lock_guard<std::mutex> lock(poseMutex);
            p = curPose;
        }
        double dist = std::sqrt(p.x * p.x + p.y * p.y);
        std::cout << "\033[36m[DIAG-POSE] after reloc: x=" << p.x
                  << " y=" << p.y << " z=" << p.z
                  << " dist_from_origin=" << dist << "m\033[0m" << std::endl;

        if (dist > 0.5) {
            std::cout << "\033[31m[WARN] Relocalization suspect ("
                      << dist << "m from origin). QR scanning NOT enabled.\033[0m" << std::endl;
            return;
        }
        std::cout << "[INFO] Relocation verified. QR scanning enabled. Task list UNLOCKED." << std::endl;
        taskListLocked = false;
        startQrScanner();
    }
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

void TestClient::saveOrUpdatePoseForQr(const std::string &qrText) {
    poseDate poseSnapshot;
    {
        std::lock_guard<std::mutex> lock(poseMutex);
        poseSnapshot = curPose;
    }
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

    for (auto &rec : qrPoseList) {
        if (rec.qrText == qrText) {
            rec.lastPose   = poseSnapshot;
            rec.lastSeenNs = ts;
            rec.hitCount  += 1;
            if (rec.taskIndex >= 0 &&
                rec.taskIndex < static_cast<int>(poseList.size()) &&
                !taskListLocked.load()) {
                poseList[rec.taskIndex] = poseSnapshot;
            }
            logQrDetection(qrText, rec.hitCount, rec.taskIndex, poseSnapshot, ts);
            if (shouldLog) {
                std::cout << "[QR DETECTED] " << qrText
                          << " (hit #" << rec.hitCount << ")"
                          << progressTag() << std::endl;
                poseSnapshot.printInfo();
            }
            saveQrPoseListToFile(shouldLog);
            return;
        }
    }

    if (taskListLocked.load()) {
        QrPoseRecord newRec;
        newRec.qrText      = qrText;
        newRec.firstPose   = poseSnapshot;
        newRec.lastPose    = poseSnapshot;
        newRec.firstSeenNs = ts;
        newRec.lastSeenNs  = ts;
        newRec.hitCount    = 1;
        newRec.taskIndex   = -1;
        qrPoseList.push_back(newRec);
        logQrDetection(qrText, newRec.hitCount, newRec.taskIndex, poseSnapshot, ts);
        std::cout << "[QR DETECTED] " << qrText
                  << " (observation only, task list locked)"
                  << progressTag() << std::endl;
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
    poseList.push_back(poseSnapshot);
    qrPoseList.push_back(newRec);
    logQrDetection(qrText, newRec.hitCount, newRec.taskIndex, poseSnapshot, ts);

    std::cout << "[QR DETECTED] " << qrText << " (first sighting, added to task list)" << std::endl;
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
            saveOrUpdatePoseForQr(qrText);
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
            poseDate snapshot;
            {
                std::lock_guard<std::mutex> poseLock(poseMutex);
                snapshot = curPose;
            }
            {
                std::lock_guard<std::mutex> taskLock(taskMutex);
                poseList.push_back(snapshot);
            }
            snapshot.printInfo();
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
        std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
        exit(-1);
    }
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
    unitree::robot::slam::TestClient tc(argv[1]);
    tc.Init();
    tc.SetTimeout(10.0f);
    tc.keyExecute();
    return 0;
}
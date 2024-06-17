#include <iostream>
#include <mosquitto.h>
#include <cstring>
#include <string>
#include <signal.h>
#include <unistd.h>
#include <thread>
#include <chrono>
#include <atomic>
#include <uuid/uuid.h>
#include <orige_message.pb.h>
#include <gac_ipc_metro.hpp>
#include <Eigen/Eigen>
#include <nlohmann/json.hpp> // 包含头文件
#include <geometry_msgs.pb.h>
#include <queue>
#include <atomic>
#include <cmath>
#include <fstream>
#include <vector>
#include <app_audio_play.pb.h>
#define INI_USE_STACK 0
#define INI_MAX_LINE 4096
#include <ini.h>
#include <libgen.h> // for dirname
// 在线标识
#define ONLINE 1

using json = nlohmann::json;

using namespace std;

typedef struct
{
    int version;
    int onLine;
    string ip = "10.48.132.196";
    string user = "robot";
    string pwd = "robot123";
    int port = 1883;
} Configuration;

const char *jpg_buffer = NULL;
std::mutex jpg_mutex;
std::queue<std::pair<std::string, string>> cmd_queue;
std::mutex cmd_queue_mutex;
std::queue<std::string> nav_queue;
std::mutex nav_queue_mutex;
std::queue<std::pair<std::string, string>> upload_queue;
std::mutex upload_queue_mutex;

struct mosquitto *mosq;
struct mosquitto *local_mosq;
atomic<bool> exitFlag(false);
// string device_sn = "7a:22:88:a6:12:c7";
string device_sn = "8a:22:88:a6:12:c7";
#if ONLINE
string ip = "36.212.25.177";
string user = "robot";
string pwd = "robot123";
int port = 1883;
#else
string ip = "10.10.56.123";
string user = "admin";
string pwd = "admin";
int port = 22554;
#endif
const char *rtsp_url = "rtsp://10.10.56.123:22554/robot/8a:22:88:a6:12:c7/1?sign=20bb84e2b0c1f6964ff9ffa4859760d5";

int32_t task_id = 0;
string taskTypeName = "";
std::atomic<float> rotation(0);
std::atomic<float> x(0), y(0), z(0);
bool workingMissionFlag = false;
bool finishMissionFlag = true;
bool endMissionFlag = true;
bool mosq_connect = false;
bool stopFlag = false;
int32_t routeId = -1;
int32_t actionType = -1;
int32_t startType = 0;
int32_t shootInterval = 1;
int32_t stayTime = 0;
int32_t missionStatus;
int64_t lastTimestamp;
int64_t stayTimestamp;
string pointName;
string road_config_path = "/user_space/nav/robot-nav/robot_config/robot_1/waypoint_config.json";
vector<string> road_names;
Configuration config;

int init_mqtt();
int init_local_mqtt();
void local_connect_callback(struct mosquitto *mosq, void *obj, int result);
void connect_callback(struct mosquitto *mosq, void *obj, int result);
void message_callback(struct mosquitto *mosq, void *obj, const struct mosquitto_message *msg);
static void Handler(int sig);
string get_robot_task_status_payload(int status);
string get_robot_status_payload();
string get_robot_event_payload(int32_t type, string data);
void publishMessage(mosquitto *mosq, const char *message, const char *topic);
void publish_messages();

static int handler_INI(void *user, const char *section, const char *name,
                       const char *value)
{
    Configuration *pconfig = (Configuration *)user;
#define MATCH(s, n) strcmp(section, s) == 0 && strcmp(name, n) == 0
    if (MATCH("user", "version"))
    {
        pconfig->version = atoi(value);
    }
    else if (MATCH("user", "onLine"))
    {
        pconfig->ip = atoi(value);
    }
    else if (MATCH("user", "ip"))
    {
        pconfig->ip = strdup(value);
    }
    else if (MATCH("user", "user"))
    {
        pconfig->user = strdup(value);
    }
    else if (MATCH("user", "pwd"))
    {
        pconfig->pwd = strdup(value);
    }
    else if (MATCH("user", "prot"))
    {
        pconfig->pwd = atoi(value);
    }
    else
    {
        return 0; /* unknown section/name, error */
    }
    return 1;
}

std::string get_executable_path()
{
    char buf[PATH_MAX];
    ssize_t len = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (len != -1)
    {
        buf[len] = '\0';
        return std::string(buf);
    }
    else
    {
        perror("readlink");
        return "";
    }
}

std::string get_executable_directory()
{
    std::string path = get_executable_path();
    if (!path.empty())
    {
        char dir[PATH_MAX];
        // 使用 dirname
        char *result = dirname(dir); // 注意：dirname 会修改 dir 的内容
        if (result != NULL)
        {
            return std::string(result);
        }
    }
    return "";
}

int64_t getTimestamp()
{
    // 获取当前系统时间点
    auto now = std::chrono::system_clock::now();

    // 转换为毫秒时间戳（自 1970-01-01 UTC）
    auto duration = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    return millis;
}

string generate_uuid()
{
    uuid_t uuid;
    uuid_generate_random(uuid); // 或 uuid_generate_time(uuid)

    char uuid_str[37];
    uuid_unparse(uuid, uuid_str);
    return uuid_str;
}

// 四元数转ZYX欧拉角函数
// 输入：四元数的w, x, y, z分量
// 输出：欧拉角roll, pitch, yaw (弧度)
Eigen::Vector3d quat2eularRPY(double w, double x, double y, double z)
{
    Eigen::Quaterniond q(w, x, y, z);
    q.normalize();

    // 转换为矩阵形式
    Eigen::Matrix3d R = q.toRotationMatrix();

    // 从旋转矩阵提取欧拉角 (ZYX顺序)
    Eigen::Vector3d euler_zyx = R.eulerAngles(2, 1, 0); // ZYX顺序对应2,1,0

    // 返回欧拉角 [roll, pitch, yaw]
    return Eigen::Vector3d(euler_zyx(2), euler_zyx(1), euler_zyx(0));
}

void init_road_paths()
{
    std::ifstream road_config(road_config_path);
    if (!road_config.is_open())
    {
        std::cerr << "can not open road_config" << std::endl;
    }
    json road_config_data;
    try
    {
        road_config >> road_config_data;
    }
    catch (const json::parse_error &e)
    {
        std::cerr << "JSON 解析错误: " << e.what() << std::endl;
        return;
    }
    if (road_config_data.contains("fixed_paths"))
    {
        json fixed_paths = road_config_data["fixed_paths"];
        if (fixed_paths.is_array())
        {
            for (auto &path : fixed_paths)
            {
                road_names.push_back(path["name"]);
            }
        }
    }
}

std::string getMacAddress(const std::string &interface)
{
    std::string macPath = "/sys/class/net/" + interface + "/address";
    std::ifstream macFile(macPath);
    if (!macFile.is_open())
    {
        return "";
    }

    std::string macAddress;
    std::getline(macFile, macAddress);
    macFile.close();

    return macAddress;
}

static void Handler(int sig)
{
    exitFlag.store(true, std::memory_order_relaxed);
    fprintf(stderr, "\nCaught Exiting...\n");
}

void publish_messages()
{
    while (!exitFlag.load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        {
            if (!cmd_queue.empty())
            {
                std::lock_guard<std::mutex> lock(cmd_queue_mutex);
                auto &[key, value] = cmd_queue.front();
                publishMessage(local_mosq, value.c_str(), key.c_str());
                cout << "执行命令 >> " << key << ":" << value << endl;
                cmd_queue.pop();
            }
        }

        {
            if (!upload_queue.empty())
            {
                std::lock_guard<std::mutex> lock(upload_queue_mutex);
                auto &[key, value] = upload_queue.front();
                publishMessage(mosq, value.c_str(), key.c_str());
                upload_queue.pop();
                cout << "上报事件:" << key << value << endl;
            }
        }

        std::string msg;
        {
            std::lock_guard<std::mutex> lock(nav_queue_mutex);
            if (!nav_queue.empty())
            {
                // cout << "获取导航数据" << endl;
                msg = nav_queue.front();
            }
        }

        if (msg != "")
        {
            json j = json::parse(msg);
            routeId = j["routeId"];
            pointName = j["pointName"];
            startType = j["startType"];
            actionType = j["actionType"];
            shootInterval = j["shootInterval"];
            stayTime = j["stayTime"];
            publishMessage(local_mosq, to_string(shootInterval).c_str(), "capture-pic/interval_time");
            // 导航开始前拍照
            if (actionType == 0 && startType == 1 && jpg_buffer == NULL)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
            // json payload;
            // payload["data"] = pointName.c_str();
            // publishMessage(local_mosq, pointName.c_str(), "nav/nav_target");
        }
        else
        {
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(jpg_mutex);
            if (jpg_buffer != NULL)
            {

                cout << "上传图片 ";
                // 获取当前系统时间
                auto now = std::chrono::system_clock::now();

                // 转换为 time_t（C 风格时间）
                time_t now_time = std::chrono::system_clock::to_time_t(now);

                // 转换为本地时间并打印
                cout << "time: " << ctime(&now_time) << endl;
                string send_jpg_payload = get_robot_event_payload(6, jpg_buffer);
                publishMessage(mosq, send_jpg_payload.c_str(), string("robot/" + device_sn + "/event").c_str());
                jpg_buffer = NULL;
            }
            else
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                // cout << "没有图片" << endl;
            }
        }

        if (workingMissionFlag)
        {
            if (endMissionFlag)
            {
                auto cur_timestamp = getTimestamp();
                if (stayTimestamp == 0)
                    stayTimestamp = cur_timestamp;
                if ((cur_timestamp - stayTimestamp) / 1000 < stayTime)
                {
                    cout << "start stay timestamp:" << stayTimestamp << endl;
                    cout << "机器人停留" << endl;
                    continue;
                }
                else
                {
                    cout << "end stay timestamp:" << cur_timestamp << endl;
                    cout << "任务结束" << endl;
                    {
                        std::lock_guard<std::mutex> lock(upload_queue_mutex);
                        string status_payload = get_robot_task_status_payload(missionStatus);
                        upload_queue.push({string("robot/" + device_sn + "/task_state").c_str(), status_payload.c_str()});
                        cout << "上传结束任务状态" << endl;
                    }
                    if (actionType == 1)
                    {
                        actionType = -1;
                        shootInterval = 0;
                        stayTime = 0;
                    }

                    nav_queue.pop();
                    if (nav_queue.empty())
                    {
                        finishMissionFlag = true;
                        workingMissionFlag = false;
                    }

                    continue;
                }
            }
            else
            {
                continue;
            }
        }
        stayTimestamp = 0;
        json payload;
        payload["data"] = pointName.c_str();
        // publishMessage(local_mosq, payload.dump().c_str(), "nav/path_command");
        cout << "下发导航指令" << endl;
        endMissionFlag = false;

        publishMessage(local_mosq, R"({"status_list": [{ "status": 2}]})", "nav/navigate_to_pose/_action/status");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        publishMessage(local_mosq, R"({"status_list": [{ "status": 4}]})", "nav/navigate_to_pose/_action/status");
        // nav_queue.pop();
        endMissionFlag = true;
        missionStatus = 4;
    }
}

/**
 * 清空任务队列
 */
void clearMissionQueue()
{
    {
        std::lock_guard<std::mutex> lock(nav_queue_mutex);
        std::queue<string> empty;
        std::swap(nav_queue, empty);
    }
    {
        std::lock_guard<std::mutex> lock(cmd_queue_mutex);
        std::queue<std::pair<std::string, string>> empty2;
        std::swap(cmd_queue, empty2);
    }
    {
        std::lock_guard<std::mutex> lock(jpg_mutex);
        jpg_buffer = NULL;
    }
    endMissionFlag = true;
    finishMissionFlag = true;
    workingMissionFlag = false;

    // cmd_queue.push({"Nav/control", R"({"command":"cancel"})"});
    {
        std::lock_guard<std::mutex> lock(cmd_queue_mutex);
        cout << "推送终止导航消息" << endl;
        cmd_queue.push({"nav/cancel_navigation", R"({"data":1})"});
    }
}

void local_message_callback(struct mosquitto *mosq, void *obj, const struct mosquitto_message *msg)
{
    if (strcmp(msg->topic, "rtc-app/jpg") == 0)
    {
        // std::cout << "Received: " << msg->topic << std::endl;
    }
    else if (strcmp(msg->topic, "robot_pose_hq") == 0)
    {
    }
    else if (strcmp(msg->topic, "nav/robot_pose_hq") == 0)
    {
        // std::cout << "Received: " << msg->topic << " -> " << (char *)msg->payload << std::endl;
    }
    else
    {
        // std::cout << "Received: " << msg->topic << " -> " << (char *)msg->payload << std::endl;
        std::cout << "Received: " << msg->topic << std::endl;
    }

    if (strcmp(msg->topic, "pci_robot/event") == 0 && !exitFlag.load())
    {
        char *payload = (char *)msg->payload;
        PciRobotEvent robotEvent;
        robotEvent.ParseFromArray(payload, msg->payloadlen);
        string equipmentname = robotEvent.equipmentname();
        uint64_t timestamp = robotEvent.timestamp();
        // 事件类型代表不同的算法类型
        int32_t eventType = robotEvent.eventtype();
        // 0:S1, 1:S2, 2:S3, 3:S4, 4:S5, 5:S6. S1-s6对应机器人不同状态
        // s1:保留，s2:请配合安检，s3:包请过安检，s4:水请过安检，s5:包和水请过安检，s6:包和水请过安检
        int32_t stateType = robotEvent.statetype();
        int32_t type = -1;
        switch (stateType)
        {
        case 1:
            type = 200;
            break;
        case 2:
            type = 201;
            break;
        case 3:
            type = 202;
            break;
        case 4:
            type = 203;
            break;
        case 5:
            type = 204;
            break;
        case 6:
            type = 205;
            break;
        default:
            type = -1;
            break;
        }
        if (type != -1)
        {
            cout << "type:" << type << endl;
            GacIpcMetro data;
            data.algorithm_type = type;
            gac_ipc_metro_write(data);
            cout << "equipmentName:" << equipmentname << endl
                 << "timestamp:" << timestamp << endl
                 << "eventType:" << eventType << endl
                 << "stateType:" << stateType << endl;
        }
    }
    else if (strcmp(msg->topic, "rtc-app/jpg") == 0 && !exitFlag.load())
    {
        if (taskTypeName == "巡检作业" && routeId != -1)
        {
            // string data = string((char *)msg->payload);
            // string send_jpg_payload = get_robot_event_payload(6, data);
            // publishMessage(mosq, send_jpg_payload.c_str(), string("robot/" + device_sn + "/event").c_str());
            auto timestamp = getTimestamp();
            if (actionType == 0) // 拍照
            {
                if (startType == 1)
                {
                    std::lock_guard<std::mutex> lock(jpg_mutex);
                    actionType = -1;
                    jpg_buffer = (char *)msg->payload;
                    cout << "接收图片" << endl;
                }
                else if (startType == 0 && endMissionFlag)
                {
                    std::lock_guard<std::mutex> lock(jpg_mutex);
                    actionType = -1;
                    jpg_buffer = (char *)msg->payload;
                    cout << "接收图片" << endl;
                }
            }
            else if (actionType == 1 && timestamp - lastTimestamp > shootInterval * 1000) // 录像
            {
                std::lock_guard<std::mutex> lock(jpg_mutex);
                jpg_buffer = (char *)msg->payload;
                lastTimestamp = timestamp;
                cout << "接收图片" << endl;
            }
        }
    }
    else if (strcmp(msg->topic, "capture-pic/jpg") == 0 && !exitFlag.load())
    {
        if (taskTypeName == "巡检作业" && routeId != -1)
        {
            std::lock_guard<std::mutex> lock(jpg_mutex);
            if (actionType == 0) // 拍照
            {

                if (startType == 1 && jpg_buffer == NULL)
                {
                    actionType = -1;
                    jpg_buffer = (char *)msg->payload;
                    cout << "接收图片" << endl;
                }
                else if (startType == 0 && endMissionFlag)
                {
                    actionType = -1;
                    jpg_buffer = (char *)msg->payload;
                    cout << "接收图片" << endl;
                }
            }
            else if (actionType == 1) // 录像
            {
                jpg_buffer = (char *)msg->payload;
                cout << "接收图片" << endl;
            }
        }
    }
    else if (strcmp(msg->topic, "rtc-app/msg") == 0 && !exitFlag.load())
    {
        GacIpcMetro data;
        data.algorithm_type = 101;
        gac_ipc_metro_write(data);
    }
    else if (strcmp(msg->topic, "robot_pose_hq") == 0 && !exitFlag.load())
    {
        geometry_msgs::PoseStamped poseStamped;
        poseStamped.ParseFromString((char *)msg->payload);
        const auto pos = poseStamped.pose().position();
        const auto quat = poseStamped.pose().orientation();

        Eigen::Vector3d euler = quat2eularRPY(quat.w(), quat.x(), quat.y(), quat.z());
        double degrees = euler(2) * (180.0 / M_PI);
        rotation.store(degrees);
        x.store(pos.x());
        y.store(pos.y());
        z.store(pos.z());
        // cout << "rotation:" << rotation.load() << endl;
        // cout << "x:" << x.load() << endl;
        // cout << "y:" << y.load() << endl;
        // cout << "z:" << z.load() << endl;
    }
    else if (strcmp(msg->topic, "nav/robot_pose_hq") == 0 && !exitFlag.load())
    {
        json payload = json::parse((char *)msg->payload);
        json quat = payload["pose"]["orientation"];
        json position = payload["pose"]["position"];
        x.store(position["x"]);
        y.store(position["y"]);
        z.store(position["z"]);
        Eigen::Vector3d euler = quat2eularRPY(quat["w"], quat["x"], quat["y"], quat["z"]);
        double degrees = euler(2) * (180.0 / M_PI);
        rotation.store(degrees);
        // cout << "收到定位" << endl;
    }
    else if (strcmp(msg->topic, "Nav/status") == 0 && !exitFlag.load())
    {
        json j = json::parse((char *)msg->payload);
        json statuses = j["statuses"];
        int32_t status = statuses.back()["status"];
        if (status == 4)
        {
            endMissionFlag = true;
            if (nav_queue.empty())
            {
                finishMissionFlag = true;
            }
        }
        if (status == 2)
        {
            finishMissionFlag = false;
            endMissionFlag = false;
        }
        string status_payload = get_robot_task_status_payload(status);
        std::lock_guard<std::mutex> lock(upload_queue_mutex);
        upload_queue.push({string("robot/" + device_sn + "/task_state").c_str(), status_payload.c_str()});

        // publishMessage(mosq, status_payload.c_str(), string("robot/" + device_sn + "/task_state").c_str());
        // cout<<"发送导航状态"<<endl;
    }
    else if (strcmp(msg->topic, "nav/navigate_to_pose/_action/status") == 0 && !exitFlag.load())
    {
        cout << "收到状态" << endl;
        json status_list = json::parse((char *)msg->payload);
        json statuses = status_list["status_list"];
        if (statuses.is_array())
        {
            int32_t status = statuses.back()["status"];
            if (status == 3 || status == 4 || status == 5 || status == 6)
            {
                std::lock_guard<std::mutex> lock(nav_queue_mutex);

                endMissionFlag = true;
                // 结束任务
                if (nav_queue.empty())
                {
                    if (status == 5)
                    {
                        status = 6;
                    }
                    if (status == 6)
                    {
                        status = 5;
                    }
                    // finishMissionFlag = true;
                    // workingMissionFlag = false;
                }
                else if (status == 4)
                    status == 2;
                missionStatus = status;

                return;
            }
            // 开始任务
            if (status == 2)
            {
                missionStatus = status;
                finishMissionFlag = false;
                endMissionFlag = false;
                if (!workingMissionFlag)
                {
                    std::lock_guard<std::mutex> lock(upload_queue_mutex);
                    workingMissionFlag = true;
                    string status_payload = get_robot_task_status_payload(status);
                    upload_queue.push({string("robot/" + device_sn + "/task_state").c_str(), status_payload.c_str()});
                    cout << "上传开始任务状态" << endl;
                }
            }
        }
    }
    else if (strcmp(msg->topic, string("config/" + device_sn + "/report").c_str()) == 0 && !exitFlag.load())
    {
        std::lock_guard<std::mutex> lock(upload_queue_mutex);
        upload_queue.push({msg->topic, (char *)msg->payload});
    }
}

void message_callback(struct mosquitto *mosq, void *obj, const struct mosquitto_message *msg)
{

    // std::cout << "Received: " << msg->topic << " -> " << (char *)msg->payload << std::endl;
    std::cout << "Received: " << msg->topic << std::endl;

    if (strcmp(msg->topic, string("sys/" + device_sn + "/send_msg").c_str()) == 0 && !exitFlag.load())
    {
        json j = json::parse((char *)msg->payload);
        auto type = j["type"];
        // 下发紧急回充配置
        if (type == 1)
        {
        }
        // 下发获取点位命令
        if (type == 2)
        {
        }
        // 下发中断/终止任务命令
        if (type == 3)
        {
            clearMissionQueue();
        }
        // 调节音量
        if (type == 5)
        {
            int volume = j["data"]["volume"];
            int8_t val = 5;
            int32_t key_val = val << 24;
            security::AudioPlayControl playControl;
            playControl.set_key_val(key_val);
            playControl.set_param(to_string(volume * 10));
            publishMessage(local_mosq, playControl.SerializeAsString().c_str(), "audio/play");
            cout << "调节音量" << endl;
            // 发送调节音量命令
        }
    }
    else if (strcmp(msg->topic, string("sys/" + device_sn + "/task_dispatch").c_str()) == 0 && !exitFlag.load())
    {

        json j = json::parse((char *)msg->payload);
        task_id = j["data"]["id"];
        taskTypeName = j["data"]["taskTypeName"];
        cout << taskTypeName << endl;
        if (taskTypeName == "暂停服务")
        {
            clearMissionQueue();
            // publishMessage(mosq, R"({"command":"cancel"})", "Nav/control");
        }
        if (taskTypeName == "回桩充电")
        {
            clearMissionQueue();
            // cmd_queue.push({"Nav/control", R"({"command":"cancel"})"});
            // publishMessage(mosq, R"({"command":"cancel"})", "Nav/control");
            // publishMessage(mosq, "true", "charging/startCmd");
            //  cmd_queue.push({"charging/startCmd", "true"});
            json payload;
            json request;
            request["command_type"] = 1;
            payload["correlation_id"] = generate_uuid();
            payload["request"] = request;
            cmd_queue.push({"nav/charging_op_cmd/request", payload.dump()});
        }
        if (taskTypeName == "前往坐标")
        {
            if (finishMissionFlag)
            {
                string taskParams = j["data"]["taskParams"];
                // cout << "taskParams:" << taskParams << endl;
                json taskParams_json = json::parse(taskParams);
                if (taskParams_json.is_array())
                {

                    // 遍历数组
                    for (auto &element : taskParams_json)
                    {
                        std::lock_guard<std::mutex> lock(nav_queue_mutex);
                        json data;
                        data["pointName"] = element["pointName"];
                        data["routeId"] = -1;
                        data["actionType"] = -1;
                        data["startType"] = -1;
                        data["shootInterval"] = -1;
                        data["stayTime"] = 0;
                        nav_queue.push(data.dump());
                        if (nav_queue.size() > 20)
                            nav_queue.pop();
                        // cout << data.dump() << endl;
                    }
                }
            }
        }
        if (taskTypeName == "原地等待")
        {
            clearMissionQueue();
        }
        if (taskTypeName == "巡检作业")
        {

            if (finishMissionFlag)
            {
                string takskParamsStr = j["data"]["taskParams"];
                // cout << "takskParamsStr:" << takskParamsStr << endl;
                json taskParams = json::parse(takskParamsStr);
                if (taskParams.is_array())
                {

                    // 遍历数组
                    for (auto &element : taskParams)
                    {
                        std::lock_guard<std::mutex> lock(nav_queue_mutex);
                        json data;
                        data["pointName"] = element["pointName"];
                        data["routeId"] = element["id"];
                        data["actionType"] = element["actionType"];
                        data["startType"] = json::parse((string)element["actionParams"])["startType"];
                        data["shootInterval"] = json::parse((string)element["actionParams"])["shootInterval"];
                        data["stayTime"] = json::parse((string)element["actionParams"])["stayTime"];
                        nav_queue.push(data.dump());
                        cout << "加入导航数组" << endl;
                    }
                }
            }
        }
    }
    else if (strcmp(msg->topic, string("config/" + device_sn + "/send").c_str()) == 0 && !exitFlag.load())
    {
        std::lock_guard<std::mutex> lock(cmd_queue_mutex);
        cmd_queue.push({msg->topic, (char *)msg->payload});
    }
}

void local_connect_callback(struct mosquitto *mosq, void *obj, int result)
{
    if (!result)
    {
        mosquitto_subscribe(local_mosq, NULL, "pci_robot/event", 1);
        // mosquitto_subscribe(local_mosq, NULL, "rtc-app/jpg", 1);
        mosquitto_subscribe(local_mosq, NULL, "capture-pic/jpg", 1);
        // mosquitto_subscribe(local_mosq, NULL, "rtc-app/msg", 1);
        // mosquitto_subscribe(local_mosq, NULL, "Nav/status", 1);
        // mosquitto_subscribe(local_mosq, NULL, "robot_pose_hq", 1);
        // mosquitto_subscribe(local_mosq, NULL, "path/control", 1);
        // mosquitto_subscribe(local_mosq, NULL, "nav/path_command", 1);
        mosquitto_subscribe(local_mosq, NULL, "nav/robot_pose_hq", 1);
        mosquitto_subscribe(local_mosq, NULL, "nav/navigate_to_pose/_action/status", 2);
        // mosquitto_subscribe(local_mosq, NULL, "nav/charging_op_cmd/request", 1);
        mosquitto_subscribe(local_mosq, NULL, string("config/" + device_sn + "/report").c_str(), 1);
    }
}

void connect_callback(struct mosquitto *mosq, void *obj, int result)
{
    mosquitto_subscribe(mosq, NULL, string("sys/" + device_sn + "/send_msg").c_str(), 1);
    mosquitto_subscribe(mosq, NULL, string("sys/" + device_sn + "/task_dispatch").c_str(), 1);
    // mosquitto_subscribe(mosq, NULL, string("robot/" + device_sn + "/task_state").c_str(), 1);
    // mosquitto_subscribe(mosq, NULL, string("robot/" + device_sn + "/state").c_str(), 1);
    mosquitto_subscribe(mosq, NULL, string("robot/" + device_sn + "/event").c_str(), 1);
    mosquitto_subscribe(mosq, NULL, string("config/" + device_sn + "/send").c_str(), 1);

    mosq_connect = true;
}

// 断开连接回调函数
void on_disconnect(struct mosquitto *mosq, void *userdata, int reason_code)
{
    if (mosq_connect)
        return;

    // std::cout << "Disconnected from broker. Reason code: " << reason_code << std::endl;
    cout << "mqtt disconnect" << endl;
    int rc = mosquitto_reconnect_delay_set(mosq, 3, 30, true);
    if (rc != MOSQ_ERR_SUCCESS)
    {
        fprintf(stderr, "Failed to set reconnect delay: %s\n", mosquitto_strerror(rc));
        // mosquitto_destroy(mosq);
        exitFlag.store(true);
        return;
    }
    // 立即尝试重连
    int retry_rc = mosquitto_reconnect_async(mosq);

    if (retry_rc == MOSQ_ERR_SUCCESS)
    {
        std::cout << "Reconnect request submitted." << std::endl;
    }
    else
    {
        std::cerr << "Failed to submit reconnect: " << mosquitto_strerror(retry_rc) << std::endl;
        exitFlag.store(true);
    }

    // while (!exitFlag.load() && !mosq_connect)
    // {

    //     int retry_rc = mosquitto_reconnect_async(mosq);

    //     if (retry_rc == MOSQ_ERR_SUCCESS)
    //     {
    //         std::cout << "Reconnect request submitted." << std::endl;
    //     }
    //     else
    //     {
    //         std::cerr << "Failed to submit reconnect: " << mosquitto_strerror(retry_rc) << std::endl;
    //         exitFlag.store(true);
    //     }
    //     std::this_thread::sleep_for(std::chrono::seconds(5));
    // }
}

int init_mqtt()
{
    mosq = mosquitto_new("msg-center", true, nullptr);
    mosquitto_username_pw_set(mosq, user.c_str(), pwd.c_str());
    mosquitto_connect_callback_set(mosq, connect_callback);
    mosquitto_message_callback_set(mosq, message_callback);
    mosquitto_disconnect_callback_set(mosq, on_disconnect);
    cout << "connect mqtt online" << endl;
    int rc = mosquitto_connect_async(mosq, ip.c_str(), port, 5);
    if (rc != MOSQ_ERR_SUCCESS)
    {
        std::cerr << "Initial connect failed: " << mosquitto_strerror(rc) << std::endl;
        mosquitto_destroy(mosq);
        return -1;
    }

    mosquitto_loop_start(mosq);
    cout << "mqtt start loop" << endl;
    // if (mosquitto_connect(mosq, ip, 1883, 60) != MOSQ_ERR_SUCCESS)
    // {
    //     std::cerr << "Mqtt failed to connect!" << std::endl;
    //     return -1;
    // }
    // std::cout << "online mqtt init" << std::endl;
    return 0;
}

int init_local_mqtt()
{
    local_mosq = mosquitto_new("local_msg-center", true, nullptr);
    mosquitto_connect_callback_set(local_mosq, local_connect_callback);
    mosquitto_message_callback_set(local_mosq, local_message_callback);
    if (mosquitto_connect(local_mosq, "localhost", 1883, 60) != MOSQ_ERR_SUCCESS)
    {
        std::cerr << "Online Mqtt failed to connect!" << std::endl;
        return -1;
    }
    std::cout << "mqtt init" << std::endl;
    return 0;
}

string get_robot_task_status_payload(int status)
{
    GacIMRobotStatus heart_status;
    bool update = gac_ipc_metro_robot_status_read(heart_status);
    if (heart_status.device_status == 0)
        heart_status.device_status = 1;
    return R"({
    "timestamp":)" +
           to_string(getTimestamp()) + R"(,
    "msgId": ")" +
           generate_uuid() + R"(",
    "data": {
        "task_id": )" +
           to_string(task_id) + R"(,
        "taskType": 0,
        "taskTypeName": ")" +
           taskTypeName + R"(",
        "status": )" +
           to_string(status) + R"(,
        "startTime": "",
        "endTime": "",
        "startCoord": {
            "id": 0,
            "serialNumber": ")" +
           device_sn + R"(",
            "pointPositionX": "",
            "pointPositionY": "",
            "pointPositionZ": "", 
            "rotation": "",
            "pointName": "",
            "delete": true
        },
        "endCoord": {
            "id": 0,
            "serialNumber": "",
            "pointPositionX": "",
            "pointPositionY": "",
            "pointPositionZ": "",
            "rotation": "",
            "pointName": "",
            "delete": true
        },
        "remark": "",
        "originalTaskId": 0,
        "heartBeat": {
            "serialNumber": ")" +
           device_sn + R"(",
            "model": "",
            "appVersion": "",
            "sdkVersion": "",
            "navVersion": "",
            "firmwareVersion": "",
            "deviceStatus": )" +
           to_string(heart_status.device_status) + R"(,
                "chargeLevel": )" +
           to_string(heart_status.charge_level) + R"(,
                "chargingStatus": )" +
           to_string(heart_status.charging_status) + R"(,
                "emergencyStopStatus": )" +
           to_string(heart_status.estop) + R"(,
            "position": {
                "id": 0,
                "serialNumber": "",
                "pointPositionX": "",
                "pointPositionY": "",
                "pointPositionZ": "",
                "rotation": "",
                  "pointName": ")" +
           pointName + R"(",
                "delete": true
            },
            "idleTime": "",
            "mapName": ""
        },
        "jobId": 0
    }
})";
}

string get_robot_status_payload()
{
    GacIMRobotStatus status;
    bool update = gac_ipc_metro_robot_status_read(status);
    if (status.device_status == 0)
        status.device_status = 1;
    // if (status.charge_level < 10)
    // {
    //     string payload = get_robot_event_payload(1, "电量低于10%");
    //     publishMessage(mosq, payload.c_str(), string("robot/" + device_sn + "/event").c_str());
    // }

    // cout << "status.device_status:" << status.device_status << endl
    //      << "status.charge_level:" << (int32_t)status.charge_level << endl
    //     << "status.charging_status:" << status.charging_status << endl
    //      << "status.estop:" << status.estop << endl;

    // if (update)
    // {
    //     return R"({
    //         "timestamp":)" +
    //            to_string(getTimestamp()) + R"(,
    //         "msgId": ")" +
    //            getMsgId() + R"(",
    //         "data": {
    //             "serialNumber": ")" +
    //            device_sn + R"(",
    //             "model": "anfang_01",
    //             "appVersion": "",
    //             "sdkVersion": "",
    //             "navVersion": "",
    //             "firmwareVersion": "",
    //             "deviceStatus": ")" +
    //            to_string(status.device_status) + R"(",
    //             "chargeLevel": )" +
    //            to_string(status.charge_level) + R"(,
    //             "chargingStatus": ")" +
    //            to_string(status.charging_status) + R"(,
    //             "emergencyStopStatus": )" +
    //            to_string(status.estop) + R"(,
    //             "position": {
    //                 "id": 0,
    //                 "serialNumber": "",
    //                 "pointPositionX": "",
    //                 "pointPositionY": "",
    //                 "pointPositionZ": "",
    //                 "rotation": "",
    //                 "pointName": "",
    //                 "delete": true
    //             },
    //             "idleTime": "",
    //             "mapName": ""
    //             }
    //         })";
    // }
    // else
    // {
    //     return "";
    // }
    return R"({
            "timestamp":)" +
           to_string(getTimestamp()) + R"(,
            "msgId": ")" +
           generate_uuid() + R"(",
            "data": {
                "serialNumber": ")" +
           device_sn + R"(",
                "model": "anfang_01",
                "appVersion": "",
                "sdkVersion": "",
                "navVersion": "",
                "firmwareVersion": "",
                "deviceStatus": )" +
           to_string(status.device_status) + R"(,
                "chargeLevel": )" +
           to_string(status.charge_level) + R"(,
                "chargingStatus": )" +
           to_string(status.charging_status) + R"(,
                "emergencyStopStatus": )" +
           to_string(status.estop) + R"(,
                "position": {
                    "serialNumber": "",
                    "pointPositionX":  ")" +
           to_string(x.load()) + R"(",
                    "pointPositionY":  ")" +
           to_string(y.load()) + R"(",
                    "pointPositionZ":  ")" +
           to_string(z.load()) + R"(",
                    "rotation":  ")" +
           to_string(rotation.load()) + R"("
                },
                "idleTime": "",
                "mapName": "",
                "rtspAddress":")" +
           rtsp_url + R"("
                }
            })";
}

string get_robot_event_payload(int32_t type, string data)
{
    if (type == 1)
    {
        return R"({
            "timestamp":)" +
               to_string(getTimestamp()) + R"(,
            "msgId": ")" +
               generate_uuid() + R"(",
            "type": )" +
               to_string(type) + R"(,
            "data": {
                "alarmType": 3,
                "alarmLevel": 1,
                "alarmName": ")" +
               data + R"(",
                "serialNumber": ")" +
               device_sn + R"(",
                "alarmStatus": 1,
                "startTime": "",
                "alarmDetails": ""
            })";
    }
    else if (type == 6)
    {
        return R"({
            "timestamp":)" +
               to_string(getTimestamp()) + R"(,
            "msgId": ")" +
               generate_uuid() + R"(",
            "type": )" +
               to_string(type) + R"(,
            "data": {
                "task_id": )" +
               to_string(task_id) + R"(,
                "serialNumber": ")" +
               device_sn + R"(",
                "taskType": 0,
                "taskTypeName": ")" +
               taskTypeName + R"(",
                "shootTime": "",
                "imageList": [
                    ")" +
               data + R"("
                    ],
                "pointPositionX":  ")" +
               to_string(x) + R"(",
                "pointPositionY":  ")" +
               to_string(y) + R"(",
                "pointPositionZ":  ")" +
               to_string(z) + R"(",
                "rotation":  ")" +
               to_string(rotation) + R"(",
                "routeId": )" +
               to_string(routeId) + R"(
                }
                })";
    }
    else if (type == 2)
    {
        return R"({
            "timestamp":)" +
               to_string(getTimestamp()) + R"(,
            "msgId": ")" +
               generate_uuid() + R"(",
            "type": )" +
               to_string(type) + R"(,
            "data": {
                "serialNumber": ")" +
               device_sn + R"(",
                "pointPositionX": "",
                "pointPositionY": "",
                "pointPositionZ": "",
                "rotation": "",
                "pointName": ")" +
               data + R"("
                }
            }
            )";
    }
    else if (type == 8)
    {
        return R"({
            "timestamp":)" +
               to_string(getTimestamp()) + R"(,
            "msgId": ")" +
               generate_uuid() + R"(",
            "type": )" +
               to_string(type) + R"(,
            "data": )" +
               data + R"(
            })";
    }
    else
    {
        return R"({
            "timestamp":)" +
               to_string(getTimestamp()) + R"(,
            "msgId": ")" +
               generate_uuid() + R"(",
            "type": )" +
               to_string(type) + R"(,
            "data": {
                "alarmType": 1,
                "alarmLevel": 1,
                "alarmName": "画面遮挡",
                "serialNumber": ")" +
               device_sn + R"(",
                "alarmStatus": 1,
                "startTime": "2025-06-18 14:31:29",
                "alarmDetails": "电量低于10%25"
                }
            })";
    }
}

void publishMessage(mosquitto *mosq, const char *message, const char *topic)
{
    // const char *topic = "wakeup/enable";

    int qos = 1;         // 服务质量等级（0, 1, 或 2）
    bool retain = false; // 是否保留消息
    // 发布启动失败消息
    int ret = mosquitto_publish(mosq, nullptr, topic, strlen(message), message, qos, retain);
    if (ret != MOSQ_ERR_SUCCESS)
    {
        std::cerr << "Error: Failed to publish message." << std::endl;
    }
    else
    {
        // std::cout << "publish topic:" << topic << " msg:" << message << std::endl;
    }
}

int main(int argc, char *argv[])
{

    // if (argc > 1)
    // {
    //     string arg = argv[1];
    //     if (arg.compare("local"))
    //     {
    //         ip = "10.10.56.123";
    //         user = "admin";
    //         pwd = "admin";
    //     }
    // }
    signal(SIGQUIT, Handler);
    signal(SIGABRT, Handler);
    signal(SIGINT, Handler);

    std::string config_path(get_executable_directory() + "/mqtt_config.ini");
    std::string config_path2(get_executable_directory() + "/../mqtt_config.ini");
    if (ini_parse(config_path.c_str(), handler_INI, &config) < 0)
    {
        if (ini_parse(config_path2.c_str(), handler_INI, &config) < 0)
        {
            printf("Can't load 'config.ini'\n");
            return 1;
        }
    }
    ip = config.ip;
    user = config.user;
    pwd = config.pwd;
    port = config.port;
    do
    {
        // 设置设备序列号
        device_sn = getMacAddress("p2p0");
        cout << "device_sn:" << device_sn << endl;
        init_road_paths();
        cout << "gac_ipc_metro_init" << endl;
        gac_ipc_metro_init();

        cout << "init_mqtt" << endl;
        mosquitto_lib_init();
        init_mqtt();
        int ret = init_local_mqtt();
        if (ret < 0)
        {
            break;
        }
        mosquitto_loop_start(local_mosq);
        cout << "local mqtt start loop" << endl;

        // 启动一个线程处理消息队列
        std::thread publisher_thread(publish_messages);
        publisher_thread.detach();
        if (!road_names.empty())
        {
            json points;
            json point_array = json::array();
            for (auto &name : road_names)
            {
                // string payload = get_robot_event_payload(2, name);
                // publishMessage(mosq, payload.c_str(), string("robot/" + device_sn + "/event").c_str());
                // this_thread::sleep_for(std::chrono::milliseconds(100));
                json point;
                point["serialNumber"] = device_sn;
                point["pointPositionX"] = "";
                point["pointPositionY"] = "";
                point["pointPositionZ"] = "";
                point["rotation"] = "";
                point["pointName"] = name;
                point_array.push_back(point);
            }
            points["points"] = point_array;
            // cout<< points << endl;
            string payload = get_robot_event_payload(8, points.dump());
            // cout << payload << endl;
            while (!exitFlag.load() && !mosq_connect)
            {
                this_thread::sleep_for(std::chrono::seconds(3));
            }

            publishMessage(mosq, payload.c_str(), string("robot/" + device_sn + "/event").c_str());
        }
        while (!exitFlag.load())
        {
            string status_payload = get_robot_status_payload();
            if (!status_payload.empty())
            {
                // cout << "发送心跳" << endl;
                publishMessage(mosq, status_payload.c_str(), string("robot/" + device_sn + "/state").c_str());
            }

            this_thread::sleep_for(std::chrono::seconds(1));
        }
    } while (false);
    cout << "清理资源" << endl;
    if (mosq)
    {
        mosquitto_loop_stop(mosq, true);
        mosquitto_disconnect(mosq);
        mosquitto_destroy(mosq);
    }
    if (local_mosq)
    {
        mosquitto_loop_stop(local_mosq, true);
        mosquitto_disconnect(local_mosq);
        mosquitto_destroy(local_mosq);
    }
    mosquitto_lib_cleanup();
}

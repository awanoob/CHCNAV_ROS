#ifndef __HC_MSG_PARSER_NODE_HPP_
#define __HC_MSG_PARSER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include <string>
#include <thread>
#include <chrono>
#include <map>
#include <set>
#include <utility>
#include <unistd.h>

#include "std_msgs/msg/header.hpp"
#include "msg_interfaces/msg/hc_sentence.hpp"
#include "msg_interfaces/msg/int8_array.hpp"
#include "msg_interfaces/msg/string.hpp"
#include "device_connector.hpp"
#include "hc_msg_parser.h"
#include "novatel_decode.hpp"

using namespace std;

// 标识华测协议信息类型
typedef enum _hc__msg_type_e
{
    HC__MSG_NMEA = 0,         // NMEA协议
    HC__MSG_CGI_SHORT_HEADER, // CGI SHORT HEADER 自定义协议
    HC__MSG_CGI_HEADER,       // CGI HEADER 自定义协议
    HC__MSG_NOVATEL,          // NovAtel 二进制协议 (BESTPOSB/HEADINGB 等)
} hc__msg_type_e;

// 单条华测协议结构体
typedef struct _hc__single_msg_t
{
    hc__msg_type_e msg_type;

    union msg_value
    {
        struct nmea
        {
            // 常规nmea head（指第一个字段不包含$的值，例如：GPGGA）只有5位，定义为6位是因为华测自定义协议中存在6位。再 +1 保存 '\0'
            char header[6 + 1];
        } nmea;

        struct cgi_header
        {
            unsigned short msg_id; // header协议消息号
        } cgi_header;

        struct cgi_short_header
        {
            unsigned short msg_id; // short协议消息号
        } cgi_short_header;
    } type_value;

    char value[HC_PROTOCOL_MAX_LEN]; // 数据存储空间
    unsigned int value_len;          // 存储的数据长度
} hc__single_msg_t;

/**
 * @brief 供解析器使用的回调函数
 * */
static int parser_read_handler(void *buffer, size_t size, size_t *size_read, void *parser_id);

/**
 * @brief 声明节点处理类，该类发布 nmea_sentence、hc_sentence 两个话题，初始化时传入一个已经初始化过的device_connector对象。
 *        并从该对象中获取数据并将解析后的协议发布。
 * */
class hc__msg_parser_node;

/**
 * @brief 消息接受时的回调函数，
 *
 * @param single_msg
 * @return int
 * */
static int msg_recv_callback(hc__single_msg_t single_msg, hc__msg_parser_node *node);

class hc__msg_parser_node
{
private:
    int state = -1;          // 标识初始化状态 -1 初始化失败，1 初始化成功
    unsigned int hz = 0;     // 消息发布频率（每秒最大发布消息数量）
    hc__msg_parser_t parser; // 数据解析器
    hc__msg_token_t token;   // token
    string node_name;        // 节点名称
    // 每个节点按协议类型和消息 ID 独立限流，避免不同 ID 共用日志计时器。
    std::map<std::pair<hc__msg_type_e, unsigned short>, std::chrono::steady_clock::time_point>
        last_received_id_log_times;
    std::set<unsigned short> warned_unsupported_novatel_ids;
public:
    std::shared_ptr<rclcpp::Node> nh;         // 节点handle
    std::shared_ptr<rclcpp::Node> private_nh; // private 节点handle
    rclcpp::Publisher<msg_interfaces::msg::String>::SharedPtr nmea_puber;   // nmea topic
    rclcpp::Publisher<msg_interfaces::msg::HcSentence>::SharedPtr hc_puber;     // hc topic
    rclcpp::Publisher<msg_interfaces::msg::BESTPOS>::SharedPtr bestpos_puber;   // bestpos topic
    rclcpp::Publisher<msg_interfaces::msg::HEADING>::SharedPtr heading_puber;   // heading topic
    rclcpp::Subscription<msg_interfaces::msg::Int8Array>::SharedPtr write_suber; // sub topic

    msg_interfaces::msg::String nmea_msg = msg_interfaces::msg::String();    // nmea msg
    msg_interfaces::msg::HcSentence hc_msg = msg_interfaces::msg::HcSentence(); // hc msg

    int leap_seconds = 18; // GPS 闰秒，可通过 launch 参数 leap_seconds 覆盖

    hc__device_connector *device_connector; // 设备连接器

    bool enable_read = true;
    bool enable_write = true;

    /**
     * @brief 构建一个节点
     *
     * @param hz 消息发布频率（每秒最大发布消息数量）
     * @param device_connector 已经初始化的设备连接器
     * @param node_name 节点名称
     * */
    hc__msg_parser_node(unsigned int hz, hc__device_connector *device_connector, std::shared_ptr<rclcpp::Node> nh, std::shared_ptr<rclcpp::Node> private_nh, string node_name, bool enable_read = true, bool enable_write = true)
    {
        if (NULL != nh && NULL != private_nh && NULL != device_connector)
        {
            this->nh = nh;
            this->private_nh = private_nh;

            // 初始化nmea协议话题
            this->nmea_puber = this->nh->create_publisher<msg_interfaces::msg::String>("/chcnav/nmea_sentence", 1000);
            this->nmea_msg.header.frame_id = node_name;

            // 初始化华测自定义协议话题
            this->hc_puber = this->nh->create_publisher<msg_interfaces::msg::HcSentence>("/chcnav/hc_sentence", 1000);
            this->hc_msg.header.frame_id = node_name;

            // 初始化 NovAtel 解码后话题 (直接发布，不经过中间 novatel_sentence)
            this->bestpos_puber = this->nh->create_publisher<msg_interfaces::msg::BESTPOS>("/chcnav/bestpos", 1000);
            this->heading_puber = this->nh->create_publisher<msg_interfaces::msg::HEADING>("/chcnav/heading", 1000);

            // 读取闰秒参数
            this->private_nh->declare_parameter<int>("leap_seconds", this->leap_seconds);
            this->private_nh->get_parameter<int>("leap_seconds", this->leap_seconds);

            // 订阅写话题
            this->enable_read = enable_read;
            this->enable_write = enable_write;
            if (this->enable_write)
            {
                this->write_suber = this->private_nh->create_subscription<msg_interfaces::msg::Int8Array>("write", 20, std::bind(&hc__msg_parser_node::node_write, this, std::placeholders::_1));
            }

            // 初始化解析器
            hc__init_msg_parser(&this->parser, HC_PROTOCOL_MAX_LEN, parser_read_handler, this);

            this->device_connector = device_connector;
            this->hz = hz;
            this->node_name = node_name;

            this->state = 1;
        }
        else
        {
            this->state = -1;
        }
    };

    /**
     * @brief 开始运行节点，解析并发布话题(节点是阻塞式运行的，可自行创建多进程实现并行)
     *
     * @param hc__single_msg_t 返回的消息结构体
     * */
    void node_start(void)
    {
        hc__single_msg_t single_msg;

        if (this->state != 1)
        {
            RCLCPP_ERROR(nh->get_logger(),"node init failed !");
            return;
        }
        RCLCPP_INFO(nh->get_logger(), "node init succeeded");
        // 创建单线程执行器
        //rclcpp::executors::SingleThreadedExecutor spinner;
        // 启动执行器
        //spinner.add_node(nh);
        //spinner.spin();
        // 创建ROS 2回调队列
        auto callback_group = nh->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        // 创建ROS 2异步执行器
        auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
        // 启动异步执行器
        executor->add_node(nh);

        // 在独立线程中 spin executor, 让订阅回调 (如 /write 接收 RTCM) 能被真正派发;
        // 主线程继续跑串口解析的 while 循环。
        std::thread spin_thread([executor]() { executor->spin(); });
        spin_thread.detach();

        usleep(300 * 1000); // 等待异步执行器启动完成
 
        if (!this->enable_read)
        {
            RCLCPP_INFO(nh->get_logger(), "write-only node started, waiting for write callbacks");
            while (rclcpp::ok())
            {
                device_connector->judge_connect_state();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            return;
        }
 
        rclcpp::Rate loop_rate(this->hz);
        while (rclcpp::ok()) // 此处循环表示直到成功取到一次数据（指通过校验，hc cgi 自定义协议或者 nmea 协议）后才 break 该层循环进入 sleep
        {
            while (1)
            {
                device_connector->judge_connect_state();
                 
                hc__msg_parser_scan(&this->parser, &this->token);

                switch (token.type)
                {
                    case HC__TOKERN_HC_SHORT_MSG:
                    
                        single_msg.msg_type = HC__MSG_CGI_SHORT_HEADER;
                        single_msg.type_value.cgi_header.msg_id = (this->token.token_value.value[7] << 8) + this->token.token_value.value[6];
                        memcpy(single_msg.value, this->token.token_value.value, this->token.token_value.value_len);
                        single_msg.value_len = this->token.token_value.value_len;
                        break;
                    case HC__TOKERN_HC_MSG:
                        single_msg.msg_type = HC__MSG_CGI_HEADER;
                        single_msg.type_value.cgi_header.msg_id = (this->token.token_value.value[7] << 8) + this->token.token_value.value[6];
                        memcpy(single_msg.value, this->token.token_value.value, this->token.token_value.value_len);
                        single_msg.value_len = this->token.token_value.value_len;
                        break;
                    case HC__TOKERN_NMEA_MGS:
                        single_msg.msg_type = HC__MSG_NMEA;

                        if (this->token.token_value.value[6] == ',')
                            memcpy(single_msg.type_value.nmea.header, this->token.token_value.value + 1, 5);
                        else
                            memcpy(single_msg.type_value.nmea.header, this->token.token_value.value + 1, 6);

                        memcpy(single_msg.value, this->token.token_value.value, this->token.token_value.value_len);
                        single_msg.value_len = this->token.token_value.value_len;
                        break;

                    case HC__TOKERN_NOVATEL_MSG:
                        single_msg.msg_type = HC__MSG_NOVATEL;
                        // NovAtel 消息号位于帧头 byte4-5, 小端，必须 cast 到 unsigned 避免符号扩展
                        single_msg.type_value.cgi_header.msg_id =
                            ((unsigned char)this->token.token_value.value[5] << 8) |
                            (unsigned char)this->token.token_value.value[4];
                        memcpy(single_msg.value, this->token.token_value.value, this->token.token_value.value_len);
                        single_msg.value_len = this->token.token_value.value_len;
                        break;

                    case HC__TOKERN_NONE:
                    case HC__TOKERN_ERROR:
                    default:
                        parser.error.error_code = HC__STATE_NONE;
                        memset(parser.error.description, 0x00, sizeof(parser.error.description));
                        parser.state = HC__STATE_S0;
                        break;
                }

                // 直到取到了一条合法消息才会休眠
                if (token.type == HC__TOKERN_HC_MSG || token.type == HC__TOKERN_NMEA_MGS || token.type == HC__TOKERN_HC_SHORT_MSG || token.type == HC__TOKERN_NOVATEL_MSG)
                {
                    msg_recv_callback(single_msg, this);
                    memset(&single_msg, 0, sizeof(hc__single_msg_t));
                    break;
                }
            }
            loop_rate.sleep();
        };
    };

    /**
     * @brief 获取私有对象节点名称
     * */
    string get_node_name(void) { return this->node_name; }

    /**
     * @brief 首次收到每种消息 ID 时立即打印，此后各 ID 每 5 秒最多打印一次。
     *        只在主线程的解析回调中调用，使用单调时钟避免 ROS 时间跳变影响限流。
     */
    void log_received_message_id(hc__msg_type_e msg_type, unsigned short msg_id)
    {
        const char *protocol;
        switch (msg_type)
        {
            case HC__MSG_CGI_HEADER: protocol = "CGI"; break;
            case HC__MSG_CGI_SHORT_HEADER: protocol = "CGI-short"; break;
            case HC__MSG_NOVATEL: protocol = "NovAtel"; break;
            default: return;
        }

        const auto key = std::make_pair(msg_type, msg_id);
        const auto now = std::chrono::steady_clock::now();
        const auto last = last_received_id_log_times.find(key);
        if (last != last_received_id_log_times.end() &&
            now - last->second < std::chrono::seconds(5))
            return;

        last_received_id_log_times[key] = now;
        RCLCPP_INFO(nh->get_logger(), "%s data receiving, msg_id=0x%04X",
                    protocol, static_cast<unsigned int>(msg_id));
    }

    void warn_unsupported_novatel_once(unsigned short msg_id)
    {
        if (warned_unsupported_novatel_ids.insert(msg_id).second)
            RCLCPP_WARN(nh->get_logger(), "NovAtel msg_id=0x%04X has no decoder; skipping",
                        static_cast<unsigned int>(msg_id));
    }

    /**
     * @brief 设备写入信息话题回调函数
     * */
    void node_write(const msg_interfaces::msg::Int8Array::ConstSharedPtr msg)
    {
        if (!msg->data.empty())
            this->device_connector->write((char *)msg->data.data(), msg->data.size());
    };

    ~hc__msg_parser_node() { this->device_connector->disconnect(); }
};

int parser_read_handler(void *buffer, size_t size, size_t *size_read, void *parser_id)
{
    hc__msg_parser_node *parser_node = (hc__msg_parser_node *)parser_id;

    int read_size = parser_node->device_connector->read((char *)buffer, size);
    if (read_size > 0 && static_cast<size_t>(read_size) <= size)
        *size_read = read_size;
    else
        *size_read = 0;

    return 0;
};

int msg_recv_callback(hc__single_msg_t single_msg, hc__msg_parser_node *node)
{
    unsigned int index;
    char raw_xor_string[5];
    unsigned char xor_check_uchar;
    // 由此函数发布的数据都是未经过 crc、xor 校验的协议数据

    // 但是 nmea 在此处经过校验再发布
    // 按设计功能划分方式来说不应该在此处校验，应该在 nmea 对应的 process_node 中校验。
    // 但考虑到目前 nmea 并不需要做后续处理（已经是ASCII字符串），为节省话题及节点资源，在此处校验
    switch (single_msg.msg_type)
    {
        case HC__MSG_NMEA:
            if (single_msg.value_len < 5)
                return -1;

            //node->nmea_msg.header.seq++;
            node->nmea_msg.header.stamp = node->nh->now();
            node->nmea_msg.sentence.clear();

            char nmea_end_2[2];
            nmea_end_2[0] = single_msg.value[single_msg.value_len - 2];
            nmea_end_2[1] = single_msg.value[single_msg.value_len - 1];

            // 去除nmea最后的\r\n，如需要则注释这两行
            single_msg.value[single_msg.value_len - 1] = '\0';
            single_msg.value[single_msg.value_len - 2] = '\0';

            node->nmea_msg.sentence.append(single_msg.value);

            // 校验 nmea
            xor_check_uchar = single_msg.value[0];
            for (index = 0; index < single_msg.value_len - 5; index++)
            {
                xor_check_uchar ^= single_msg.value[index]; // xor calculation
            }

            // 获取原始的异或校验值
            raw_xor_string[0] = '0';
            raw_xor_string[1] = 'x';
            raw_xor_string[2] = single_msg.value[single_msg.value_len - 4];
            raw_xor_string[3] = single_msg.value[single_msg.value_len - 3];
            raw_xor_string[4] = '\0';

            // 如果校验值与原始值一致则发布
            if (strtol(raw_xor_string, NULL, 16) != xor_check_uchar)
            {
                RCLCPP_WARN(node->nh->get_logger(), "NMEA xor check failed: %s", single_msg.value);
            }
            else if((nmea_end_2[0] != '\r') || (nmea_end_2[1] != '\n'))
            {
                RCLCPP_WARN(node->nh->get_logger(), "NMEA tail check failed: %s", single_msg.value);
            }
            else
            {
                RCLCPP_INFO_THROTTLE(node->nh->get_logger(), *node->nh->get_clock(), 5000,
                                     "NMEA data receiving");
                RCLCPP_DEBUG(node->nh->get_logger(), "NMEA received: %s", single_msg.value);
                node->nmea_puber->publish(node->nmea_msg);
            }
            break;

        case HC__MSG_CGI_HEADER:
            // 赋值msg id
            node->hc_msg.msg_id = single_msg.type_value.cgi_header.msg_id;

            // 发布时间
            //node->hc_msg.header.seq++;
            node->hc_msg.header.stamp = node->nh->now();

            // 赋值data
            node->hc_msg.data.resize(single_msg.value_len);
            memcpy(&node->hc_msg.data[0], single_msg.value, single_msg.value_len);

            node->log_received_message_id(single_msg.msg_type, single_msg.type_value.cgi_header.msg_id);
            RCLCPP_DEBUG(node->nh->get_logger(), "CGI received: msg_id=0x%04X len=%u",
                         single_msg.type_value.cgi_header.msg_id, single_msg.value_len);
            // 发布
            node->hc_puber->publish(node->hc_msg);
            break;

        case HC__MSG_CGI_SHORT_HEADER:
            // 赋值msg id
            node->hc_msg.msg_id = single_msg.type_value.cgi_short_header.msg_id;

            // 发布时间
            //node->hc_msg.header.seq++;
            node->hc_msg.header.stamp = node->nh->now();

            // 赋值data
            node->hc_msg.data.resize(single_msg.value_len);
            memcpy(&node->hc_msg.data[0], single_msg.value, single_msg.value_len);

            node->log_received_message_id(single_msg.msg_type, single_msg.type_value.cgi_short_header.msg_id);
            RCLCPP_DEBUG(node->nh->get_logger(), "CGI-short received: msg_id=0x%04X len=%u",
                         single_msg.type_value.cgi_short_header.msg_id, single_msg.value_len);
            // 发布
            node->hc_puber->publish(node->hc_msg);
            break;

        case HC__MSG_NOVATEL:
        {
            unsigned int msg_id = single_msg.type_value.cgi_header.msg_id;

            // 只处理二进制日志 (msg_type byte[6] == 0)
            if (single_msg.value_len > 6 && (unsigned char)single_msg.value[6] != 0)
            {
                RCLCPP_WARN(node->nh->get_logger(), "NovAtel skip non-binary log: msg_id=0x%04X msg_type=%d",
                            msg_id, (int)(unsigned char)single_msg.value[6]);
                break;
            }

            RCLCPP_DEBUG(node->nh->get_logger(), "NovAtel received: msg_id=0x%04X len=%u", msg_id, single_msg.value_len);

            // 构造 vector 供解码函数使用
            std::vector<int8_t> d(single_msg.value, single_msg.value + single_msg.value_len);
            rclcpp::Time stamp = node->nh->now();

            switch (msg_id)
            {
                case NOVATEL_MSG_ID_BESTPOS:
                    node->log_received_message_id(single_msg.msg_type, msg_id);
                    nv_decode_bestpos(d, stamp, node->leap_seconds,
                                      node->bestpos_puber, node->nh->get_logger());
                    break;
                case NOVATEL_MSG_ID_HEADING:
                    node->log_received_message_id(single_msg.msg_type, msg_id);
                    nv_decode_heading(d, stamp, node->leap_seconds,
                                      node->heading_puber, node->nh->get_logger());
                    break;
                default:
                    node->warn_unsupported_novatel_once(msg_id);
                    break;
            }
            break;
        }
        default:
            RCLCPP_WARN(node->nh->get_logger(), "unsupported protocol type: %d", single_msg.msg_type);
            break;
    }

    return 0;
}

#endif

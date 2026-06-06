/**
 * telemetry_gateway.cpp
 * Yocto BSP Telemetry Gateway — Application Layer
 * Author: Sumedh Thakre <tsunedh74@gmail.com>
 * GitHub: https://github.com/tsunedh74-droid
 *
 * Reads CAN frames from /dev/cantelemetry0 (via MCP2515 LKM),
 * encodes with MessagePack (mpack library), and publishes to
 * AWS IoT Core over MQTT/TLS using the AWS IoT C++ SDK.
 *
 * Build: cmake -DCMAKE_TOOLCHAIN_FILE=aarch64-rpi4-toolchain.cmake ..
 *
 * SPDX-License-Identifier: MIT
 */

#include <iostream>
#include <fstream>
#include <thread>
#include <atomic>
#include <chrono>
#include <vector>
#include <cstring>
#include <csignal>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/can.h>

// MessagePack (mpack header-only)
#include "mpack/mpack.h"

// AWS IoT C++ SDK
#include <aws/crt/Api.h>
#include <aws/iot/MqttClient.h>

// -------------------------------------------------------------------------
// Configuration — override via environment variables in production
// -------------------------------------------------------------------------
namespace Config {
    const char *DEVICE_PATH     = "/dev/cantelemetry0";
    const char *AWS_ENDPOINT    = "your-endpoint.iot.eu-west-1.amazonaws.com";
    const char *AWS_CLIENT_ID   = "telemetry-gw-rpi4-001";
    const char *AWS_CA_FILE     = "/etc/aws-iot/AmazonRootCA1.pem";
    const char *AWS_CERT_FILE   = "/etc/aws-iot/device.pem.crt";
    const char *AWS_KEY_FILE    = "/etc/aws-iot/private.pem.key";
    const char *MQTT_TOPIC      = "dt/gateway/rpi4/can/frames";
    const char *SHADOW_PREFIX   = "$aws/things/telemetry-gw-rpi4-001/shadow";
    constexpr uint32_t BATCH_SIZE      = 10;       // frames per MQTT publish
    constexpr uint32_t BATCH_TIMEOUT_MS = 100;     // max latency per batch
}

// -------------------------------------------------------------------------
// Signal handling
// -------------------------------------------------------------------------
static std::atomic<bool> g_running{true};

static void signal_handler(int sig) {
    std::cerr << "\n[Gateway] Signal " << sig << " received, shutting down\n";
    g_running.store(false);
}

// -------------------------------------------------------------------------
// CAN frame with metadata
// -------------------------------------------------------------------------
struct TimestampedFrame {
    struct can_frame frame;
    uint64_t         timestamp_us;  // monotonic clock, microseconds
};

// -------------------------------------------------------------------------
// MessagePack encoder
// Encodes a batch of CAN frames into a compact binary payload.
//
// Schema (MessagePack map):
//   { "gw": string, "ts": uint64, "frames": [ { "id":u32, "dlc":u8,
//                                                "data": bin } ] }
// -------------------------------------------------------------------------
class MsgPackEncoder {
public:
    static std::vector<uint8_t> encode(
        const std::vector<TimestampedFrame> &batch,
        const std::string &gateway_id)
    {
        char *data = nullptr;
        size_t size = 0;
        mpack_writer_t writer;
        mpack_writer_init_growable(&writer, &data, &size);

        mpack_start_map(&writer, 3);

        mpack_write_cstr(&writer, "gw");
        mpack_write_cstr(&writer, gateway_id.c_str());

        mpack_write_cstr(&writer, "ts");
        mpack_write_u64(&writer, batch.front().timestamp_us);

        mpack_write_cstr(&writer, "frames");
        mpack_start_array(&writer, (uint32_t)batch.size());

        for (const auto &tf : batch) {
            mpack_start_map(&writer, 3);

            mpack_write_cstr(&writer, "id");
            mpack_write_u32(&writer, tf.frame.can_id);

            mpack_write_cstr(&writer, "dlc");
            mpack_write_u8(&writer, tf.frame.can_dlc);

            mpack_write_cstr(&writer, "data");
            mpack_write_bin(&writer,
                            reinterpret_cast<const char *>(tf.frame.data),
                            tf.frame.can_dlc);

            mpack_finish_map(&writer);
        }

        mpack_finish_array(&writer);
        mpack_finish_map(&writer);

        if (mpack_writer_destroy(&writer) != mpack_ok) {
            std::cerr << "[Encoder] mpack write error\n";
            free(data);
            return {};
        }

        std::vector<uint8_t> result(data, data + size);
        free(data);
        return result;
    }
};

// -------------------------------------------------------------------------
// AWS IoT MQTT publisher
// -------------------------------------------------------------------------
class AwsIotPublisher {
public:
    AwsIotPublisher() : m_connected(false) {}

    bool connect() {
        Aws::Crt::ApiHandle api_handle;

        auto mqtt_client_conn_builder =
            Aws::Iot::MqttClientConnectionConfigBuilder(
                Config::AWS_CERT_FILE, Config::AWS_KEY_FILE);
        mqtt_client_conn_builder.WithCertificateAuthority(Config::AWS_CA_FILE);
        mqtt_client_conn_builder.WithEndpoint(Config::AWS_ENDPOINT);

        auto client_config = mqtt_client_conn_builder.Build();
        if (!client_config) {
            std::cerr << "[MQTT] Config build failed: "
                      << Aws::Crt::ErrorDebugString(client_config.LastError())
                      << "\n";
            return false;
        }

        m_client = std::make_unique<Aws::Iot::MqttClient>();
        m_connection = m_client->NewConnection(client_config);
        if (!m_connection) {
            std::cerr << "[MQTT] Connection create failed\n";
            return false;
        }

        std::promise<bool> connect_promise;
        auto connect_future = connect_promise.get_future();

        m_connection->OnConnectionCompleted =
            [&connect_promise](Aws::Iot::MqttConnection &, int error_code,
                               Aws::Crt::Mqtt::ReturnCode, bool) {
                connect_promise.set_value(error_code == 0);
            };

        m_connection->OnDisconnect =
            [this](Aws::Iot::MqttConnection &) {
                m_connected.store(false);
                std::cerr << "[MQTT] Disconnected — will reconnect\n";
            };

        if (!m_connection->Connect(Config::AWS_CLIENT_ID,
                                   true,    /* clean session */
                                   30000)) { /* keep-alive 30s */
            std::cerr << "[MQTT] Connect() failed\n";
            return false;
        }

        m_connected.store(connect_future.get());
        if (m_connected) {
            std::cout << "[MQTT] Connected to "
                      << Config::AWS_ENDPOINT << "\n";
        }
        return m_connected;
    }

    bool publish(const std::string &topic,
                 const std::vector<uint8_t> &payload,
                 Aws::Crt::Mqtt::QOS qos = AWS_MQTT_QOS_AT_LEAST_ONCE)
    {
        if (!m_connected) return false;

        auto buf = Aws::Crt::ByteCursorFromArray(
            payload.data(), payload.size());

        uint16_t packet_id;
        bool ok = m_connection->Publish(
            topic.c_str(), qos, false, buf, packet_id);

        return ok;
    }

    void disconnect() {
        if (m_connection && m_connected) {
            m_connection->Disconnect();
        }
    }

private:
    std::unique_ptr<Aws::Iot::MqttClient>           m_client;
    std::shared_ptr<Aws::Iot::MqttConnection>       m_connection;
    std::atomic<bool>                               m_connected;
};

// -------------------------------------------------------------------------
// CAN reader thread
// -------------------------------------------------------------------------
static void can_reader_thread(
    int fd,
    std::vector<TimestampedFrame> &batch,
    std::mutex &batch_mutex,
    std::condition_variable &batch_cv)
{
    while (g_running) {
        TimestampedFrame tf;
        ssize_t n = read(fd, &tf.frame, sizeof(tf.frame));
        if (n < 0) {
            if (errno == EINTR) continue;
            std::cerr << "[Reader] read() error: " << strerror(errno) << "\n";
            break;
        }
        if (n != sizeof(tf.frame)) continue;

        // Monotonic timestamp in microseconds
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        tf.timestamp_us = (uint64_t)ts.tv_sec * 1000000ULL +
                          ts.tv_nsec / 1000ULL;

        {
            std::unique_lock<std::mutex> lock(batch_mutex);
            batch.push_back(tf);
            if (batch.size() >= Config::BATCH_SIZE) {
                lock.unlock();
                batch_cv.notify_one();
            }
        }
    }
}

// -------------------------------------------------------------------------
// Main
// -------------------------------------------------------------------------
int main(int argc, char **argv)
{
    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::cout << "[Gateway] Yocto CAN Telemetry Gateway v1.0\n";
    std::cout << "[Gateway] Device: " << Config::DEVICE_PATH << "\n";

    // Open CAN char device
    int can_fd = open(Config::DEVICE_PATH, O_RDONLY);
    if (can_fd < 0) {
        std::cerr << "[Gateway] Cannot open "
                  << Config::DEVICE_PATH << ": "
                  << strerror(errno) << "\n";
        return EXIT_FAILURE;
    }

    // Connect to AWS IoT
    AwsIotPublisher publisher;
    if (!publisher.connect()) {
        std::cerr << "[Gateway] AWS IoT connection failed\n";
        close(can_fd);
        return EXIT_FAILURE;
    }

    // Shared batch state
    std::vector<TimestampedFrame> batch;
    batch.reserve(Config::BATCH_SIZE * 2);
    std::mutex              batch_mutex;
    std::condition_variable batch_cv;

    // Start CAN reader thread
    std::thread reader(can_reader_thread, can_fd,
                       std::ref(batch), std::ref(batch_mutex),
                       std::ref(batch_cv));

    uint64_t published_count = 0;

    while (g_running) {
        std::unique_lock<std::mutex> lock(batch_mutex);
        bool woke = batch_cv.wait_for(
            lock,
            std::chrono::milliseconds(Config::BATCH_TIMEOUT_MS),
            [&] { return batch.size() >= Config::BATCH_SIZE || !g_running; });

        if (batch.empty()) continue;

        // Drain current batch
        std::vector<TimestampedFrame> publish_batch;
        publish_batch.swap(batch);
        lock.unlock();

        // Encode to MessagePack
        auto payload = MsgPackEncoder::encode(publish_batch,
                                              Config::AWS_CLIENT_ID);
        if (payload.empty()) continue;

        // Publish to AWS IoT Core
        bool ok = publisher.publish(Config::MQTT_TOPIC, payload);
        if (ok) {
            published_count += publish_batch.size();
            std::cout << "[Gateway] Published batch of "
                      << publish_batch.size()
                      << " frames (total: " << published_count << ")"
                      << " payload=" << payload.size() << "B\n";
        } else {
            std::cerr << "[Gateway] Publish failed, "
                      << publish_batch.size() << " frames dropped\n";
        }
    }

    g_running = false;
    batch_cv.notify_all();
    reader.join();
    publisher.disconnect();
    close(can_fd);

    std::cout << "[Gateway] Shutdown complete. Total published: "
              << published_count << "\n";
    return EXIT_SUCCESS;
}

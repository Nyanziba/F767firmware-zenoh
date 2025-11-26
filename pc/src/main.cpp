#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
#include <cmath>

#include "imu.pb.h"
#include "zenoh-pico.h"

namespace {
std::atomic<bool> g_stop{false};

struct Options {
    std::string keyexpr = "demo/f767/imu";
    std::string locator = "udp/192.168.21.1:7447";
    std::string mode = "client";
    int publish_period_ms = 1000;
    bool subscribe = true;
};

void on_signal(int) {
    g_stop.store(true);
}

Options parse_args(int argc, char **argv) {
    Options opts;
    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (std::strcmp(arg, "--connect") == 0 && i + 1 < argc) {
            opts.locator = argv[++i];
        } else if (std::strcmp(arg, "--mode") == 0 && i + 1 < argc) {
            opts.mode = argv[++i];
        } else if (std::strcmp(arg, "--key") == 0 && i + 1 < argc) {
            opts.keyexpr = argv[++i];
        } else if (std::strcmp(arg, "--period") == 0 && i + 1 < argc) {
            opts.publish_period_ms = std::atoi(argv[++i]);
        } else if (std::strcmp(arg, "--no-sub") == 0) {
            opts.subscribe = false;
        }
    }
    if (opts.publish_period_ms <= 0) {
        opts.publish_period_ms = 1000;
    }
    return opts;
}

void print_keyexpr(const z_loaned_keyexpr_t *ke) {
    z_view_string_t key_view;
    z_keyexpr_as_view_string(ke, &key_view);
    std::cout << std::string(z_string_data(z_loan(key_view)), z_string_len(z_loan(key_view)));
}

void decode_sample(z_loaned_sample_t *sample, void *) {
    z_owned_slice_t slice;
    if (z_bytes_to_slice(z_sample_payload(sample), &slice) < 0) {
        std::cerr << "[zenoh] failed to clone payload" << std::endl;
        return;
    }

    const auto *data = z_slice_data(z_loan(slice));
    const auto len = z_slice_len(z_loan(slice));

    texnitis::telemetry::ImuSample imu;
    if (imu.ParseFromArray(data, static_cast<int>(len))) {
        std::cout << "[zenoh] rx ";
        print_keyexpr(z_sample_keyexpr(sample));
        std::cout << " seq=" << imu.sequence() << " ts_ms=" << imu.timestamp_ms() << " accel(mg)="
                  << imu.ax_mg() << "," << imu.ay_mg() << "," << imu.az_mg() << " gyro(dps)=" << imu.gx_dps()
                  << "," << imu.gy_dps() << "," << imu.gz_dps();
        if (!imu.source().empty()) {
            std::cout << " src=" << imu.source();
        }
        std::cout << std::endl;
    } else {
        std::cerr << "[zenoh] failed to decode ImuSample (" << len << " bytes)" << std::endl;
    }
    z_drop(z_move(slice));
}

bool publish_sample(z_owned_publisher_t &pub, uint32_t seq, const std::string &source) {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const auto ts_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now).count();

    texnitis::telemetry::ImuSample imu;
    imu.set_sequence(seq);
    imu.set_timestamp_ms(static_cast<uint64_t>(ts_ms));
    imu.set_source(source);
    imu.set_ax_mg(std::sin(seq * 0.05f) * 1000.0f);
    imu.set_ay_mg(std::cos(seq * 0.05f) * 1000.0f);
    imu.set_az_mg(980.0f);
    imu.set_gx_dps(std::sin(seq * 0.1f) * 25.0f);
    imu.set_gy_dps(std::cos(seq * 0.1f) * 25.0f);
    imu.set_gz_dps(0.5f * std::sin(seq * 0.05f));

    std::string encoded;
    if (!imu.SerializeToString(&encoded)) {
        std::cerr << "[zenoh] protobuf serialization failed" << std::endl;
        return false;
    }

    z_owned_bytes_t payload;
    if (z_bytes_copy_from_buf(&payload, reinterpret_cast<const uint8_t *>(encoded.data()), encoded.size()) < 0) {
        std::cerr << "[zenoh] payload copy failed" << std::endl;
        return false;
    }

    z_publisher_put_options_t opts;
    z_publisher_put_options_default(&opts);
    if (z_publisher_put(z_loan(pub), z_move(payload), &opts) < 0) {
        std::cerr << "[zenoh] publish failed" << std::endl;
        return false;
    }
    return true;
}
}  // namespace

int main(int argc, char **argv) {
    GOOGLE_PROTOBUF_VERIFY_VERSION;
    std::signal(SIGINT, on_signal);

    const Options opts = parse_args(argc, argv);
    std::cout << "[zenoh] connect=" << opts.locator << " key=" << opts.keyexpr << " period="
              << opts.publish_period_ms << "ms" << std::endl;

    z_owned_config_t config;
    if (z_config_default(&config) < 0) {
        std::cerr << "[zenoh] z_config_default failed" << std::endl;
        return 1;
    }
    if (zp_config_insert(z_loan_mut(config), Z_CONFIG_MODE_KEY, opts.mode.c_str()) < 0 ||
        zp_config_insert(z_loan_mut(config), Z_CONFIG_CONNECT_KEY, opts.locator.c_str()) < 0) {
        std::cerr << "[zenoh] config insert failed" << std::endl;
        z_drop(z_move(config));
        return 1;
    }

    z_owned_session_t session;
    if (z_open(&session, z_move(config), NULL) < 0) {
        std::cerr << "[zenoh] open failed" << std::endl;
        return 1;
    }
    if (zp_start_read_task(z_loan_mut(session), NULL) < 0 || zp_start_lease_task(z_loan_mut(session), NULL) < 0) {
        std::cerr << "[zenoh] start tasks failed" << std::endl;
        z_drop(z_move(session));
        return 1;
    }

    z_view_keyexpr_t ke;
    if (z_view_keyexpr_from_str(&ke, opts.keyexpr.c_str()) < 0) {
        std::cerr << "[zenoh] invalid key expression" << std::endl;
        z_drop(z_move(session));
        return 1;
    }

    z_owned_publisher_t pub;
    if (z_declare_publisher(z_loan(session), &pub, z_loan(ke), NULL) < 0) {
        std::cerr << "[zenoh] declare publisher failed" << std::endl;
        z_drop(z_move(session));
        return 1;
    }

    z_owned_subscriber_t sub;
    bool has_sub = false;
    if (opts.subscribe) {
        z_owned_closure_sample_t cb;
        z_closure(&cb, decode_sample, NULL, NULL);
        if (z_declare_subscriber(z_loan(session), &sub, z_loan(ke), z_move(cb), NULL) < 0) {
            std::cerr << "[zenoh] declare subscriber failed (publishing continues)" << std::endl;
        } else {
            has_sub = true;
        }
    }

    uint32_t seq = 0;
    const std::string source = "pc-zenoh";
    while (!g_stop.load()) {
        publish_sample(pub, seq++, source);
        std::this_thread::sleep_for(std::chrono::milliseconds(opts.publish_period_ms));
    }

    if (has_sub) {
        z_drop(z_move(sub));
    }
    z_drop(z_move(pub));
    z_drop(z_move(session));
    google::protobuf::ShutdownProtobufLibrary();
    return 0;
}

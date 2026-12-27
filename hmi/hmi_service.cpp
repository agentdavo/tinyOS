// SPDX-License-Identifier: MIT OR Apache-2.0

#include "hmi_service.hpp"

#include <cstddef>
#include <cstring>

#include "config/tsv.hpp"
#include "ethercat/master.hpp"
#include "fs/vfs.hpp"
#include "hal/shared/inet.hpp"
#include "hal/shared/tcp.hpp"
#include "hal/shared/websocket.hpp"
#include "kernel/main.hpp"
#include "machine/machine_registry.hpp"
#include "miniOS.hpp"
#include "ui/operator_api.hpp"
#include "ui/splash.hpp"
#include "ui/ui_builder_tsv.hpp"
#include "util.hpp"

namespace hmi {

namespace {

using kernel::net::inet::EthernetHeader;
using kernel::net::inet::IPv4Header;
using kernel::net::inet::UdpHeader;
using kernel::net::inet::bswap16;
using kernel::net::inet::bswap32;
using kernel::net::inet::checksum16;
using kernel::net::inet::ETHERTYPE_IPV4;
using kernel::net::inet::IPPROTO_ICMP;
using kernel::net::inet::IPPROTO_UDP;

constexpr uint32_t RAW_MAGIC = 0x4D484D49u; // "MHMI"
constexpr uint8_t VERSION = 1;
constexpr uint16_t ETHERTYPE_ARP = 0x0806;
constexpr uint16_t UDP_PORT_DHCP_SERVER = 67;
constexpr uint16_t UDP_PORT_DHCP_CLIENT = 68;

// B5: live preview — TSV-upload UDP listener. Editor / host bridge sends
// chunked TSV via UDP to this port; kernel reassembles into a static
// buffer and calls ui_builder::load_tsv on the last chunk.
// UDP_PORT_TSV_UPLOAD is the public Service::UDP_PORT_TSV_UPLOAD; aliased
// here so the file's existing references compile unchanged.
constexpr uint16_t UDP_PORT_TSV_UPLOAD = Service::UDP_PORT_TSV_UPLOAD;
// 16-byte chunk header (all little-endian to match the rest of the HMI
// protocol). Layout:
//   bytes 0-3  : magic 'T','S','V','U'
//   bytes 4-5  : session_id (uint16) — random; new value resets state
//   bytes 6-9  : offset (uint32) — byte offset in the TSV
//   bytes 10-11: chunk_len (uint16) — payload byte count in this packet
//   bytes 12-15: total_len (uint32) — full TSV size; last chunk has
//                offset + chunk_len == total_len
// Payload follows the 16-byte header; max sensible UDP payload over
// Ethernet without fragmentation is ~1456 bytes (1500 MTU - 20 IP - 8
// UDP - 16 header).
constexpr uint32_t TSV_UPLOAD_MAGIC = 0x55565354u;  // 'TSVU' (LE) → 'U','S','V','T'
struct TsvUploadHeader {
    uint32_t magic_le;
    uint16_t session_le;
    uint16_t reserved_le;
    uint32_t offset_le;
    uint16_t chunk_len_le;
    uint16_t reserved2_le;
    uint32_t total_len_le;
} __attribute__((packed));
static_assert(sizeof(TsvUploadHeader) == 20, "TsvUploadHeader layout");

// Receive buffer for the in-progress TSV upload. 256 KB headroom against
// the current ~156 KB embedded TSV. Lives at TU scope so it doesn't
// thunderbolt the bump-heap and so reset_tsv_rx can wipe state when a
// new session ID arrives.
constexpr size_t TSV_RX_BUF_BYTES = 256 * 1024;
alignas(8) uint8_t g_tsv_rx_buf[TSV_RX_BUF_BYTES];
// Separate reassembly buffer for the WebSocket live-preview server. It used
// to alias g_tsv_rx_buf, so an in-progress multi-chunk UDP TSV upload and an
// incoming WS frame — both stateful reassemblers driven by the same HMI
// worker — corrupted each other's partial data. Give the WS path its own.
alignas(8) uint8_t g_ws_rx_buf[TSV_RX_BUF_BYTES];
uint16_t g_tsv_rx_session = 0;
bool     g_tsv_rx_session_valid = false;
uint32_t g_tsv_rx_total_len = 0;
uint32_t g_tsv_rx_max_offset = 0;   // highest (offset+chunk_len) seen
uint64_t g_tsv_rx_last_packet_us = 0;
// Session owner: chunks from any other sender are ignored until the
// session has been idle for TSV_RX_IDLE_US. Sessions used to be keyed on
// the 16-bit id alone, so any host could inject chunks into another's.
uint32_t g_tsv_rx_src_ip = 0;
uint16_t g_tsv_rx_src_port = 0;
// One bit per byte of the upload. The old completeness test only compared
// the highest offset seen against total_len, so sending just the final
// chunk "completed" an upload made of stale buffer contents.
uint32_t g_tsv_rx_have[TSV_RX_BUF_BYTES / 32];
uint32_t g_tsv_rx_received = 0;      // distinct bytes received
uint64_t g_tsv_last_load_us = 0;
constexpr uint64_t TSV_RX_IDLE_US = 5000000ULL;       // abandon a stalled session
constexpr uint64_t TSV_MIN_RELOAD_US = 2000000ULL;    // at most one reload per 2 s

void reset_tsv_rx(uint16_t new_session, uint32_t total_len) {
    g_tsv_rx_session = new_session;
    g_tsv_rx_session_valid = true;
    g_tsv_rx_total_len = total_len;
    g_tsv_rx_max_offset = 0;
    g_tsv_rx_received = 0;
    std::memset(g_tsv_rx_have, 0, (total_len + 31u) / 32u * sizeof(uint32_t));
    // We don't zero the whole buffer — chunks just overwrite their
    // ranges. The buffer's content past the new total_len is stale
    // from a prior session but never read by load_tsv (which honours
    // the passed length).
}
constexpr uint32_t DHCP_MAGIC_COOKIE = 0x63825363u;
constexpr uint8_t DHCP_OPT_MSG_TYPE = 53;
constexpr uint8_t DHCP_OPT_REQ_IP = 50;
constexpr uint8_t DHCP_OPT_LEASE_TIME = 51;
constexpr uint8_t DHCP_OPT_SERVER_ID = 54;
constexpr uint8_t DHCP_OPT_T1 = 58;
constexpr uint8_t DHCP_OPT_T2 = 59;
constexpr uint8_t DHCP_OPT_SUBNET = 1;
constexpr uint8_t DHCP_OPT_ROUTER = 3;
constexpr uint8_t DHCP_OPT_END = 255;
constexpr uint8_t DHCP_DISCOVER = 1;
constexpr uint8_t DHCP_OFFER = 2;
constexpr uint8_t DHCP_REQUEST = 3;
constexpr uint8_t DHCP_ACK = 5;

enum class Opcode : uint8_t {
    Discover = 1,
    Status = 2,
    SymbolGet = 3,
    SymbolSet = 4,
};

enum class StatusCode : uint8_t {
    Ok = 0,
    BadFrame = 1,
    Unsupported = 2,
    NotFound = 3,
    NotWritable = 4,
};

struct ArpPacket {
    uint16_t htype_be;
    uint16_t ptype_be;
    uint8_t hlen;
    uint8_t plen;
    uint16_t oper_be;
    uint8_t sha[6];
    uint32_t spa_be;
    uint8_t tha[6];
    uint32_t tpa_be;
} __attribute__((packed));

struct IcmpEchoHeader {
    uint8_t type;
    uint8_t code;
    uint16_t checksum_be;
    uint16_t identifier_be;
    uint16_t sequence_be;
} __attribute__((packed));

struct RawMessageHeader {
    uint32_t magic_le;
    uint8_t version;
    uint8_t opcode;
    uint8_t status;
    uint8_t reserved;
    uint16_t payload_len_le;
    uint16_t sequence_le;
} __attribute__((packed));

struct StatusPayload {
    uint8_t master_a_state;
    uint8_t master_b_state;
    uint8_t active_page_len;
    uint8_t reserved;
    uint16_t master_a_slaves_le;
    uint16_t master_b_slaves_le;
    uint32_t master_a_cycles_le;
    uint32_t master_b_cycles_le;
    uint32_t local_ip_le;
    uint32_t netmask_le;
    uint32_t gateway_le;
    char active_page[24];
} __attribute__((packed));

struct SymbolPayload {
    uint8_t type;
    uint8_t reserved[3];
    int32_t value_le;
    char name[32];
} __attribute__((packed));

struct DhcpHeader {
    uint8_t op;
    uint8_t htype;
    uint8_t hlen;
    uint8_t hops;
    uint32_t xid_be;
    uint16_t secs_be;
    uint16_t flags_be;
    uint32_t ciaddr_be;
    uint32_t yiaddr_be;
    uint32_t siaddr_be;
    uint32_t giaddr_be;
    uint8_t chaddr[16];
    uint8_t sname[64];
    uint8_t file[128];
    uint32_t cookie_be;
    uint8_t options[128];
} __attribute__((packed));


uint16_t host_to_be16(uint16_t v) { return bswap16(v); }
uint16_t be16_to_host(uint16_t v) { return bswap16(v); }
uint32_t host_to_be32(uint32_t v) { return bswap32(v); }
uint32_t be32_to_host(uint32_t v) { return bswap32(v); }

uint32_t host_to_le32(uint32_t v) { return v; }
uint16_t host_to_le16(uint16_t v) { return v; }
uint32_t le32_to_host(uint32_t v) { return v; }
uint16_t le16_to_host(uint16_t v) { return v; }


constexpr uint8_t PING_STATE_IDLE = 0;
constexpr uint8_t PING_STATE_REQUESTED = 1;
constexpr uint8_t PING_STATE_INFLIGHT = 2;
constexpr uint8_t PING_STATE_OK = 3;
constexpr uint8_t PING_STATE_TIMEOUT = 4;
constexpr uint8_t PING_STATE_SEND_FAILED = 5;

uint64_t now_us() {
    auto* t = kernel::g_platform ? kernel::g_platform->get_timer_ops() : nullptr;
    return t ? t->get_system_time_us() : 0;
}

uint32_t clamp_u64_to_u32(uint64_t v) {
    return v > 0xFFFFFFFFULL ? 0xFFFFFFFFu : static_cast<uint32_t>(v);
}

uint8_t symbol_type_byte(machine::SymbolType t) {
    switch (t) {
        case machine::SymbolType::Bool: return 1;
        case machine::SymbolType::Int: return 2;
        case machine::SymbolType::Float: return 3;
    }
    return 0;
}

void fill_symbol_payload(SymbolPayload& out, const machine::Registry::Entry& entry) {
    out.type = symbol_type_byte(entry.type);
    out.reserved[0] = out.reserved[1] = out.reserved[2] = 0;
    int32_t raw = 0;
    switch (entry.type) {
        case machine::SymbolType::Bool: raw = entry.value.bool_value ? 1 : 0; break;
        case machine::SymbolType::Int: raw = entry.value.int_value; break;
        case machine::SymbolType::Float: raw = static_cast<int32_t>(entry.value.float_value); break;
    }
    out.value_le = static_cast<int32_t>(host_to_le32(static_cast<uint32_t>(raw)));
    kernel::util::k_snprintf(out.name, sizeof(out.name), "%s", entry.name);
}

// Hardware inputs are what the machine reports (DI, AI, EtherCAT TxPDO,
// drive status/actuals). A remote client must never be able to spoof one —
// estop, door_interlock and limit_* are declared writable=1 so the ladder /
// simulation can drive them, but over the network that would let any host
// fake a closed door or a released e-stop until the next input sync.
bool is_hardware_input(machine::Registry::SignalSource src) {
    using S = machine::Registry::SignalSource;
    switch (src) {
        case S::EcDi: case S::EcAiUni: case S::EcAiBip:
        case S::EcTxBit: case S::EcTxS16: case S::EcTxU16: case S::EcTxS32: case S::EcTxU32:
        case S::EcTxPin: case S::EcStatusWord: case S::EcPositionActual:
        case S::EcVelocityActual: case S::EcErrorCode: case S::EcDriveMode:
        case S::EcDigitalInputs:
            return true;
        default:
            return false;
    }
}

bool bound_to_hardware_input(const char* name) {
    const auto& reg = machine::g_registry;
    for (size_t i = 0; i < reg.signal_binding_count(); ++i) {
        const auto* b = reg.signal_binding(i);
        if (b && b->used && kernel::util::kstrcmp(b->name, name) == 0) {
            return is_hardware_input(b->source);
        }
    }
    return false;
}

// Shared by the raw-ethertype and UDP transports (they used to carry two
// copies of this logic).
StatusCode remote_symbol_set(const SymbolPayload& req, SymbolPayload& out, bool enabled) {
    if (!enabled) return StatusCode::NotWritable;
    char name[sizeof(req.name) + 1] = {};
    for (size_t i = 0; i < sizeof(req.name) && req.name[i]; ++i) name[i] = req.name[i];
    size_t idx = 0;
    if (!machine::g_registry.find(name, idx)) return StatusCode::NotFound;
    const auto* entry = machine::g_registry.entry(idx);
    if (!entry || !entry->writable || bound_to_hardware_input(name)) return StatusCode::NotWritable;
    const int32_t value = static_cast<int32_t>(le32_to_host(static_cast<uint32_t>(req.value_le)));
    bool ok = false;
    switch (entry->type) {
        case machine::SymbolType::Bool: ok = machine::g_registry.set_bool(name, value != 0); break;
        case machine::SymbolType::Int: ok = machine::g_registry.set_int(name, value); break;
        case machine::SymbolType::Float: ok = machine::g_registry.set_float(name, static_cast<float>(value)); break;
    }
    if (!ok) return StatusCode::NotWritable;
    if (const auto* updated = machine::g_registry.entry(idx)) fill_symbol_payload(out, *updated);
    return StatusCode::Ok;
}

// Replacing the operator UI mid-cycle would swap the controls under the
// operator's hands (and the reload holds the UI lock for the parse).
bool ui_upload_allowed(const Config& cfg, const char*& why) {
    if (!cfg.ui_upload_enable) { why = "ui upload disabled (hmi ui_upload_enable=0)"; return false; }
    const auto mode = kernel::ui::operator_api::machine_snapshot().mode;
    if (mode == kernel::ui::operator_api::Mode::Running || mode == kernel::ui::operator_api::Mode::Paused || mode == kernel::ui::operator_api::Mode::Homing) {
        why = "machine busy (cycle or homing running)";
        return false;
    }
    return true;
}


// Live-preview WebSocket Origin gate: the transport's defaults plus the
// one origin configured with `hmi key=ws_origin`.
bool hmi_origin_ok(const char* origin, size_t len) noexcept {
    if (kernel::net::WebSocketServer::default_origin_ok(origin, len)) return true;
    const char* extra = g_service.config().ws_origin;
    const size_t n = kernel::util::kstrlen(extra);
    return origin && n != 0 && n == len && std::memcmp(origin, extra, n) == 0;
}

struct HmiLoadCtx {
    Config cfg{};
    bool ok = true;
};

void record_cb(const config::Record& rec, void* raw_ctx) noexcept {
    auto* ctx = static_cast<HmiLoadCtx*>(raw_ctx);
    if (!ctx || rec.type != "hmi") return;
    const auto key = rec.get("key");
    const auto value = rec.get("value");
    if (key.empty() || value.empty()) {
        ctx->ok = false;
        return;
    }
    uint32_t u32 = 0;
    if (key == "dhcp_enable") {
        ctx->cfg.dhcp_enable = value != "0";
    } else if (key == "static_ip") {
        ctx->ok = kernel::util::ipv4_to_uint32(value, ctx->cfg.static_ip);
    } else if (key == "netmask") {
        ctx->ok = kernel::util::ipv4_to_uint32(value, ctx->cfg.netmask);
    } else if (key == "gateway") {
        ctx->ok = kernel::util::ipv4_to_uint32(value, ctx->cfg.gateway);
    } else if (key == "udp_port") {
        ctx->ok = rec.get_u32("value", u32);
        if (ctx->ok) ctx->cfg.udp_port = static_cast<uint16_t>(u32);
    } else if (key == "dhcp_timeout_ms") {
        ctx->ok = rec.get_u32("value", ctx->cfg.dhcp_timeout_ms);
    } else if (key == "ping_selftest_enable") {
        ctx->cfg.ping_selftest_enable = value != "0";
    } else if (key == "ping_selftest_target") {
        ctx->ok = kernel::util::ipv4_to_uint32(value, ctx->cfg.ping_selftest_target);
    } else if (key == "ping_selftest_delay_ms") {
        ctx->ok = rec.get_u32("value", ctx->cfg.ping_selftest_delay_ms);
    } else if (key == "ping_selftest_timeout_ms") {
        ctx->ok = rec.get_u32("value", ctx->cfg.ping_selftest_timeout_ms);
    } else if (key == "remote_write_enable") {
        ctx->cfg.remote_write_enable = value != "0";
    } else if (key == "ui_upload_enable") {
        ctx->cfg.ui_upload_enable = value != "0";
    } else if (key == "ws_origin") {
        const size_t n = value.size() < sizeof(ctx->cfg.ws_origin) - 1 ? value.size() : sizeof(ctx->cfg.ws_origin) - 1;
        std::memcpy(ctx->cfg.ws_origin, value.data(), n);
        ctx->cfg.ws_origin[n] = '\0';
    }
}

void log_ip_line(const char* prefix, uint32_t ip) {
    char ip_buf[16];
    char line[96];
    kernel::util::uint32_to_ipv4_str(ip, std::span<char>(ip_buf, sizeof(ip_buf)));
    kernel::util::k_snprintf(line, sizeof(line), "%s%s\n", prefix, ip_buf);
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) uart->puts(line);
}

// Persist a successfully-loaded TSV to the VFS so it survives reboot.
// vfs::write_blob tries the FAT32 backend first; on failure it falls
// back to an in-RAM shadow that lasts the kernel session. Either way
// subsequent vfs::lookup("system/ui/embedded_ui.tsv", ...) returns
// the new content, and on reboot mount_sd() re-registers it from FAT.
void persist_uploaded_tsv(const uint8_t* buf, size_t len) noexcept {
    bool persistent = false;
    const bool ok = kernel::vfs::write_blob(
        "system/ui/embedded_ui.tsv", buf, len, &persistent);
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        char line[96];
        kernel::util::k_snprintf(line, sizeof(line),
            "[hmi] tsv persist %s storage=%s bytes=%lu\n",
            ok ? "OK" : "FAIL",
            persistent ? "fat32" : "ram-shadow",
            static_cast<unsigned long>(len));
        uart->puts(line);
    }
}

} // namespace

Service g_service;

bool Service::load_tsv(const char* buf, size_t len) noexcept {
    if (!buf || len == 0) return false;
    HmiLoadCtx ctx;
    if (!config::parse(buf, len, &record_cb, &ctx) || !ctx.ok) return false;
    config_ = ctx.cfg;
    udp_port_ = config_.udp_port;
    return true;
}

bool Service::begin_ping(uint32_t dst_ip, uint32_t timeout_ms) noexcept {
    if (dst_ip == 0) return false;
    uint8_t expected = PING_STATE_IDLE;
    if (!ping_state_.compare_exchange_strong(expected, PING_STATE_REQUESTED, std::memory_order_acq_rel)) {
        return false;
    }
    last_ping_target_.store(dst_ip, std::memory_order_relaxed);
    last_ping_rtt_ms_.store(0, std::memory_order_relaxed);
    last_ping_result_.store(static_cast<uint8_t>(PingResult::Busy), std::memory_order_relaxed);
    ping_request_ip_.store(dst_ip, std::memory_order_relaxed);
    ping_timeout_ms_.store(timeout_ms ? timeout_ms : 1000u, std::memory_order_relaxed);
    ping_rtt_ms_.store(0, std::memory_order_relaxed);
    // Set the deadline once at request time. process_ping used to reset this
    // every iteration while state was REQUESTED, but state stays REQUESTED
    // while ARP is unresolved — so the deadline got pushed forward forever
    // and the ping never timed out.
    ping_deadline_us_ = now_us() + static_cast<uint64_t>(timeout_ms ? timeout_ms : 1000u) * 1000ULL;
    ping_ident_ = 0; // Sentinel — process_ping initialises ident/seq on first poll.
    return true;
}

bool Service::ping_ipv4_async(uint32_t dst_ip, uint32_t timeout_ms) noexcept {
    if (dst_ip == 0) return false;
    return begin_ping(dst_ip, timeout_ms);
}

// THREAD CONTRACT: this is the BLOCKING ping — it spins (yielding) until the
// HMI worker thread drives the ICMP state machine and RX poll to completion.
// It MUST therefore be called from a DIFFERENT thread than the HMI worker
// (today: the CLI thread). Calling it from the worker itself would deadlock —
// the loop driving process_ping()/poll never runs. Use ping_ipv4_async() from
// the worker / operator_api path.
Service::PingResult Service::ping_ipv4(uint32_t dst_ip, uint32_t timeout_ms, uint32_t& rtt_ms) noexcept {
    if (dst_ip == 0) return PingResult::BadAddress;
    if (!begin_ping(dst_ip, timeout_ms)) return PingResult::Busy;
    const uint64_t wait_until = now_us() + static_cast<uint64_t>(timeout_ms ? timeout_ms : 1000u) * 1000ULL + 500000ULL;
    for (;;) {
        const uint8_t state = ping_state_.load(std::memory_order_acquire);
        if (state == PING_STATE_OK) {
            rtt_ms = ping_rtt_ms_.load(std::memory_order_relaxed);
            last_ping_rtt_ms_.store(rtt_ms, std::memory_order_relaxed);
            last_ping_result_.store(static_cast<uint8_t>(PingResult::Ok), std::memory_order_relaxed);
            ping_state_.store(PING_STATE_IDLE, std::memory_order_release);
            return PingResult::Ok;
        }
        if (state == PING_STATE_TIMEOUT) {
            last_ping_result_.store(static_cast<uint8_t>(PingResult::Timeout), std::memory_order_relaxed);
            ping_state_.store(PING_STATE_IDLE, std::memory_order_release);
            return PingResult::Timeout;
        }
        if (state == PING_STATE_SEND_FAILED) {
            last_ping_result_.store(static_cast<uint8_t>(PingResult::SendFailed), std::memory_order_relaxed);
            ping_state_.store(PING_STATE_IDLE, std::memory_order_release);
            return PingResult::SendFailed;
        }
        if (now_us() >= wait_until) {
            last_ping_result_.store(static_cast<uint8_t>(PingResult::Timeout), std::memory_order_relaxed);
            ping_state_.store(PING_STATE_IDLE, std::memory_order_release);
            return PingResult::Timeout;
        }
        if (kernel::g_scheduler_ptr && kernel::g_platform) kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        else kernel::util::cpu_relax();
    }
}

Service::PingResult Service::ping_ipv4_str(const char* dst_ip, uint32_t timeout_ms, uint32_t& rtt_ms) noexcept {
    if (!dst_ip) return PingResult::BadAddress;
    uint32_t ip = 0;
    if (!kernel::util::ipv4_to_uint32(dst_ip, ip)) return PingResult::BadAddress;
    return ping_ipv4(ip, timeout_ms, rtt_ms);
}

void Service::publish_local_ip() noexcept {
    if (auto* nif = kernel::net::netif_get(nic_idx_)) nif->set_local_ip(local_ip_.load(std::memory_order_relaxed));
}

void Service::apply_static_config() noexcept {
    local_ip_.store(config_.static_ip, std::memory_order_relaxed); publish_local_ip();
    netmask_.store(config_.netmask, std::memory_order_relaxed);
    gateway_.store(config_.gateway, std::memory_order_relaxed);
    dhcp_bound_.store(false, std::memory_order_relaxed);
}

void Service::set_dhcp_enabled(bool en) noexcept {
    // Flipping off DHCP latches whatever live IP we already had into the
    // static-config slot so the operator's "current" view doesn't blank
    // out when they tap the toggle. Re-enabling DHCP resets the state
    // machine to Init so the worker's maybe_drive_dhcp picks it up.
    config_.dhcp_enable = en;
    if (!en) {
        config_.static_ip = local_ip_.load(std::memory_order_relaxed);
        config_.netmask   = netmask_.load(std::memory_order_relaxed);
        config_.gateway   = gateway_.load(std::memory_order_relaxed);
        apply_static_config();
        dhcp_state_ = DhcpState::Init;
    } else {
        dhcp_bound_.store(false, std::memory_order_relaxed);
        dhcp_state_ = DhcpState::Init;
        dhcp_deadline_us_ = 0;
        dhcp_t1_us_ = dhcp_t2_us_ = dhcp_expiry_us_ = 0;
    }
}

void Service::set_static_config(uint32_t ip, uint32_t netmask, uint32_t gateway) noexcept {
    config_.static_ip = ip;
    if (netmask) config_.netmask = netmask;
    if (gateway) config_.gateway = gateway;
    if (!config_.dhcp_enable) apply_static_config();
}

void Service::send_raw_response(kernel::hal::net::NetworkDriverOps& nic,
                                const uint8_t* dst_mac,
                                uint8_t opcode, uint8_t status,
                                const uint8_t* payload, size_t payload_len) noexcept {
    uint8_t frame[256]{};
    if (!dst_mac || payload_len + sizeof(EthernetHeader) + sizeof(RawMessageHeader) > sizeof(frame)) return;
    auto* eth = reinterpret_cast<EthernetHeader*>(frame);
    for (size_t i = 0; i < 6; ++i) {
        eth->dst[i] = dst_mac[i];
        eth->src[i] = mac_[i];
    }
    eth->ethertype_be = host_to_be16(ETHERTYPE);
    auto* hdr = reinterpret_cast<RawMessageHeader*>(frame + sizeof(EthernetHeader));
    hdr->magic_le = host_to_le32(RAW_MAGIC);
    hdr->version = VERSION;
    hdr->opcode = opcode;
    hdr->status = status;
    hdr->reserved = 0;
    hdr->payload_len_le = host_to_le16(static_cast<uint16_t>(payload_len));
    hdr->sequence_le = 0;
    if (payload_len && payload) {
        kernel::util::kmemcpy(frame + sizeof(EthernetHeader) + sizeof(RawMessageHeader), payload, payload_len);
    }
    const size_t frame_len = sizeof(EthernetHeader) + sizeof(RawMessageHeader) + payload_len;
    if (nic.send_packet(nic_idx_, frame, frame_len)) {
        tx_responses_.fetch_add(1, std::memory_order_relaxed);
    }
}

void Service::send_ipv4_packet(kernel::hal::net::NetworkDriverOps& nic,
                               const uint8_t* dst_mac,
                               uint32_t src_ip, uint32_t dst_ip,
                               const uint8_t* payload, size_t payload_len,
                               uint8_t protocol) noexcept {
    uint8_t frame[512]{};
    const size_t total = sizeof(EthernetHeader) + sizeof(IPv4Header) + payload_len;
    if (!dst_mac || total > sizeof(frame)) return;
    auto* eth = reinterpret_cast<EthernetHeader*>(frame);
    for (size_t i = 0; i < 6; ++i) {
        eth->dst[i] = dst_mac[i];
        eth->src[i] = mac_[i];
    }
    eth->ethertype_be = host_to_be16(ETHERTYPE_IPV4);

    auto* ip = reinterpret_cast<IPv4Header*>(frame + sizeof(EthernetHeader));
    ip->ver_ihl = 0x45;
    ip->dscp_ecn = 0;
    ip->total_len_be = host_to_be16(static_cast<uint16_t>(sizeof(IPv4Header) + payload_len));
    ip->ident_be = 0;
    ip->flags_frag_be = 0;
    ip->ttl = 64;
    ip->proto = protocol;
    ip->hdr_checksum_be = 0;
    ip->src_ip_be = host_to_be32(src_ip);
    ip->dst_ip_be = host_to_be32(dst_ip);
    ip->hdr_checksum_be = host_to_be16(
        checksum16(reinterpret_cast<const uint8_t*>(ip), sizeof(IPv4Header)));

    if (payload_len && payload) {
        kernel::util::kmemcpy(reinterpret_cast<uint8_t*>(ip) + sizeof(IPv4Header), payload, payload_len);
    }

    if (nic.send_packet(nic_idx_, frame, total)) {
        tx_responses_.fetch_add(1, std::memory_order_relaxed);
    }
}

void Service::send_udp_packet(kernel::hal::net::NetworkDriverOps& nic,
                              const uint8_t* dst_mac,
                              uint32_t src_ip, uint32_t dst_ip,
                              uint16_t src_port, uint16_t dst_port,
                              const uint8_t* payload, size_t payload_len,
                              uint8_t protocol) noexcept {
    (void)nic;
    if (protocol != IPPROTO_UDP) return;
    auto* netif = kernel::net::netif_get(nic_idx_);
    if (!netif) return;
    (void)kernel::net::udp_sendto(*netif, dst_mac, mac_,
                                  src_ip, dst_ip, src_port, dst_port,
                                  payload, payload_len);
}

void Service::send_arp_request(kernel::hal::net::NetworkDriverOps& nic,
                               uint32_t target_ip, bool log) noexcept {
    uint8_t frame[sizeof(EthernetHeader) + sizeof(ArpPacket)]{};
    auto* eth = reinterpret_cast<EthernetHeader*>(frame);
    auto* arp = reinterpret_cast<ArpPacket*>(frame + sizeof(EthernetHeader));
    for (size_t i = 0; i < 6; ++i) {
        eth->dst[i] = 0xFF;
        eth->src[i] = mac_[i];
        arp->sha[i] = mac_[i];
        arp->tha[i] = 0;
    }
    eth->ethertype_be = host_to_be16(ETHERTYPE_ARP);
    arp->htype_be = host_to_be16(1);
    arp->ptype_be = host_to_be16(ETHERTYPE_IPV4);
    arp->hlen = 6;
    arp->plen = 4;
    arp->oper_be = host_to_be16(1);
    arp->spa_be = host_to_be32(local_ip_.load(std::memory_order_relaxed));
    arp->tpa_be = host_to_be32(target_ip);
    if (log) log_ip_line("[hmi] arp who-has ", target_ip);
    (void)nic.send_packet(nic_idx_, frame, sizeof(frame));
}

void Service::send_udp_hmi_response(kernel::hal::net::NetworkDriverOps& nic,
                                    const uint8_t* dst_mac, uint32_t dst_ip, uint16_t dst_port,
                                    uint8_t opcode, uint8_t status,
                                    const uint8_t* payload, size_t payload_len) noexcept {
    uint8_t packet[256]{};
    if (payload_len + sizeof(RawMessageHeader) > sizeof(packet)) return;
    auto* hdr = reinterpret_cast<RawMessageHeader*>(packet);
    hdr->magic_le = host_to_le32(RAW_MAGIC);
    hdr->version = VERSION;
    hdr->opcode = opcode;
    hdr->status = status;
    hdr->reserved = 0;
    hdr->payload_len_le = host_to_le16(static_cast<uint16_t>(payload_len));
    hdr->sequence_le = 0;
    if (payload_len && payload) {
        kernel::util::kmemcpy(packet + sizeof(RawMessageHeader), payload, payload_len);
    }
    send_udp_packet(nic, dst_mac,
                    local_ip_.load(std::memory_order_relaxed), dst_ip,
                    udp_port_, dst_port,
                    packet, sizeof(RawMessageHeader) + payload_len);
}

void Service::send_arp_reply(kernel::hal::net::NetworkDriverOps& nic,
                             const uint8_t* dst_mac, uint32_t dst_ip) noexcept {
    uint8_t frame[sizeof(EthernetHeader) + sizeof(ArpPacket)]{};
    auto* eth = reinterpret_cast<EthernetHeader*>(frame);
    auto* arp = reinterpret_cast<ArpPacket*>(frame + sizeof(EthernetHeader));
    for (size_t i = 0; i < 6; ++i) {
        eth->dst[i] = dst_mac[i];
        eth->src[i] = mac_[i];
        arp->sha[i] = mac_[i];
        arp->tha[i] = dst_mac[i];
    }
    eth->ethertype_be = host_to_be16(ETHERTYPE_ARP);
    arp->htype_be = host_to_be16(1);
    arp->ptype_be = host_to_be16(ETHERTYPE_IPV4);
    arp->hlen = 6;
    arp->plen = 4;
    arp->oper_be = host_to_be16(2);
    arp->spa_be = host_to_be32(local_ip_.load(std::memory_order_relaxed));
    arp->tpa_be = host_to_be32(dst_ip);
    (void)nic.send_packet(nic_idx_, frame, sizeof(frame));
}

void Service::maybe_drive_dhcp(kernel::hal::net::NetworkDriverOps& nic) noexcept {
    if (!config_.dhcp_enable) return;
    const uint64_t now = now_us();
    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;

    switch (dhcp_state_) {
        case DhcpState::Init: {
            // Begin a fresh discover cycle. Static config has not been
            // applied yet — keep waiting for an OFFER until the initial
            // dhcp_timeout_ms elapses (then fall back to static).
            dhcp_deadline_us_ = now + static_cast<uint64_t>(config_.dhcp_timeout_ms) * 1000ULL;
            dhcp_retry_us_ = 0;
            dhcp_state_ = DhcpState::Selecting;
            break;
        }
        case DhcpState::Selecting:
        case DhcpState::Requesting: {
            if (dhcp_deadline_us_ == UINT64_MAX) return;  // fell back already
            if (now >= dhcp_deadline_us_) {
                if (!configured()) apply_static_config();
                if (uart) uart->puts("[hmi] dhcp timeout, using fallback config\n");
                dhcp_deadline_us_ = UINT64_MAX;
                dhcp_retry_us_ = UINT64_MAX;
                return;
            }
            if (now < dhcp_retry_us_) return;
            if (dhcp_state_ == DhcpState::Selecting) {
                dhcp_xid_ = 0x484D4900u ^ static_cast<uint32_t>(now);
                send_dhcp_discover(nic);
            } else {
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Selecting);
            }
            dhcp_retry_us_ = now + 500000ULL;
            break;
        }
        case DhcpState::Bound: {
            if (dhcp_expiry_us_ != 0 && now >= dhcp_expiry_us_) {
                if (uart) uart->puts("[hmi] dhcp lease expired\n");
                dhcp_state_ = DhcpState::Init;
                dhcp_bound_.store(false, std::memory_order_relaxed);
                local_ip_.store(0, std::memory_order_relaxed); publish_local_ip();
                return;
            }
            if (dhcp_t2_us_ != 0 && now >= dhcp_t2_us_) {
                if (uart) uart->puts("[hmi] dhcp rebind (T2)\n");
                dhcp_xid_ = 0x484D4900u ^ static_cast<uint32_t>(now);
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Rebinding);
                dhcp_state_ = DhcpState::Rebinding;
                dhcp_retry_us_ = now + 4000000ULL;  // retry every 4s
                return;
            }
            if (dhcp_t1_us_ != 0 && now >= dhcp_t1_us_) {
                if (uart) uart->puts("[hmi] dhcp renew (T1)\n");
                dhcp_xid_ = 0x484D4900u ^ static_cast<uint32_t>(now);
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Renewing);
                dhcp_state_ = DhcpState::Renewing;
                dhcp_retry_us_ = now + 4000000ULL;
                return;
            }
            break;
        }
        case DhcpState::Renewing: {
            if (now >= dhcp_t2_us_) {
                if (uart) uart->puts("[hmi] dhcp rebind (T2 reached during renew)\n");
                dhcp_xid_ = 0x484D4900u ^ static_cast<uint32_t>(now);
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Rebinding);
                dhcp_state_ = DhcpState::Rebinding;
                dhcp_retry_us_ = now + 4000000ULL;
                return;
            }
            if (now >= dhcp_retry_us_) {
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Renewing);
                dhcp_retry_us_ = now + 4000000ULL;
            }
            break;
        }
        case DhcpState::Rebinding: {
            if (now >= dhcp_expiry_us_) {
                if (uart) uart->puts("[hmi] dhcp lease expired during rebind\n");
                dhcp_state_ = DhcpState::Init;
                dhcp_bound_.store(false, std::memory_order_relaxed);
                local_ip_.store(0, std::memory_order_relaxed); publish_local_ip();
                return;
            }
            if (now >= dhcp_retry_us_) {
                send_dhcp_request(nic, dhcp_offer_ip_, dhcp_server_id_, DhcpRequestKind::Rebinding);
                dhcp_retry_us_ = now + 4000000ULL;
            }
            break;
        }
    }
}

void Service::send_dhcp_discover(kernel::hal::net::NetworkDriverOps& nic) noexcept {
    DhcpHeader dhcp{};
    dhcp.op = 1;
    dhcp.htype = 1;
    dhcp.hlen = 6;
    dhcp.xid_be = host_to_be32(dhcp_xid_);
    dhcp.flags_be = host_to_be16(0x8000);
    for (size_t i = 0; i < 6; ++i) dhcp.chaddr[i] = mac_[i];
    dhcp.cookie_be = host_to_be32(DHCP_MAGIC_COOKIE);
    size_t o = 0;
    dhcp.options[o++] = DHCP_OPT_MSG_TYPE; dhcp.options[o++] = 1; dhcp.options[o++] = DHCP_DISCOVER;
    dhcp.options[o++] = 55; dhcp.options[o++] = 3; dhcp.options[o++] = DHCP_OPT_SUBNET; dhcp.options[o++] = DHCP_OPT_ROUTER; dhcp.options[o++] = DHCP_OPT_SERVER_ID;
    dhcp.options[o++] = 61; dhcp.options[o++] = 7; dhcp.options[o++] = 1;
    for (size_t i = 0; i < 6; ++i) dhcp.options[o++] = mac_[i];
    dhcp.options[o++] = DHCP_OPT_END;
    uint8_t bcast[6]{0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    send_udp_packet(nic, bcast, 0u, 0xFFFFFFFFu, UDP_PORT_DHCP_CLIENT, UDP_PORT_DHCP_SERVER,
                    reinterpret_cast<const uint8_t*>(&dhcp), sizeof(dhcp));
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) uart->puts("[hmi] dhcp discover\n");
}

void Service::send_dhcp_request(kernel::hal::net::NetworkDriverOps& nic,
                                uint32_t requested_ip, uint32_t server_id,
                                DhcpRequestKind kind) noexcept {
    DhcpHeader dhcp{};
    dhcp.op = 1;
    dhcp.htype = 1;
    dhcp.hlen = 6;
    dhcp.xid_be = host_to_be32(dhcp_xid_);
    // For Selecting we haven't been assigned an IP yet → ciaddr=0 and the
    // broadcast flag asks the server to broadcast the ACK. For Renewing /
    // Rebinding the client already has an IP (in ciaddr) so the server
    // can unicast the ACK back; broadcast flag stays clear.
    if (kind == DhcpRequestKind::Selecting) {
        dhcp.flags_be = host_to_be16(0x8000);
        dhcp.ciaddr_be = 0;
    } else {
        dhcp.flags_be = 0;
        dhcp.ciaddr_be = host_to_be32(local_ip_.load(std::memory_order_relaxed));
    }
    for (size_t i = 0; i < 6; ++i) dhcp.chaddr[i] = mac_[i];
    dhcp.cookie_be = host_to_be32(DHCP_MAGIC_COOKIE);
    size_t o = 0;
    dhcp.options[o++] = DHCP_OPT_MSG_TYPE; dhcp.options[o++] = 1; dhcp.options[o++] = DHCP_REQUEST;
    if (kind == DhcpRequestKind::Selecting) {
        // RFC 2131: only SELECTING carries requested-ip + server-id.
        // Renewing/Rebinding omit both — ciaddr is authoritative.
        dhcp.options[o++] = DHCP_OPT_REQ_IP; dhcp.options[o++] = 4;
        const uint32_t req_be = host_to_be32(requested_ip);
        kernel::util::kmemcpy(&dhcp.options[o], &req_be, 4); o += 4;
        dhcp.options[o++] = DHCP_OPT_SERVER_ID; dhcp.options[o++] = 4;
        const uint32_t srv_be = host_to_be32(server_id);
        kernel::util::kmemcpy(&dhcp.options[o], &srv_be, 4); o += 4;
    } else {
        (void)requested_ip;
        (void)server_id;
    }
    dhcp.options[o++] = 61; dhcp.options[o++] = 7; dhcp.options[o++] = 1;
    for (size_t i = 0; i < 6; ++i) dhcp.options[o++] = mac_[i];
    dhcp.options[o++] = DHCP_OPT_END;
    uint8_t bcast[6]{0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    send_udp_packet(nic, bcast, 0u, 0xFFFFFFFFu, UDP_PORT_DHCP_CLIENT, UDP_PORT_DHCP_SERVER,
                    reinterpret_cast<const uint8_t*>(&dhcp), sizeof(dhcp));
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        const char* kind_str = (kind == DhcpRequestKind::Selecting) ? "request" :
                               (kind == DhcpRequestKind::Renewing)  ? "request/renew" :
                                                                      "request/rebind";
        char line[48];
        kernel::util::k_snprintf(line, sizeof(line), "[hmi] dhcp %s\n", kind_str);
        uart->puts(line);
    }
}

bool Service::same_subnet(uint32_t a, uint32_t b) const noexcept {
    const uint32_t mask = netmask_.load(std::memory_order_relaxed);
    return (a & mask) == (b & mask);
}

uint32_t Service::next_hop_for(uint32_t dst_ip) const noexcept {
    const uint32_t gw = gateway_.load(std::memory_order_relaxed);
    return (gw != 0 && !same_subnet(local_ip_.load(std::memory_order_relaxed), dst_ip)) ? gw : dst_ip;
}

Service::ArpEntry* Service::arp_find(uint32_t ip) noexcept {
    if (ip == 0) return nullptr;
    for (auto& e : arp_table_) {
        if (e.ip == ip) return &e;
    }
    return nullptr;
}

Service::ArpEntry* Service::arp_lookup_valid(uint32_t ip, uint64_t now) noexcept {
    auto* e = arp_find(ip);
    if (!e || e->valid_until_us <= now) return nullptr;
    e->last_used_us = now;
    return e;
}

Service::ArpEntry* Service::arp_insert(uint32_t ip, const uint8_t* mac, uint64_t now) noexcept {
    if (ip == 0 || !mac) return nullptr;
    // Hit existing slot for this IP first; otherwise empty slot; otherwise LRU.
    ArpEntry* slot = arp_find(ip);
    if (!slot) {
        for (auto& e : arp_table_) {
            if (e.ip == 0) { slot = &e; break; }
        }
    }
    if (!slot) {
        slot = &arp_table_[0];
        for (auto& e : arp_table_) {
            if (e.last_used_us < slot->last_used_us) slot = &e;
        }
    }
    slot->ip = ip;
    for (size_t i = 0; i < 6; ++i) slot->mac[i] = mac[i];
    slot->valid_until_us = now + 5000000ULL;  // 5 s lifetime
    slot->last_used_us = now;
    slot->retry_us = 0;
    return slot;
}

void Service::arp_reset_all() noexcept {
    for (auto& e : arp_table_) e = ArpEntry{};
}

void Service::handle_icmp(uint32_t src_ip,
                          const uint8_t* payload, size_t payload_len) noexcept {
    if (!payload || payload_len < sizeof(IcmpEchoHeader)) return;
    const auto* icmp = reinterpret_cast<const IcmpEchoHeader*>(payload);
    if (icmp->type != 0 || icmp->code != 0) return;
    if (be16_to_host(icmp->identifier_be) != ping_ident_ || be16_to_host(icmp->sequence_be) != ping_seq_) return;
    if (src_ip != ping_request_ip_.load(std::memory_order_relaxed)) return;
    const uint64_t rtt_us = now_us() - ping_sent_at_us_;
    ping_rtt_ms_.store(static_cast<uint32_t>((rtt_us + 999ULL) / 1000ULL), std::memory_order_relaxed);
    last_ping_rtt_ms_.store(static_cast<uint32_t>((rtt_us + 999ULL) / 1000ULL), std::memory_order_relaxed);
    last_ping_result_.store(static_cast<uint8_t>(PingResult::Ok), std::memory_order_relaxed);
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        char ip_buf[16];
        char line[96];
        kernel::util::uint32_to_ipv4_str(src_ip, std::span<char>(ip_buf, sizeof(ip_buf)));
        kernel::util::k_snprintf(line, sizeof(line), "[hmi] ping reply src=%s rtt=%lums\n",
                                 ip_buf, static_cast<unsigned long>((rtt_us + 999ULL) / 1000ULL));
        uart->puts(line);
    }
    ping_state_.store(PING_STATE_OK, std::memory_order_release);
}

void Service::process_ping(kernel::hal::net::NetworkDriverOps& nic) noexcept {
    const uint8_t state = ping_state_.load(std::memory_order_acquire);
    if (state != PING_STATE_REQUESTED && state != PING_STATE_INFLIGHT) return;
    const uint64_t now = now_us();
    const uint32_t dst_ip = ping_request_ip_.load(std::memory_order_relaxed);
    if (dst_ip == 0 || !configured()) {
        last_ping_result_.store(static_cast<uint8_t>(PingResult::SendFailed), std::memory_order_relaxed);
        ping_state_.store(PING_STATE_SEND_FAILED, std::memory_order_release);
        return;
    }
    if (state == PING_STATE_REQUESTED && ping_ident_ == 0) {
        // Initialise sequencing once per ping request (begin_ping clears
        // ping_ident_ as a sentinel). Deadline is set in begin_ping;
        // resetting it here would push it forward on every ARP-wait
        // iteration and the ping would never time out.
        ping_ident_ = static_cast<uint16_t>(0x484dU ^ nic_idx_);
        ++ping_seq_;
    }
    if (now >= ping_deadline_us_) {
        if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
            char ip_buf[16];
            char line[96];
            kernel::util::uint32_to_ipv4_str(dst_ip, std::span<char>(ip_buf, sizeof(ip_buf)));
            kernel::util::k_snprintf(line, sizeof(line), "[hmi] ping timeout dst=%s seq=%u\n",
                                     ip_buf, static_cast<unsigned>(ping_seq_));
            uart->puts(line);
        }
        last_ping_result_.store(static_cast<uint8_t>(PingResult::Timeout), std::memory_order_relaxed);
        ping_state_.store(PING_STATE_TIMEOUT, std::memory_order_release);
        return;
    }

    const uint32_t next_hop = next_hop_for(dst_ip);
    ArpEntry* arp = arp_lookup_valid(next_hop, now);
    if (!arp) {
        ArpEntry* pending = arp_find(next_hop);
        const bool first_attempt = (pending == nullptr);
        const uint64_t retry_due = pending ? pending->retry_us : 0;
        if (now >= retry_due) {
            if (first_attempt) {
                if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                    char dst_buf[16];
                    char hop_buf[16];
                    char line[128];
                    kernel::util::uint32_to_ipv4_str(dst_ip, std::span<char>(dst_buf, sizeof(dst_buf)));
                    kernel::util::uint32_to_ipv4_str(next_hop, std::span<char>(hop_buf, sizeof(hop_buf)));
                    kernel::util::k_snprintf(line, sizeof(line), "[hmi] ping route dst=%s via=%s\n", dst_buf, hop_buf);
                    uart->puts(line);
                }
            }
            send_arp_request(nic, next_hop, first_attempt);
            // Track the pending request so concurrent flows don't all blast
            // ARP requests at the same dst. Re-issue at 250 ms cadence.
            if (!pending) {
                pending = arp_insert(next_hop, mac_, now);  // placeholder MAC, expires immediately
                if (pending) pending->valid_until_us = 0;
            }
            if (pending) pending->retry_us = now + 250000ULL;
        }
        ping_state_.store(PING_STATE_REQUESTED, std::memory_order_release);
        return;
    }

    if (state == PING_STATE_INFLIGHT) return;

    uint8_t packet[64]{};
    auto* icmp = reinterpret_cast<IcmpEchoHeader*>(packet);
    icmp->type = 8;
    icmp->code = 0;
    icmp->checksum_be = 0;
    icmp->identifier_be = host_to_be16(ping_ident_);
    icmp->sequence_be = host_to_be16(ping_seq_);
    const char probe[] = "miniOS-ping";
    kernel::util::kmemcpy(packet + sizeof(IcmpEchoHeader), probe, sizeof(probe));
    icmp->checksum_be = host_to_be16(
        checksum16(packet, sizeof(IcmpEchoHeader) + sizeof(probe)));
    if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
        char ip_buf[16];
        char line[96];
        kernel::util::uint32_to_ipv4_str(dst_ip, std::span<char>(ip_buf, sizeof(ip_buf)));
        kernel::util::k_snprintf(line, sizeof(line), "[hmi] ping send dst=%s seq=%u\n",
                                 ip_buf, static_cast<unsigned>(ping_seq_));
        uart->puts(line);
    }
    send_ipv4_packet(nic, arp->mac, local_ip_.load(std::memory_order_relaxed), dst_ip,
                     packet, sizeof(IcmpEchoHeader) + sizeof(probe), IPPROTO_ICMP);
    ping_sent_at_us_ = now;
    ping_state_.store(PING_STATE_INFLIGHT, std::memory_order_release);
}

void Service::handle_dhcp(kernel::hal::net::NetworkDriverOps& nic,
                          uint32_t,
                          const uint8_t* payload, size_t payload_len) noexcept {
    // Fixed BOOTP part + cookie. Options run to the end of the datagram:
    // demanding a full sizeof(DhcpHeader) (368 bytes) rejected servers that
    // pad replies only to the 300-byte BOOTP minimum.
    constexpr size_t kFixed = offsetof(DhcpHeader, options);
    if (!payload || payload_len < kFixed) return;
    // Only while DHCP is running and waiting for an answer, and only a
    // BOOTREPLY for our own MAC and transaction. Before, a broadcast ACK
    // with xid 0 rewrote IP/netmask/gateway even with DHCP disabled, in
    // any state, for any chaddr.
    if (!config_.dhcp_enable || dhcp_xid_ == 0) return;
    if (dhcp_state_ != DhcpState::Selecting && dhcp_state_ != DhcpState::Requesting &&
        dhcp_state_ != DhcpState::Renewing && dhcp_state_ != DhcpState::Rebinding) return;
    DhcpHeader msg{};
    std::memcpy(&msg, payload, payload_len < sizeof(msg) ? payload_len : sizeof(msg));
    const auto* dhcp = &msg;
    const size_t opt_len = (payload_len < sizeof(msg) ? payload_len : sizeof(msg)) - kFixed;
    if (dhcp->op != 2 || dhcp->htype != 1 || dhcp->hlen != 6) return;
    if (std::memcmp(dhcp->chaddr, mac_, 6) != 0) return;
    if (be32_to_host(dhcp->xid_be) != dhcp_xid_ || be32_to_host(dhcp->cookie_be) != DHCP_MAGIC_COOKIE) return;
    uint8_t msg_type = 0;
    uint32_t subnet = config_.netmask;
    uint32_t router = config_.gateway;
    uint32_t server_id = 0;
    uint32_t lease_time = 0;
    uint32_t t1 = 0;
    uint32_t t2 = 0;
    auto read_be32 = [&dhcp](size_t at) -> uint32_t {
        return (static_cast<uint32_t>(dhcp->options[at]) << 24) |
               (static_cast<uint32_t>(dhcp->options[at + 1]) << 16) |
               (static_cast<uint32_t>(dhcp->options[at + 2]) << 8) |
                static_cast<uint32_t>(dhcp->options[at + 3]);
    };
    size_t o = 0;
    while (o < opt_len) {
        const uint8_t code = dhcp->options[o++];
        if (code == DHCP_OPT_END) break;
        if (code == 0 || o >= opt_len) continue;
        const uint8_t len = dhcp->options[o++];
        if (o + len > opt_len) break;
        switch (code) {
            case DHCP_OPT_MSG_TYPE:   if (len >= 1) msg_type   = dhcp->options[o]; break;
            case DHCP_OPT_SUBNET:     if (len == 4) subnet     = read_be32(o); break;
            case DHCP_OPT_ROUTER:     if (len >= 4) router     = read_be32(o); break;
            case DHCP_OPT_SERVER_ID:  if (len == 4) server_id  = read_be32(o); break;
            case DHCP_OPT_LEASE_TIME: if (len == 4) lease_time = read_be32(o); break;
            case DHCP_OPT_T1:         if (len == 4) t1         = read_be32(o); break;
            case DHCP_OPT_T2:         if (len == 4) t2         = read_be32(o); break;
            default: break;
        }
        o += len;
    }
    const uint32_t yiaddr = be32_to_host(dhcp->yiaddr_be);
    // Not a usable host address: 0, broadcast, multicast, loopback.
    if (yiaddr == 0 || yiaddr == 0xFFFFFFFFu || (yiaddr >> 28) == 0xE || (yiaddr >> 24) == 127) return;
    // Once a server was chosen, only that server may answer.
    if (msg_type == DHCP_ACK && dhcp_server_id_ != 0 && server_id != 0 && server_id != dhcp_server_id_) return;
    if (msg_type == DHCP_OFFER && dhcp_state_ == DhcpState::Selecting) {
        dhcp_offer_ip_ = yiaddr;
        dhcp_server_id_ = server_id;
        log_ip_line("[hmi] dhcp offer ip=", yiaddr);
        dhcp_state_ = DhcpState::Requesting;
        send_dhcp_request(nic, yiaddr, server_id, DhcpRequestKind::Selecting);
    } else if (msg_type == DHCP_ACK && dhcp_state_ != DhcpState::Selecting) {
        local_ip_.store(yiaddr, std::memory_order_relaxed); publish_local_ip();
        netmask_.store(subnet, std::memory_order_relaxed);
        gateway_.store(router, std::memory_order_relaxed);
        dhcp_offer_ip_ = yiaddr;
        if (server_id) dhcp_server_id_ = server_id;
        // RFC 2131 defaults: T1 = lease/2, T2 = lease * 7/8.
        if (lease_time == 0) lease_time = 0xFFFFFFFFu;  // server gave none → treat as infinite
        if (t1 == 0) t1 = lease_time / 2;
        if (t2 == 0) t2 = lease_time - (lease_time / 8);  // ≈ 7/8
        dhcp_lease_seconds_ = lease_time;
        const uint64_t now = now_us();
        const uint64_t never = UINT64_MAX;
        dhcp_t1_us_     = (lease_time == 0xFFFFFFFFu) ? never : now + static_cast<uint64_t>(t1) * 1000000ULL;
        dhcp_t2_us_     = (lease_time == 0xFFFFFFFFu) ? never : now + static_cast<uint64_t>(t2) * 1000000ULL;
        dhcp_expiry_us_ = (lease_time == 0xFFFFFFFFu) ? never : now + static_cast<uint64_t>(lease_time) * 1000000ULL;
        dhcp_state_ = DhcpState::Bound;
        dhcp_bound_.store(true, std::memory_order_relaxed);
        if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
            char ip_buf[16];
            char line[160];
            kernel::util::uint32_to_ipv4_str(yiaddr, std::span<char>(ip_buf, sizeof(ip_buf)));
            if (lease_time == 0xFFFFFFFFu) {
                kernel::util::k_snprintf(line, sizeof(line),
                    "[hmi] dhcp lease ip=%s (infinite)\n", ip_buf);
            } else {
                kernel::util::k_snprintf(line, sizeof(line),
                    "[hmi] dhcp lease ip=%s lease=%lus t1=%lus t2=%lus\n",
                    ip_buf,
                    static_cast<unsigned long>(lease_time),
                    static_cast<unsigned long>(t1),
                    static_cast<unsigned long>(t2));
            }
            uart->puts(line);
        }
    }
}

void Service::handle_raw_hmi(kernel::hal::net::NetworkDriverOps& nic,
                             const uint8_t* src_mac,
                             const uint8_t* data, size_t len) noexcept {
    if (!data || len < sizeof(RawMessageHeader)) return;
    const auto* hdr = reinterpret_cast<const RawMessageHeader*>(data);
    if (hdr->magic_le != RAW_MAGIC || hdr->version != VERSION) {
        send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::BadFrame), nullptr, 0);
        return;
    }
    const size_t payload_len = hdr->payload_len_le;
    if (sizeof(RawMessageHeader) + payload_len > len) {
        send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::BadFrame), nullptr, 0);
        return;
    }
    const uint8_t* payload = data + sizeof(RawMessageHeader);
    rx_requests_.fetch_add(1, std::memory_order_relaxed);
    last_opcode_.store(hdr->opcode, std::memory_order_relaxed);

    switch (static_cast<Opcode>(hdr->opcode)) {
        case Opcode::Discover: {
            char payload_buf[64]{};
            kernel::util::k_snprintf(payload_buf, sizeof(payload_buf),
                                     "miniOS hmi nic=eth%u git=%s",
                                     static_cast<unsigned>(nic_idx_),
                                     MINIOS_GIT_HASH);
            send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::Ok),
                              reinterpret_cast<const uint8_t*>(payload_buf), kernel::util::kstrlen(payload_buf) + 1u);
            return;
        }
        case Opcode::Status: {
            StatusPayload out{};
            out.master_a_state = static_cast<uint8_t>(ethercat::g_master_a.state());
            out.master_b_state = static_cast<uint8_t>(ethercat::g_master_b.state());
            out.master_a_slaves_le = host_to_le16(static_cast<uint16_t>(ethercat::g_master_a.slave_count()));
            out.master_b_slaves_le = host_to_le16(static_cast<uint16_t>(ethercat::g_master_b.slave_count()));
            out.master_a_cycles_le = host_to_le32(clamp_u64_to_u32(ethercat::g_master_a.stats().cycles.load(std::memory_order_relaxed)));
            out.master_b_cycles_le = host_to_le32(clamp_u64_to_u32(ethercat::g_master_b.stats().cycles.load(std::memory_order_relaxed)));
            out.local_ip_le = host_to_le32(local_ip_.load(std::memory_order_relaxed));
            out.netmask_le = host_to_le32(netmask_.load(std::memory_order_relaxed));
            out.gateway_le = host_to_le32(gateway_.load(std::memory_order_relaxed));
            const char* page = ui_builder::active_page_id();
            kernel::util::k_snprintf(out.active_page, sizeof(out.active_page), "%s", page ? page : "none");
            out.active_page_len = static_cast<uint8_t>(kernel::util::kstrlen(out.active_page));
            send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::Ok),
                              reinterpret_cast<const uint8_t*>(&out), sizeof(out));
            return;
        }
        case Opcode::SymbolGet: {
            if (payload_len < sizeof(SymbolPayload)) {
                send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::BadFrame), nullptr, 0);
                return;
            }
            const auto* req = reinterpret_cast<const SymbolPayload*>(payload);
            char sym_name[sizeof(req->name) + 1]{};
            for (size_t i = 0; i < sizeof(req->name) && req->name[i] != '\0'; ++i) sym_name[i] = req->name[i];
            size_t idx = 0;
            if (!machine::g_registry.find(sym_name, idx)) {
                send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::NotFound), nullptr, 0);
                return;
            }
            const auto* entry = machine::g_registry.entry(idx);
            if (!entry) {
                send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::NotFound), nullptr, 0);
                return;
            }
            SymbolPayload out{};
            fill_symbol_payload(out, *entry);
            send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::Ok),
                              reinterpret_cast<const uint8_t*>(&out), sizeof(out));
            return;
        }
        case Opcode::SymbolSet: {
            if (payload_len < sizeof(SymbolPayload)) {
                send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::BadFrame), nullptr, 0);
                return;
            }
            SymbolPayload out{};
            const StatusCode st = remote_symbol_set(*reinterpret_cast<const SymbolPayload*>(payload), out,
                                                    config_.remote_write_enable);
            send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(st),
                              st == StatusCode::Ok ? reinterpret_cast<const uint8_t*>(&out) : nullptr,
                              st == StatusCode::Ok ? sizeof(out) : 0);
            return;
        }
    }
    send_raw_response(nic, src_mac, hdr->opcode, static_cast<uint8_t>(StatusCode::Unsupported), nullptr, 0);
}

void Service::handle_tsv_upload(uint32_t src_ip, uint16_t src_port,
                                const uint8_t* payload, size_t payload_len) noexcept {
    if (!payload || payload_len < sizeof(TsvUploadHeader)) return;
    const auto* hdr = reinterpret_cast<const TsvUploadHeader*>(payload);
    if (le32_to_host(hdr->magic_le) != TSV_UPLOAD_MAGIC) return;

    const uint16_t session   = le16_to_host(hdr->session_le);
    const uint32_t offset    = le32_to_host(hdr->offset_le);
    const uint16_t chunk_len = le16_to_host(hdr->chunk_len_le);
    const uint32_t total_len = le32_to_host(hdr->total_len_le);

    // Refuse garbage early.
    if (total_len == 0 || total_len > TSV_RX_BUF_BYTES) return;
    if (chunk_len == 0) return;
    if (static_cast<size_t>(sizeof(TsvUploadHeader)) + chunk_len > payload_len) return;
    if (static_cast<size_t>(offset) + chunk_len > total_len) return;

    auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr;

    const uint64_t now = now_us();
    const bool stale = now > g_tsv_rx_last_packet_us + TSV_RX_IDLE_US;
    const bool same_sender = src_ip == g_tsv_rx_src_ip && src_port == g_tsv_rx_src_port;
    // Another sender can't disturb a live session.
    if (g_tsv_rx_session_valid && !stale && !same_sender) return;

    // New session id (or first packet ever) — reset state.
    if (!g_tsv_rx_session_valid || stale || session != g_tsv_rx_session ||
        total_len != g_tsv_rx_total_len) {
        reset_tsv_rx(session, total_len);
        g_tsv_rx_src_ip = src_ip;
        g_tsv_rx_src_port = src_port;
        if (uart) {
            char buf[160];
            kernel::util::k_snprintf(buf, sizeof(buf),
                "[hmi] tsv-upload session=%u total=%u start\n",
                static_cast<unsigned>(session),
                static_cast<unsigned>(total_len));
            uart->puts(buf);
        }
    }

    // Copy the chunk into the reassembly buffer.
    const uint8_t* chunk_data = payload + sizeof(TsvUploadHeader);
    for (uint16_t i = 0; i < chunk_len; ++i) {
        const uint32_t at = offset + i;
        g_tsv_rx_buf[at] = chunk_data[i];
        const uint32_t bit = 1u << (at & 31u);
        if (!(g_tsv_rx_have[at >> 5] & bit)) {
            g_tsv_rx_have[at >> 5] |= bit;
            ++g_tsv_rx_received;
        }
    }
    const uint32_t reached = offset + chunk_len;
    if (reached > g_tsv_rx_max_offset) g_tsv_rx_max_offset = reached;

    g_tsv_rx_last_packet_us = now;

    // Commit only when every byte of [0, total_len) has arrived, whatever
    // order the chunks came in.
    const bool is_last = g_tsv_rx_received == total_len;
    if (is_last && now < g_tsv_last_load_us + TSV_MIN_RELOAD_US) {
        // Each reload re-parses up to 256 KB and repaints the whole UI on
        // this thread; a flood of tiny uploads used to keep core 0 busy.
        g_tsv_rx_session_valid = false;
        return;
    }
    if (is_last) g_tsv_last_load_us = now;
    const char* refuse_why = nullptr;
    if (is_last && g_tsv_rx_max_offset == total_len && !ui_upload_allowed(config_, refuse_why)) {
        if (uart) {
            char buf[160];
            kernel::util::k_snprintf(buf, sizeof(buf), "[hmi] tsv-upload session=%u refused: %s\n",
                                     static_cast<unsigned>(session), refuse_why);
            uart->puts(buf);
        }
        g_tsv_rx_session_valid = false;
        return;
    }
    if (is_last && g_tsv_rx_max_offset == total_len) {
        if (uart) {
            char buf[160];
            kernel::util::k_snprintf(buf, sizeof(buf),
                "[hmi] tsv-upload session=%u complete %u bytes -> load_tsv\n",
                static_cast<unsigned>(session),
                static_cast<unsigned>(total_len));
            uart->puts(buf);
        }
        // Hand off to the UI builder. load_tsv runs reset_state
        // internally and rebuilds the widget tree end-to-end.
        const bool ok = ui_builder::load_tsv(
            reinterpret_cast<const char*>(g_tsv_rx_buf),
            static_cast<size_t>(total_len));
        if (uart) {
            char buf[200];
            if (ok) {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "[hmi] tsv-upload load OK; active=%s pages=%u\n",
                    ui_builder::active_page_id(),
                    static_cast<unsigned>(ui_builder::page_count()));
            } else {
                kernel::util::k_snprintf(buf, sizeof(buf),
                    "[hmi] tsv-upload load FAILED line=%u err=%s\n",
                    static_cast<unsigned>(ui_builder::last_error_line()),
                    ui_builder::last_error());
            }
            uart->puts(buf);
        }
        if (ok) persist_uploaded_tsv(g_tsv_rx_buf, static_cast<size_t>(total_len));
        kernel::ui::render_ui_once();
        // Invalidate the session so the next upload restarts cleanly.
        g_tsv_rx_session_valid = false;
    }
}

void Service::handle_udp(kernel::hal::net::NetworkDriverOps& nic,
                         const uint8_t* eth_src,
                         uint32_t src_ip, uint16_t src_port,
                         uint32_t, uint16_t dst_port,
                         const uint8_t* payload, size_t payload_len) noexcept {
    // Skip ports owned by a registered UdpListener — those are
    // dispatched ahead of the eth-catch-all path inside Netif so we'd
    // double-deliver if we processed them here too.
    if (auto* nif = kernel::net::netif_get(nic_idx_); nif && nif->udp_port_claimed(dst_port)) {
        return;
    }
    if (dst_port == UDP_PORT_DHCP_CLIENT) {
        handle_dhcp(nic, src_ip, payload, payload_len);
        return;
    }
    if (dst_port != udp_port_ || !configured()) return;
    if (!payload || payload_len < sizeof(RawMessageHeader)) return;
    const auto* hdr = reinterpret_cast<const RawMessageHeader*>(payload);
    if (hdr->magic_le != RAW_MAGIC || hdr->version != VERSION) return;
    const size_t inner_len = hdr->payload_len_le;
    if (sizeof(RawMessageHeader) + inner_len > payload_len) return;
    const uint8_t* inner = payload + sizeof(RawMessageHeader);
    rx_requests_.fetch_add(1, std::memory_order_relaxed);
    last_opcode_.store(hdr->opcode, std::memory_order_relaxed);

    auto respond = [&](StatusCode status, const uint8_t* resp_payload, size_t resp_len) {
        send_udp_hmi_response(nic, eth_src, src_ip, src_port, hdr->opcode, static_cast<uint8_t>(status), resp_payload, resp_len);
    };

    switch (static_cast<Opcode>(hdr->opcode)) {
        case Opcode::Discover: {
            char payload_buf[64]{};
            kernel::util::k_snprintf(payload_buf, sizeof(payload_buf),
                                     "miniOS hmi ip nic=eth%u git=%s",
                                     static_cast<unsigned>(nic_idx_),
                                     MINIOS_GIT_HASH);
            respond(StatusCode::Ok, reinterpret_cast<const uint8_t*>(payload_buf), kernel::util::kstrlen(payload_buf) + 1u);
            return;
        }
        case Opcode::Status: {
            StatusPayload out{};
            out.master_a_state = static_cast<uint8_t>(ethercat::g_master_a.state());
            out.master_b_state = static_cast<uint8_t>(ethercat::g_master_b.state());
            out.master_a_slaves_le = host_to_le16(static_cast<uint16_t>(ethercat::g_master_a.slave_count()));
            out.master_b_slaves_le = host_to_le16(static_cast<uint16_t>(ethercat::g_master_b.slave_count()));
            out.master_a_cycles_le = host_to_le32(clamp_u64_to_u32(ethercat::g_master_a.stats().cycles.load(std::memory_order_relaxed)));
            out.master_b_cycles_le = host_to_le32(clamp_u64_to_u32(ethercat::g_master_b.stats().cycles.load(std::memory_order_relaxed)));
            out.local_ip_le = host_to_le32(local_ip_.load(std::memory_order_relaxed));
            out.netmask_le = host_to_le32(netmask_.load(std::memory_order_relaxed));
            out.gateway_le = host_to_le32(gateway_.load(std::memory_order_relaxed));
            const char* page = ui_builder::active_page_id();
            kernel::util::k_snprintf(out.active_page, sizeof(out.active_page), "%s", page ? page : "none");
            out.active_page_len = static_cast<uint8_t>(kernel::util::kstrlen(out.active_page));
            respond(StatusCode::Ok, reinterpret_cast<const uint8_t*>(&out), sizeof(out));
            return;
        }
        case Opcode::SymbolGet: {
            if (inner_len < sizeof(SymbolPayload)) { respond(StatusCode::BadFrame, nullptr, 0); return; }
            const auto* req = reinterpret_cast<const SymbolPayload*>(inner);
            char sym_name[sizeof(req->name) + 1]{};
            for (size_t i = 0; i < sizeof(req->name) && req->name[i] != '\0'; ++i) sym_name[i] = req->name[i];
            size_t idx = 0;
            if (!machine::g_registry.find(sym_name, idx)) { respond(StatusCode::NotFound, nullptr, 0); return; }
            const auto* entry = machine::g_registry.entry(idx);
            if (!entry) { respond(StatusCode::NotFound, nullptr, 0); return; }
            SymbolPayload out{};
            fill_symbol_payload(out, *entry);
            respond(StatusCode::Ok, reinterpret_cast<const uint8_t*>(&out), sizeof(out));
            return;
        }
        case Opcode::SymbolSet: {
            if (inner_len < sizeof(SymbolPayload)) { respond(StatusCode::BadFrame, nullptr, 0); return; }
            SymbolPayload out{};
            const StatusCode st = remote_symbol_set(*reinterpret_cast<const SymbolPayload*>(inner), out,
                                                    config_.remote_write_enable);
            if (st == StatusCode::Ok) respond(st, reinterpret_cast<const uint8_t*>(&out), sizeof(out));
            else respond(st, nullptr, 0);
            return;
        }
    }
    respond(StatusCode::Unsupported, nullptr, 0);
}

void Service::handle_ipv4(kernel::hal::net::NetworkDriverOps& nic,
                          const uint8_t* eth_src,
                          const uint8_t* data, size_t len) noexcept {
    if (!data || len < sizeof(IPv4Header)) return;
    const auto* ip = reinterpret_cast<const IPv4Header*>(data);
    const uint8_t ihl = static_cast<uint8_t>((ip->ver_ihl & 0x0Fu) * 4u);
    if ((ip->ver_ihl >> 4) != 4 || ihl < sizeof(IPv4Header) || len < ihl) return;
    const uint16_t total_len = be16_to_host(ip->total_len_be);
    if (total_len < ihl || total_len > len) return;
    const uint32_t dst_ip = be32_to_host(ip->dst_ip_be);
    const uint32_t src_ip = be32_to_host(ip->src_ip_be);
    const uint32_t our_ip = local_ip_.load(std::memory_order_relaxed);
    if (dst_ip != our_ip && dst_ip != 0xFFFFFFFFu && dst_ip != 0u) return;
    // Fragments: Netif reassembles UDP before its listeners see it. A
    // non-first fragment has no UDP header, and used to be parsed as one.
    if (be16_to_host(ip->flags_frag_be) & 0x3FFFu) return;
    if (ip->proto == IPPROTO_UDP) {
        if (total_len < ihl + sizeof(UdpHeader)) return;
        const auto* udp = reinterpret_cast<const UdpHeader*>(data + ihl);
        const uint16_t udp_len = be16_to_host(udp->length_be);
        if (udp_len < sizeof(UdpHeader) || ihl + udp_len > total_len) return;
        handle_udp(nic, eth_src, src_ip, be16_to_host(udp->src_port_be), dst_ip, be16_to_host(udp->dst_port_be),
                   reinterpret_cast<const uint8_t*>(udp) + sizeof(UdpHeader), udp_len - sizeof(UdpHeader));
        return;
    }
    if (ip->proto == IPPROTO_ICMP) {
        handle_icmp(src_ip, data + ihl, total_len - ihl);
    }
}

void Service::handle_eth_frame(kernel::hal::net::NetworkDriverOps& nic,
                               const uint8_t* data, size_t len) noexcept {
    if (!data || len < sizeof(EthernetHeader)) return;
    const auto* eth = reinterpret_cast<const EthernetHeader*>(data);
    const uint16_t type = be16_to_host(eth->ethertype_be);
    const uint8_t* payload = data + sizeof(EthernetHeader);
    const size_t payload_len = len - sizeof(EthernetHeader);
    switch (type) {
        case ETHERTYPE:
            handle_raw_hmi(nic, eth->src, payload, payload_len);
            return;
        case ETHERTYPE_ARP: {
            if (payload_len < sizeof(ArpPacket) || !configured()) return;
            const auto* arp = reinterpret_cast<const ArpPacket*>(payload);
            const uint16_t oper = be16_to_host(arp->oper_be);
            const uint32_t spa = be32_to_host(arp->spa_be);
            const uint32_t tpa = be32_to_host(arp->tpa_be);
            if (oper == 2 && tpa == local_ip_.load(std::memory_order_relaxed)) {
                ArpEntry* learned = arp_insert(spa, arp->sha, now_us());
                if (learned && (kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr)) {
                    auto* uart = kernel::g_platform->get_uart_ops();
                    char ip_buf[16];
                    char line[128];
                    kernel::util::uint32_to_ipv4_str(spa, std::span<char>(ip_buf, sizeof(ip_buf)));
                    kernel::util::k_snprintf(line, sizeof(line),
                                             "[hmi] arp learned ip=%s mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                                             ip_buf,
                                             static_cast<unsigned>(learned->mac[0]), static_cast<unsigned>(learned->mac[1]),
                                             static_cast<unsigned>(learned->mac[2]), static_cast<unsigned>(learned->mac[3]),
                                             static_cast<unsigned>(learned->mac[4]), static_cast<unsigned>(learned->mac[5]));
                    uart->puts(line);
                }
            }
            if (oper == 1 && tpa == local_ip_.load(std::memory_order_relaxed)) {
                send_arp_reply(nic, eth->src, spa);
            }
            return;
        }
        case ETHERTYPE_IPV4:
            handle_ipv4(nic, eth->src, payload, payload_len);
            return;
        default:
            return;
    }
}

void Service::thread_entry(void* arg) {
    auto* self = arg ? static_cast<Service*>(arg) : &g_service;
    if (!self || !kernel::g_platform) return;
    auto* nic = kernel::g_platform->get_net_ops(static_cast<int>(self->nic_idx_));
    auto* uart = kernel::g_platform->get_uart_ops();
    if (!nic) {
        if (uart) uart->puts("[hmi] no NIC bound\n");
        return;
    }
    if (!nic->get_mac(self->mac_)) {
        self->mac_[0] = 0x02; self->mac_[1] = 0; self->mac_[2] = 0; self->mac_[3] = 0; self->mac_[4] = 0; self->mac_[5] = self->nic_idx_;
    }
    self->udp_port_ = self->config_.udp_port;
    self->local_ip_.store(0, std::memory_order_relaxed); self->publish_local_ip();
    self->netmask_.store(0, std::memory_order_relaxed);
    self->gateway_.store(0, std::memory_order_relaxed);
    self->apply_static_config();
    self->arp_reset_all();
    self->ping_state_.store(PING_STATE_IDLE, std::memory_order_relaxed);
    self->ping_selftest_due_us_ = now_us() + static_cast<uint64_t>(self->config_.ping_selftest_delay_ms) * 1000ULL;
    self->ping_selftest_started_ = false;
    self->last_ping_target_.store(0, std::memory_order_relaxed);
    self->last_ping_rtt_ms_.store(0, std::memory_order_relaxed);
    self->last_ping_result_.store(static_cast<uint8_t>(PingResult::SendFailed), std::memory_order_relaxed);
    if (uart) {
        char buf[128];
        kernel::util::k_snprintf(buf, sizeof(buf),
                                 "[hmi] service online on eth%u raw=0x%04x udp=%u dhcp=%u\n",
                                 static_cast<unsigned>(self->nic_idx_),
                                 static_cast<unsigned>(ETHERTYPE),
                                 static_cast<unsigned>(self->udp_port_),
                                 self->config_.dhcp_enable ? 1u : 0u);
        uart->puts(buf);
        if (self->config_.dhcp_enable) {
            log_ip_line("[hmi] provisional ip=", self->config_.static_ip);
        } else {
            log_ip_line("[hmi] static ip=", self->config_.static_ip);
        }
        if (self->config_.ping_selftest_enable) {
            log_ip_line("[hmi] selftest target=", self->config_.ping_selftest_target);
        }
    }
    auto* netif = kernel::net::netif_bind(static_cast<int>(self->nic_idx_), nic);
    if (!netif) {
        if (uart) uart->puts("[hmi] netif bind FAILED — nic_idx out of range\n");
        return;
    }
    netif->register_listener(self);
    netif->register_udp_listener(self);
    self->publish_local_ip();

    // TCP echo on port 5003 (smoke test for the TCP layer).
    struct TcpEcho : public kernel::net::TcpListener {
        uint16_t local_port() const noexcept override { return 5003; }
        void on_open(kernel::net::TcpConnection&) noexcept override {
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                uart->puts("[tcp] echo open\n");
            }
        }
        void on_data(kernel::net::TcpConnection& conn,
                     const uint8_t* data, size_t len) noexcept override {
            (void)conn.send(data, len);
        }
        void on_close(kernel::net::TcpConnection&) noexcept override {
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                uart->puts("[tcp] echo close\n");
            }
        }
    };
    static TcpEcho tcp_echo;
    kernel::net::tcp_bind(*netif, &tcp_echo);

    // WebSocket live-preview server on port 5001. Replaces the Python
    // bridge in tools/ui_editor/live_preview.py — the editor's
    // "Push to kernel" button connects directly to the kernel. Each
    // text frame is the full TSV; we run ui_builder::load_tsv on it
    // and ack with a short status line.
    struct WsTsvHandler : public kernel::net::WebSocketHandler {
        void on_ws_open(kernel::net::WebSocketConnection&) noexcept override {
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                uart->puts("[ws] live-preview client connected\n");
            }
        }
        void on_ws_text(kernel::net::WebSocketConnection& wsc,
                        const uint8_t* payload, size_t len) noexcept override {
            char log[96];
            kernel::util::k_snprintf(log, sizeof(log),
                "[ws] tsv frame %lu bytes -> load_tsv\n",
                static_cast<unsigned long>(len));
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                uart->puts(log);
            }
            const char* refuse_why = nullptr;
            if (!ui_upload_allowed(g_service.config(), refuse_why)) {
                char ack[128];
                kernel::util::k_snprintf(ack, sizeof(ack), "FAIL bytes=%lu refused: %s\n",
                                         static_cast<unsigned long>(len), refuse_why);
                if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                    uart->puts("[ws] ");
                    uart->puts(ack);
                }
                wsc.send_text(ack, kernel::util::kstrlen(ack));
                return;
            }
            // A rejected TSV leaves the running UI untouched (load_tsv
            // restores its tables), so FAIL only reports why.
            const bool ok = ui_builder::load_tsv(reinterpret_cast<const char*>(payload), len);
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                char line[224];
                if (ok) {
                    kernel::util::k_snprintf(line, sizeof(line), "[ws] load_tsv OK active=%s pages=%u\n",
                        ui_builder::active_page_id(),
                        static_cast<unsigned>(ui_builder::page_count()));
                } else {
                    kernel::util::k_snprintf(line, sizeof(line),
                        "[ws] load_tsv FAIL line=%u err=%s; kept active=%s\n",
                        static_cast<unsigned>(ui_builder::last_error_line()),
                        ui_builder::last_error(), ui_builder::active_page_id());
                }
                uart->puts(line);
            }
            char ack[200];
            if (ok) {
                kernel::util::k_snprintf(ack, sizeof(ack), "OK bytes=%lu\n",
                                         static_cast<unsigned long>(len));
            } else {
                kernel::util::k_snprintf(ack, sizeof(ack), "FAIL bytes=%lu line=%u err=%s\n",
                                         static_cast<unsigned long>(len),
                                         static_cast<unsigned>(ui_builder::last_error_line()),
                                         ui_builder::last_error());
            }
            wsc.send_text(ack, kernel::util::kstrlen(ack));
            if (ok) {
                persist_uploaded_tsv(payload, len);
                kernel::ui::render_ui_once();
            }
        }
        void on_ws_close(kernel::net::WebSocketConnection&) noexcept override {
            if (auto* uart = kernel::g_platform ? kernel::g_platform->get_uart_ops() : nullptr) {
                uart->puts("[ws] live-preview client closed\n");
            }
        }
    };
    static WsTsvHandler ws_handler;
    static kernel::net::WebSocketServer ws_server(
        5001, &ws_handler, g_ws_rx_buf, sizeof(g_ws_rx_buf));
    ws_server.set_origin_policy(&hmi_origin_ok);
    kernel::net::tcp_bind(*netif, &ws_server);

    constexpr size_t POLL_BUDGET = 8;
    bool burst = false;
    for (;;) {
        self->maybe_drive_dhcp(*nic);
        // IRQ-driven hint: device IRQ flips netif->rx_irq_pending; we
        // consume it here and drain harder if set. Otherwise rely on
        // the poll's return — a full budget likely means more work,
        // anything less drained the queue and we can yield.
        const bool irq_pending = netif->consume_rx_pending();
        const size_t rx = netif->poll(POLL_BUDGET);
        burst = irq_pending || (rx >= POLL_BUDGET);
        self->process_ping(*nic);
        if (self->config_.ping_selftest_enable &&
            !self->ping_selftest_started_ &&
            now_us() >= self->ping_selftest_due_us_) {
            self->ping_selftest_started_ = true;
            if (uart) {
                char ip_buf[16];
                char line[160];
                kernel::util::uint32_to_ipv4_str(self->config_.ping_selftest_target,
                                                 std::span<char>(ip_buf, sizeof(ip_buf)));
                const bool queued = self->begin_ping(self->config_.ping_selftest_target,
                                                     self->config_.ping_selftest_timeout_ms);
                kernel::util::k_snprintf(line, sizeof(line),
                                         "[hmi] selftest ping %s queued=%u timeout=%lums\n",
                                         ip_buf,
                                         queued ? 1u : 0u,
                                         static_cast<unsigned long>(self->config_.ping_selftest_timeout_ms));
                uart->puts(line);
            }
        }
        if (burst) {
            // Drain pending RX before letting another task on this core run.
            continue;
        }
        if (kernel::g_scheduler_ptr) kernel::g_scheduler_ptr->yield(kernel::g_platform->get_core_id());
        else kernel::util::cpu_relax();
    }
}

} // namespace hmi

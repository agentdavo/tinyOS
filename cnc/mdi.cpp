// SPDX-License-Identifier: MIT OR Apache-2.0
//
// MDI line queue. submit() enqueues a G-code line into a FIFO; tick() pumps
// the head into a channel of the interpreter by writing a throwaway program
// named "__mdi__" (line + "\nM30\n") and calling Runtime::start(). This reuses
// the full G-code parser / motion pipeline without duplicating tick_channel.

#include "mdi.hpp"
#include "programs.hpp"
#include "interpreter.hpp"
#include "../machine/machine_topology.hpp"
#include "../machine/toolchanger.hpp"
#include "../motion/motion.hpp"

namespace cnc::mdi {

Service g_service;

namespace {

void copy_clamped(char* dst, size_t dst_size, const char* src) {
    if (!dst || dst_size == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = 0;
    while (src[n] != '\0' && n + 1 < dst_size) {
        dst[n] = src[n];
        ++n;
    }
    dst[n] = '\0';
}

bool is_blank(const char* s) {
    if (!s) return true;
    while (*s) {
        if (*s != ' ' && *s != '\t' && *s != '\r' && *s != '\n') return false;
        ++s;
    }
    return true;
}

void build_program_text(const char* line, char* out, size_t out_size) {
    // Append a program-end M30 so the interpreter transitions ch1 to
    // Complete after executing the line.
    size_t i = 0;
    while (line[i] != '\0' && i + 8 < out_size) {
        out[i] = line[i];
        ++i;
    }
    const char suffix[] = "\nM30\n";
    for (size_t j = 0; suffix[j] != '\0' && i + 1 < out_size; ++j, ++i) {
        out[i] = suffix[j];
    }
    out[i] = '\0';
}

bool channel_idle_for_mdi() {
    const auto snap = cnc::interp::g_runtime.snapshot(Service::channel());
    return snap.state == cnc::interp::State::Idle ||
           snap.state == cnc::interp::State::Ready ||
           snap.state == cnc::interp::State::Complete ||
           snap.state == cnc::interp::State::Fault;
}

}  // namespace

size_t Service::channel() noexcept {
    const auto& topo = machine::topology::g_service;
    bool named[2] = {false, false};
    for (size_t i = 0; i < topo.binding_count(); ++i) {
        const auto* b = topo.binding(i);
        if (!b || !b->used || b->role != machine::topology::Role::Servo || b->channel > 1) continue;
        const char c = b->axis_name[1] == '\0' ? b->axis_name[0] : '\0';
        if (c == 'X' || c == 'Y' || c == 'Z') named[b->channel] = true;
    }
    return named[0] && !named[1] ? 0 : 1;
}

void Service::set_input(const char* text) {
    kernel::core::ScopedLock lock(lock_);
    copy_clamped(input_, sizeof(input_), text);
}

const char* Service::input() const {
    kernel::core::ScopedLock lock(lock_);
    return input_;
}

bool Service::submit(const char* line) {
    kernel::core::ScopedLock lock(lock_);
    if (is_blank(line)) {
        copy_clamped(message_, sizeof(message_), "empty line");
        status_ = Status::Error;
        return false;
    }
    if (motion::g_motion.estop_latched()) {
        copy_clamped(message_, sizeof(message_), "E-STOP - press RESET");
        status_ = Status::Error;
        return false;
    }
    if (!motion::Kernel::cycle_permitted()) {
        copy_clamped(message_, sizeof(message_), motion::Kernel::cycle_refusal());
        status_ = Status::Error;
        return false;
    }
    if (machine::toolchanger::g_service.in_the_way() && !running_) {
        copy_clamped(message_, sizeof(message_), machine::toolchanger::g_service.busy() ? "a tool change is not finished" : "the tool arm is not parked");
        status_ = Status::Error;
        return false;
    }
    if (!running_ && !channel_idle_for_mdi()) {
        copy_clamped(message_, sizeof(message_), "a program is running");
        status_ = Status::Error;
        return false;
    }
    if (const auto snap = cnc::interp::g_runtime.snapshot(channel());
        !running_ && snap.state == cnc::interp::State::Ready && snap.line != 0) {
        copy_clamped(message_, sizeof(message_), "a program restart is waiting");
        status_ = Status::Error;
        return false;
    }
    if (pending_count_ >= PENDING_SIZE) {
        copy_clamped(message_, sizeof(message_), "mdi queue full");
        status_ = Status::Error;
        return false;
    }
    // A page may hand over two blocks at once, G43 and what needs it: shown as one.
    copy_clamped(last_, sizeof(last_), line);
    for (char& c : last_) if (c == '\n') c = ';';
    ring_[ring_head_].tick = ++tick_;
    copy_clamped(ring_[ring_head_].text, sizeof(ring_[ring_head_].text), last_);
    ring_head_ = (ring_head_ + 1u) % HISTORY_SIZE;
    if (ring_size_ < HISTORY_SIZE) ++ring_size_;

    copy_clamped(pending_[pending_tail_], MAX_LINE, line);
    pending_tail_ = (pending_tail_ + 1u) % PENDING_SIZE;
    ++pending_count_;
    status_ = running_ ? Status::Running : Status::Queued;
    copy_clamped(message_, sizeof(message_), "queued");
    input_[0] = '\0';
    return true;
}

bool Service::clear() {
    kernel::core::ScopedLock lock(lock_);
    input_[0] = '\0';
    return true;
}

bool Service::abort() {
    kernel::core::ScopedLock lock(lock_);
    const bool had_work = running_ || pending_count_ > 0;
    pending_head_ = 0;
    pending_tail_ = 0;
    pending_count_ = 0;
    if (running_ || channel() == 1) (void)cnc::interp::g_runtime.stop(channel());
    running_ = false;
    status_ = Status::Idle;
    copy_clamped(message_, sizeof(message_), had_work ? "aborted" : "ready");
    return true;
}

Snapshot Service::snapshot() {
    kernel::core::ScopedLock lock(lock_);
    Snapshot snap{};
    copy_clamped(snap.input, sizeof(snap.input), input_);
    copy_clamped(snap.last, sizeof(snap.last), last_);
    copy_clamped(snap.message, sizeof(snap.message), message_);
    snap.status = status_;
    snap.depth = pending_count_;
    snap.history_count = ring_size_;
    for (uint32_t i = 0; i < ring_size_; ++i) {
        const uint32_t idx = (ring_head_ + HISTORY_SIZE - 1u - i) % HISTORY_SIZE;
        snap.history[i] = ring_[idx];
    }
    return snap;
}

bool Service::start_next_locked() {
    if (pending_count_ == 0) return false;

    char program_text[MAX_LINE + 8];
    build_program_text(pending_[pending_head_], program_text, sizeof(program_text));

    if (!cnc::programs::g_store.write_program(kProgramName, program_text)) {
        copy_clamped(message_, sizeof(message_), "program slot full");
        status_ = Status::Error;
        pending_head_ = (pending_head_ + 1u) % PENDING_SIZE;
        --pending_count_;
        return false;
    }

    size_t idx = 0;
    if (!cnc::programs::g_store.find_by_name(kProgramName, idx)) {
        copy_clamped(message_, sizeof(message_), "mdi program not found");
        status_ = Status::Error;
        pending_head_ = (pending_head_ + 1u) % PENDING_SIZE;
        --pending_count_;
        return false;
    }
    if (before_ == SIZE_MAX && channel() == 0) before_ = cnc::programs::g_store.selected(0);
    if (!cnc::programs::g_store.select(channel(), idx) ||
        !cnc::programs::g_store.open_selected(channel())) {
        copy_clamped(message_, sizeof(message_), "mdi select failed");
        status_ = Status::Error;
        pending_head_ = (pending_head_ + 1u) % PENDING_SIZE;
        --pending_count_;
        return false;
    }
    if (!cnc::interp::g_runtime.start(channel())) {
        copy_clamped(message_, sizeof(message_), "mdi start refused");
        status_ = Status::Error;
        pending_head_ = (pending_head_ + 1u) % PENDING_SIZE;
        --pending_count_;
        return false;
    }
    copy_clamped(message_, sizeof(message_), "executing");
    status_ = Status::Running;
    running_ = true;
    pending_head_ = (pending_head_ + 1u) % PENDING_SIZE;
    --pending_count_;
    return true;
}

// CYCLE START is for the program the operator had selected, not the last line.
void Service::give_back_locked() {
    if (before_ == SIZE_MAX || running_ || pending_count_ != 0 || !channel_idle_for_mdi()) return;
    auto& store = cnc::programs::g_store;
    if (store.select(channel(), before_)) (void)store.open_selected(channel());
    before_ = SIZE_MAX;
}

void Service::tick() {
    kernel::core::ScopedLock lock(lock_);

    // The interpreter halts itself; drop what was queued behind the line.
    if (motion::g_motion.estop_latched()) {
        if (running_ || pending_count_ > 0) {
            pending_head_ = 0;
            pending_tail_ = 0;
            pending_count_ = 0;
            running_ = false;
            status_ = Status::Error;
            copy_clamped(message_, sizeof(message_), "E-STOP - press RESET");
        }
        give_back_locked();
        return;
    }

    if (running_) {
        if (channel_idle_for_mdi()) {
            const auto snap = cnc::interp::g_runtime.snapshot(Service::channel());
            if (snap.state == cnc::interp::State::Fault) {
                copy_clamped(message_, sizeof(message_), snap.fault_reason && snap.fault_reason[0] ? snap.fault_reason : "fault");
                status_ = Status::Error;
            } else {
                copy_clamped(message_, sizeof(message_), pending_count_ > 0 ? "next" : "done");
                status_ = pending_count_ > 0 ? Status::Queued : Status::Idle;
            }
            running_ = false;
        } else {
            return;
        }
    }

    if (!running_ && pending_count_ > 0 && channel_idle_for_mdi()) {
        start_next_locked();
    }
    give_back_locked();
}

}  // namespace cnc::mdi

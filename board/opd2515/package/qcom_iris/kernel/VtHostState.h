// SPDX-License-Identifier: BSD-2-Clause-Patent
// Copyright (c) 2026, UniXNU contributors. All rights reserved.
//
// Host VideoToolbox paravirtualized session state machines shared between VtHost.cpp (kernel)
// and tests/video_host_test.cpp (host ASan/UBSan unit tests). Header-only, no IOKit dependency.
#pragma once

#include <stdint.h>
#include <string.h>

namespace vthost {

constexpr unsigned MaxInputs = 4096;
constexpr unsigned MaxSyncReplies = 8;
constexpr unsigned MaxFinishRequests = 16;
constexpr unsigned MaxInvalidateRequests = 8;
constexpr unsigned MaxSentDemts = 128;
constexpr unsigned AsyncInFlight = 3;

enum InputState : uint8_t {
    InputWaiting = 0,   // queued, waiting either for credit (held=true) or dfrm FlagReply send (!held)
    InputReady = 1,     // dfrm FlagReply sent, ready for feedInput()
    InputCanceled = 2,  // dfrm FlagReply send failed; feedInput() discards without VPU submission
};

struct InputSlot {
    int64_t frame = 0;
    uint8_t *bytes = nullptr;
    uint32_t size = 0;
    uint32_t capacity = 0;
    int64_t ptsUs = -1;
    uint8_t tid = 0;
    uint8_t state = InputWaiting;
    bool held = false;
    bool countsPending = false;
    uint64_t request = 0;
    uint32_t sessionGen = 0;
};

struct SyncReply {
    int64_t frame = 0;
    uint64_t request = 0;
    uint64_t demt = 0;
};

struct SentDemt {
    uint64_t request = 0;
    uint64_t at = 0;
};

struct OutstandingEntry {
    int64_t frame = 0;
    bool isAsync = false;
};

// Prunes expired async Demt entries and returns active un-ACKed Demt + async outstanding count.
// Must be called with the session lock held.
inline unsigned countAsyncOut(unsigned asyncOutstandingCount, SentDemt *sentDemts, unsigned &sentDemtCount,
                              uint64_t now, uint64_t maxAgeTicks) {
    unsigned n = asyncOutstandingCount;
    for (unsigned i = 0; i < sentDemtCount;) {
        if (now - sentDemts[i].at >= maxAgeTicks) sentDemts[i] = sentDemts[--sentDemtCount];
        else { ++n; ++i; }
    }
    return n;
}

inline void recordSentDemt(SentDemt *sentDemts, unsigned &sentDemtCount, uint64_t request, uint64_t now, uint64_t maxAgeTicks) {
    if (sentDemtCount >= MaxSentDemts) {
        for (unsigned i = 0; i < sentDemtCount;) {
            if (now - sentDemts[i].at >= maxAgeTicks) sentDemts[i] = sentDemts[--sentDemtCount];
            else ++i;
        }
    }
    if (sentDemtCount < MaxSentDemts) sentDemts[sentDemtCount++] = {request, now};
}

// FIFO admission queue for decoder inputs enforcing strict ordering between async held frames
// and ready frames without bounded-array head-of-line deadlocks. All methods assume session lock held.
template <unsigned Cap = MaxInputs>
struct DecodeFifo {
    InputSlot slots[Cap] = {};
    unsigned head = 0;
    unsigned tail = 0;
    uint32_t pendingFrames = 0;
    uint32_t asyncReplyingCount = 0;
    uint32_t heldCount = 0;
    OutstandingEntry outstanding[Cap] = {};
    unsigned outstandingCount = 0;
    uint32_t asyncOutstandingCount = 0;

    bool empty() const { return head == tail; }
    unsigned queuedCount() const { return head - tail; }
    bool hasHeld() const { return heldCount > 0; }

    bool canEnqueue(unsigned headroomNeeded = 0) const {
        return queuedCount() < Cap && outstandingCount + asyncReplyingCount + heldCount + headroomNeeded < Cap;
    }

    const InputSlot *peekTail() const {
        return empty() ? nullptr : &slots[tail % Cap];
    }

    InputSlot popTail() {
        InputSlot out = slots[tail % Cap];
        slots[tail % Cap] = InputSlot{};
        ++tail;
        if (out.held && heldCount) --heldCount;
        if (out.state == InputWaiting && !out.held && asyncReplyingCount) --asyncReplyingCount;
        return out;
    }

    bool popForDiscard(InputSlot &out) {
        if (empty()) return false;
        out = popTail();
        if (out.countsPending && out.state == InputReady && pendingFrames) --pendingFrames;
        return true;
    }

    // Admits an asynchronous input strictly in FIFO order, reserving a credit if admitted now
    // or marking it `held` when a held item is ahead or credit is exhausted. Returns true if held.
    bool pushAsync(const InputSlot &in, bool decodeOrder, unsigned asyncOutNow) {
        const bool hold = decodeOrder && (hasHeld() || (asyncOutNow + asyncReplyingCount >= AsyncInFlight));
        InputSlot s = in;
        s.state = InputWaiting;
        s.held = hold;
        s.countsPending = false;
        if (hold) ++heldCount;
        else ++asyncReplyingCount;
        slots[head++ % Cap] = s;
        return hold;
    }

    bool pushImmediate(const InputSlot &in, bool countsPending, bool isAsync = false) {
        if (queuedCount() >= Cap) return false;
        InputSlot s = in;
        s.state = InputReady;
        s.held = false;
        s.countsPending = countsPending;
        if (countsPending) {
            if (outstandingCount >= Cap) return false;
            ++pendingFrames;
            outstanding[outstandingCount++] = {s.frame, isAsync};
            if (isAsync) ++asyncOutstandingCount;
        }
        slots[head++ % Cap] = s;
        return true;
    }

    // Reserves credit for the oldest held slot in FIFO order. Returns true and outputs request/frame.
    bool reserveNextHeld(unsigned asyncOutNow, bool releaseAll, uint64_t &outRequest, int64_t &outFrame) {
        if (!hasHeld()) return false;
        if (!releaseAll && (asyncOutNow + asyncReplyingCount >= AsyncInFlight)) return false;
        for (unsigned i = tail; i != head; ++i) {
            InputSlot &s = slots[i % Cap];
            if (s.held) {
                s.held = false;
                if (heldCount) --heldCount;
                ++asyncReplyingCount;
                outRequest = s.request;
                outFrame = s.frame;
                return true;
            }
        }
        return false;
    }

    // Activates (ok=true -> InputReady) or cancels (ok=false -> InputCanceled) an admitted slot
    // identified by its unique guest request ID. Releases its admission reservation.
    // Returns true if the slot was found in the FIFO.
    bool activateByRequest(uint64_t request, bool ok, bool &outIncrementStatIn) {
        outIncrementStatIn = false;
        if (asyncReplyingCount) --asyncReplyingCount;
        for (unsigned i = tail; i != head; ++i) {
            InputSlot &s = slots[i % Cap];
            if (s.request == request && s.state == InputWaiting && !s.held) {
                if (ok) {
                    s.state = InputReady;
                    s.countsPending = true;
                    ++pendingFrames;
                    outIncrementStatIn = true;
                    if (outstandingCount < Cap) {
                        outstanding[outstandingCount++] = {s.frame, true};
                        ++asyncOutstandingCount;
                    }
                } else {
                    s.state = InputCanceled;
                }
                return true;
            }
        }
        if (ok) outIncrementStatIn = true;
        return false;
    }

    void eraseOutstandingAt(unsigned i) {
        if (i >= outstandingCount) return;
        if (outstanding[i].isAsync && asyncOutstandingCount) --asyncOutstandingCount;
        outstanding[i] = outstanding[--outstandingCount];
    }

    bool popOutstanding(int64_t &outFrame) {
        if (!outstandingCount) return false;
        const OutstandingEntry &back = outstanding[--outstandingCount];
        if (back.isAsync && asyncOutstandingCount) --asyncOutstandingCount;
        outFrame = back.frame;
        return true;
    }

    bool eraseOutstanding(int64_t frame) {
        for (unsigned i = 0; i < outstandingCount; ++i) {
            if (outstanding[i].frame == frame) {
                eraseOutstandingAt(i);
                return true;
            }
        }
        return false;
    }

    bool hasOutstanding(int64_t frame) const {
        for (unsigned i = 0; i < outstandingCount; ++i) {
            if (outstanding[i].frame == frame) return true;
        }
        return false;
    }

    void clearOutstanding() {
        outstandingCount = 0;
        asyncOutstandingCount = 0;
    }

    bool hasFrameInQueue(int64_t frame) const {
        for (unsigned i = tail; i != head; ++i) {
            if (slots[i % Cap].frame == frame) return true;
        }
        return false;
    }

    void recountPendingAfterDrain() {
        uint32_t active = 0;
        for (unsigned i = tail; i != head; ++i) {
            if (slots[i % Cap].countsPending && slots[i % Cap].state == InputReady) ++active;
        }
        pendingFrames = active;
    }
};

// Bounded queue for pending dfin / ecfr / dinv guest requests so a newer request never
// silently finishes an earlier request ahead of its work boundary.
template <unsigned Cap>
struct RequestQueue {
    uint64_t items[Cap] = {};
    unsigned count = 0;

    bool empty() const { return count == 0; }

    bool push(uint64_t request) {
        if (count >= Cap) return false;
        items[count++] = request;
        return true;
    }

    bool pop(uint64_t &request) {
        if (!count) return false;
        request = items[0];
        for (unsigned i = 1; i < count; ++i) items[i - 1] = items[i];
        --count;
        return true;
    }

    void clear() { count = 0; }
};

// Lifecycle state shared across VtHost session entry points (protected by Session::lock).
enum class SessionPhase : uint8_t {
    Running = 0,       // Active device session, admitting frames
    Closing = 1,       // Evicting/idling down device before IdleClosed
    IdleClosed = 2,    // Device closed, resync/replay ready on next sync sample
    Invalidating = 3,  // Terminal dinv phase: reject new frames, drain ACKs, close, reply
    Invalidated = 4,   // Invalidation completed; refuse late dfrm/resume until fresh dsta
};

inline bool isInvalidatedPhase(SessionPhase ph) {
    return ph == SessionPhase::Invalidating || ph == SessionPhase::Invalidated;
}

// Explicit finish/drain state evaluation shared across decoder and encoder finish handlers (P0-5 / #T4).
// Keeps waiting while hardware drain is still active (even after the last frame buffer arrives,
// ahead of EventEos/BufFlagLast) until the deadline expires.
enum class FinishPollResult : uint8_t {
    Wait = 0,
    ExtendDeadline = 1,
    CompleteClean = 2,
    TimedOut = 3,
};

inline FinishPollResult pollFinishDrain(bool hasPendingOrQueued, uint32_t remainingCount, uint32_t pendingAtDeadline,
                                        bool draining, bool beforeDeadline) {
    const bool waiting = hasPendingOrQueued || draining;
    if (!waiting) return FinishPollResult::CompleteClean;
    if (remainingCount < pendingAtDeadline) return FinishPollResult::ExtendDeadline;
    if (beforeDeadline) return FinishPollResult::Wait;
    return FinishPollResult::TimedOut;
}

// Explicit drain action chosen on dfin/idle timeout (P0-5): never issue DecCmdStart blindly
// unless firmware actually delivered LAST/EOS (SubDrainLast). Timed-out drains must recover
// cleanly via close/resync rather than poisoning QcomIrisError.
enum class DrainTimeoutAction : uint8_t {
    None = 0,
    CleanComplete = 1,
    EvictAndRecover = 2,
};

inline DrainTimeoutAction decideDrainTimeoutAction(bool wasDraining) {
    return wasDraining ? DrainTimeoutAction::EvictAndRecover : DrainTimeoutAction::CleanComplete;
}

}  // namespace vthost

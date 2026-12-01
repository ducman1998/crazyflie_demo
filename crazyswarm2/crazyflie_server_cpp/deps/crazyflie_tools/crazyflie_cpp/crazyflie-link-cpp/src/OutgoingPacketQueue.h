#pragma once

#include <algorithm>
#include <vector>

#include "crazyflieLinkCpp/Packet.hpp"

namespace bitcraze {
namespace crazyflieLinkCpp {

// Protected by ConnectionImpl::queue_send_mutex_. Packets taken out for a
// SafeLink transmission/retry are deliberately outside this queue.
class OutgoingPacketQueue
{
public:
    bool empty() const { return packets_.empty(); }
    size_t size() const { return packets_.size(); }
    const Packet& top() const { return packets_.front().packet; }

    void pop()
    {
        std::pop_heap(packets_.begin(), packets_.end(), Compare{});
        packets_.pop_back();
    }

    void push(Packet packet) { insert(packet, false); }

    // A stream is identified by CRTP port, channel, and its first payload byte
    // (command type). Only packets explicitly sent as latest are replaceable.
    void pushLatest(Packet packet)
    {
        packet.seq_ = next_sequence_++;
        for (auto& entry : packets_) {
            if (entry.latest && sameStream(entry.packet, packet)) {
                entry.packet = packet;
                std::make_heap(packets_.begin(), packets_.end(), Compare{});
                return;
            }
        }
        packets_.push_back({packet, true});
        std::push_heap(packets_.begin(), packets_.end(), Compare{});
    }

    void discardLatest()
    {
        packets_.erase(std::remove_if(packets_.begin(), packets_.end(),
            [](const Entry& entry) { return entry.latest; }), packets_.end());
        std::make_heap(packets_.begin(), packets_.end(), Compare{});
    }

private:
    struct Entry
    {
        Packet packet;
        bool latest;
    };

    struct Compare
    {
        bool operator()(const Entry& left, const Entry& right) const
        {
            return left.packet > right.packet;
        }
    };

    static bool sameStream(const Packet& left, const Packet& right)
    {
        return left.port() == right.port() && left.channel() == right.channel()
            && left.payloadSize() > 0 && right.payloadSize() > 0
            && left.payloadAt<uint8_t>(0) == right.payloadAt<uint8_t>(0);
    }

    void insert(Packet packet, bool latest)
    {
        // Queue depth decreases as packets leave; it is not an enqueue sequence.
        packet.seq_ = next_sequence_++;
        packets_.push_back({packet, latest});
        std::push_heap(packets_.begin(), packets_.end(), Compare{});
    }

    std::vector<Entry> packets_;
    size_t next_sequence_ = 0;
};

} // namespace crazyflieLinkCpp
} // namespace bitcraze

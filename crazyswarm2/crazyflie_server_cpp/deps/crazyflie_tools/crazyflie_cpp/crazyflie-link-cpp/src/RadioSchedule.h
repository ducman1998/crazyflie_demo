#pragma once

#include <cstddef>
#include <vector>

namespace bitcraze {
namespace crazyflieLinkCpp {

// One pass serves at most two broadcast packets, then at most eight individual
// connections (one packet/poll each). Cursors rotate even under continuous load.
// These are packet-count bounds, not wall-clock bounds on USB/retry latency.
class RadioSchedule
{
public:
    struct Connection
    {
        bool broadcast;
        size_t pending;
        bool auto_ping;
    };

    std::vector<size_t> next(const std::vector<Connection>& connections)
    {
        std::vector<size_t> result;
        if (connections.empty()) {
            return result;
        }
        std::vector<size_t> remaining;
        for (const auto& connection : connections) {
            remaining.push_back(connection.pending);
        }
        // A broadcaster may send twice in one batch, avoiding an unnecessary
        // switch to individual mode halfway through a packed mocap frame.
        for (size_t slot = 0; slot < 2; ++slot) {
            bool found = false;
            for (size_t offset = 0; offset < connections.size(); ++offset) {
                const size_t index = (broadcast_cursor_ + offset) % connections.size();
                if (connections[index].broadcast && remaining[index] > 0) {
                    result.push_back(index);
                    --remaining[index];
                    broadcast_cursor_ = (index + 1) % connections.size();
                    found = true;
                    break;
                }
            }
            if (!found) {
                break;
            }
        }
        const size_t start = unicast_cursor_ % connections.size();
        size_t served = 0;
        for (size_t offset = 0; offset < connections.size() && served < 8; ++offset) {
            const size_t index = (start + offset) % connections.size();
            const auto& connection = connections[index];
            if (!connection.broadcast && (connection.pending > 0 || connection.auto_ping)) {
                result.push_back(index);
                ++served;
                unicast_cursor_ = (index + 1) % connections.size();
            }
        }
        return result;
    }

private:
    size_t broadcast_cursor_ = 0;
    size_t unicast_cursor_ = 0;
};

} // namespace crazyflieLinkCpp
} // namespace bitcraze

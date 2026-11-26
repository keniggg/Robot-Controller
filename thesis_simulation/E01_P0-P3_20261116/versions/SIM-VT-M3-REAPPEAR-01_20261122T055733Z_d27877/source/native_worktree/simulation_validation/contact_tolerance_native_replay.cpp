// Synthetic, source-bound typed-message component only; no ROS initialization,
// endpoint, ARM transaction, controller, device, or physics step is constructed.
#include "alicia_d_driver/physical_reference_transport.hpp"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    char* end = nullptr;
    const double configured_stop = std::strtod(argv[1], &end);
    if (end == argv[1] || *end != '\0') return 2;
    constexpr size_t limit = 4 * 1024 * 1024;
    std::vector<uint8_t> raw;
    char byte;
    while (std::cin.get(byte)) {
        if (raw.size() == limit) {
            std::cerr << "bounded synthetic input exceeded\n";
            return 2;
        }
        raw.push_back(static_cast<uint8_t>(byte));
    }
    try {
        if (raw.empty()) throw std::runtime_error("empty fixture");
        ros::serialization::IStream stream(raw.data(), raw.size());
        alicia_d_driver::SetPhysicalReference::Request request;
        ros::serialization::deserialize(stream, request);
        if (stream.getLength() != 0) throw std::runtime_error("trailing fixture bytes");
        // Real endpoints separately establish descriptor equality before this
        // binder. The explicit synthetic fixture supplies that already-bound
        // bias; this bridge makes no descriptor/lease/ARM acceptance claim.
        alicia_d_driver::ReferenceVector bias{};
        std::copy(request.bias_rad.begin(), request.bias_rad.end(), bias.begin());
        alicia_d_driver::ReferenceGoal goal;
        const auto result = alicia_d_driver::bind_physical_reference_goal(
            request, bias, configured_stop, goal);
        std::cout << "{\"accepted\":" << (result.ok ? "true" : "false")
                  << ",\"code\":\"" << result.code
                  << "\",\"scope\":\"synthetic_original_native_binding_component\""
                  << ",\"historical_raw_replay\":false,\"arm_called\":false,\"physical_steps\":0}\n";
        return 0;
    } catch (const std::exception&) {
        // Never echo request bytes, tokens, or arbitrary exception text.
        std::cerr << "malformed synthetic typed request\n";
        return 2;
    }
}

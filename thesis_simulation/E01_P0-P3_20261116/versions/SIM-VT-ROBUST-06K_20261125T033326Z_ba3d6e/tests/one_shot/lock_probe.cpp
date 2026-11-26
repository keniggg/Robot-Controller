// Software-only unit test of the archived one-edge lock. No plant, ABI, or motion callback.
#include "../../one_shot_rebinding/archived_sources/release_candidate/native/edge_lock.hpp"
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string scenario(argv[1]);
    OneEdgeLock lock;
    unsigned int notifications = 0;
    unsigned int rejections = 0;
    auto notify = [&] { ++notifications; };
    try {
        if (scenario == "zero") lock.invoke(0, notify);
        else if (scenario == "invalid") lock.invoke(2, notify);
        else if (scenario == "stopped") { lock.stop(); lock.invoke(1, notify); }
        else if (scenario == "twice") { lock.invoke(1, notify); lock.invoke(1, notify); }
        else if (scenario == "callback_failure") {
            try { lock.invoke(1, [] { throw std::runtime_error("fixture"); }); }
            catch (const std::runtime_error&) { ++rejections; }
            lock.invoke(1, notify);
        } else return 2;
    } catch (const std::logic_error&) { ++rejections; }
    std::cout << lock.entries() << ' ' << lock.returns() << ' ' << lock.latched()
              << ' ' << notifications << ' ' << rejections << '\n';
}

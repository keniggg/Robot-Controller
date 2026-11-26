#include "alicia_d_driver/single_hold_trial.hpp"
#include <cassert>
#include <iostream>

using Trial = alicia_d_driver::SingleHoldTrial;
constexpr uint64_t ms = 1000000ULL;
constexpr uint64_t start = 10000000000ULL;
constexpr uint64_t epoch = 123;

const Trial::Frame frame(34, 8);
const Trial::Words measured{2044, 2275, 2035, 2046, 2036, 2045, 990};

Trial begin()
{
    Trial trial;
    assert(trial.reserve(frame, measured, epoch, start - 100 * ms));
    assert(!trial.skip_duplicate(frame, measured, epoch, start - 20 * ms, start, start));
    assert(trial.state() == Trial::State::Armed);
    trial.note_write(start, start);
    return trial;
}

int main()
{
    {
        auto trial = begin();
        for (int i = 1; i <= 9; ++i) {
            const auto stamp = start + i * 100 * ms;
            assert(trial.skip_duplicate(frame, measured, epoch, stamp, stamp, stamp));
            assert(trial.skip_duplicate(frame, measured, epoch, stamp, stamp + ms, stamp + ms));
        }
        assert(!trial.skip_duplicate(frame, measured, epoch, start + 900 * ms, start + 1000 * ms, start + 1000 * ms));
        assert(trial.state() == Trial::State::Passed && trial.samples() == 9 && trial.write_stamp() == start);
        assert(!trial.reserve(frame, measured, epoch, start + 2000 * ms));
    }
    {
        auto trial = begin();
        auto changed = frame;
        changed[25] += 1;
        assert(!trial.skip_duplicate(changed, measured, epoch, start + ms, start + ms, start + ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    {
        auto trial = begin();
        assert(!trial.skip_duplicate(frame, measured, epoch + 1, start + ms, start + ms, start + ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    {
        auto trial = begin();
        auto left = measured, right = measured;
        --left[4];
        ++right[4];
        assert(trial.skip_duplicate(frame, left, epoch, start + ms, start + ms, start + ms));
        assert(!trial.skip_duplicate(frame, right, epoch, start + 2 * ms, start + 2 * ms, start + 2 * ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    {
        auto trial = begin();
        assert(!trial.skip_duplicate(frame, measured, epoch, start, start + 260 * ms, start + 260 * ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    {
        auto trial = begin();
        assert(trial.skip_duplicate(frame, measured, epoch, start + 100 * ms, start + 100 * ms, start + 100 * ms));
        assert(!trial.skip_duplicate(frame, measured, epoch, start + 400 * ms, start + 400 * ms, start + 400 * ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    {
        auto trial = begin();
        for (int i = 1; i <= 49; ++i) {
            const auto stamp = start + i * 20 * ms;
            const auto feedback = start + (i / 10) * 200 * ms;
            assert(trial.skip_duplicate(frame, measured, epoch, feedback, stamp, stamp));
        }
        assert(!trial.skip_duplicate(frame, measured, epoch, start + 800 * ms, start + 1000 * ms, start + 1000 * ms));
        assert(trial.state() == Trial::State::Aborted && trial.samples() == 4);
    }
    {
        Trial trial;
        assert(trial.reserve(frame, measured, epoch, start));
        assert(!trial.skip_duplicate(frame, measured, epoch, start + 260 * ms, start + 260 * ms, start + 260 * ms));
        trial.note_write(start + 260 * ms, start + 260 * ms);
        assert(trial.state() == Trial::State::Aborted && trial.write_stamp() == 0);
    }
    {
        auto trial = begin();
        trial.abort("manual input", start + 10 * ms);
        assert(!trial.skip_duplicate(frame, measured, epoch, start + 20 * ms, start + 20 * ms, start + 20 * ms));
        assert(trial.state() == Trial::State::Aborted);
    }
    std::cout << "9 isolated cases passed; no device opened" << std::endl;
}

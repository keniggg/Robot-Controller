#include <iostream>
#include <string>
#include <vector>
#include "alicia_d_driver/actuation_confirmation.hpp"

int main() {
    unsigned passed=0, failed=0;
    for (unsigned axis=0; axis<6; ++axis) for (int sign : {-1,1})
    for (bool active : {false,true}) for (bool overdue : {false,true}) {
        ActuationConfirmationConfig config;
        config.command_probe_min_delta_rad=.01;
        ActuationConfirmation c(config);
        const std::vector<double> zero(6,0.);
        std::string rejection;
        c.reset_for_positive_enable(10.);
        c.note_feedback(zero,10.01);
        bool good=c.admit_command(zero,10.02,&rejection);
        c.note_committed_reference(zero,10.03);
        auto target=zero;
        target[axis]=sign*.001;
        if (active) target[(axis+1)%6]=.012;
        good=good && c.admit_command(target,10.1,&rejection);
        c.note_streamed_target(target,10.1);
        auto measured=zero;
        measured[axis]=-sign*.0031; // Opposite motion BEFORE the reverse SDK write.
        c.note_feedback(measured,10.2);
        good=good && !c.motion_confirmed(10.2);
        target[axis]=-sign*.012;
        good=good && c.admit_command(target,10.8,&rejection);
        c.note_streamed_target(target,10.8);
        c.note_feedback(measured,10.81); // New frame, but no new displacement.
        const bool wrongly_confirmed=c.motion_confirmed(10.81);
        good=good && !wrongly_confirmed;
        measured[axis]=-sign*.0062;
        const double response_time=overdue ? (active ? 11.11 : 11.81) : 10.9;
        c.note_feedback(measured,response_time);
        c.update(response_time);
        good=good && (c.motion_confirmed(response_time)==!overdue);
        if (overdue) good=good && c.state()==ActuationState::UNCONFIRMED;
        if(good) ++passed; else ++failed;
        std::cout << "{\"axis\":" << axis << ",\"first_sign\":" << sign
                  << ",\"existing_probe\":" << (active?"true":"false")
                  << ",\"overdue\":" << (overdue?"true":"false")
                  << ",\"confirmed_without_new_displacement\":" << (wrongly_confirmed?"true":"false")
                  << ",\"passed\":" << (good?"true":"false") << "}\n";
    }
    std::cout << "{\"summary\":true,\"cases\":" << passed+failed
              << ",\"passed\":" << passed << ",\"failed\":" << failed << "}\n";
    return failed ? 1 : 0;
}

// Reuse the native contract fixtures without constructing a ROS node.
#define main existing_native_reference_main
#include "r22_reference_map_independent_test.cpp"
#undef main

int main() {
    test("idle_rejects_late_goal_token_even_when_wire_matches", [] {
        Case x;
        x.stopped(3, 0, 13);
        const auto wire = x.c.decoded(x.e.sdk);
        const auto result = x.c.admit_command(x.b.id, x.b.owner, x.g.token, x.b.epoch,
            5650, x.c.physical_baseline(), wire, x.now, x.e);
        return !result.ok && result.code == "REFERENCE_IDLE_COMMAND_CHANGED" && x.c.gated();
    });
    test("idle_rejects_changed_wire_even_without_token", [] {
        Case x;
        x.stopped(3, 0, 13);
        auto physical = x.c.physical_baseline();
        physical[3] += Q;
        const auto result = x.c.admit_command(x.b.id, x.b.owner, "", x.b.epoch,
            5650, physical, x.c.map(physical), x.now, x.e);
        return !result.ok && result.code == "REFERENCE_IDLE_COMMAND_CHANGED" && x.c.gated();
    });
    test("late_goal_token_can_drain_before_idle_then_same_wire_hold_is_accepted", [] {
        Case x;
        x.executing();
        x.tick(2600000000ULL);
        required(x.c.terminal(x.g.id, 3, 0).ok);
        const auto wire = x.c.decoded(x.e.sdk);
        const auto physical = x.c.physical_baseline();
        required(x.c.admit_command(x.b.id, x.b.owner, x.g.token, x.b.epoch, 5649,
            physical, wire, x.now, x.e).ok);
        required(x.c.admit_command(x.b.id, x.b.owner, x.g.token, x.b.epoch, 5650,
            physical, wire, x.now, x.e).ok);
        required(x.c.quiesce(4, x.b.id, x.b.owner, x.now, x.e).ok);
        return x.c.admit_command(x.b.id, x.b.owner, "", x.b.epoch, 5651,
            physical, wire, x.now, x.e).ok;
    });
    return fail ? 1 : 0;
}

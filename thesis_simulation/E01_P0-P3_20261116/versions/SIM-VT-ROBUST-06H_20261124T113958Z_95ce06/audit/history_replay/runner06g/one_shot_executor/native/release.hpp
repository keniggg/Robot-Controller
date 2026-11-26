#pragma once
// Approval requires a separately reviewed source release. No environment/CLI override.
namespace release06g {
inline constexpr unsigned native_budget=0;
inline constexpr const char* approval_key_hex="";         // independent Ed25519 public key
inline constexpr const char* trial_id="";                 // one separately approved native trial
inline constexpr const char* ledger="/var/lib/robot-controller/sim-vt-robust-06g/ledger";
inline constexpr const char* bundle_manifest="/etc/robot-controller/sim-vt-robust-06g/approved_release_files.json";
static_assert(native_budget<=1);
}

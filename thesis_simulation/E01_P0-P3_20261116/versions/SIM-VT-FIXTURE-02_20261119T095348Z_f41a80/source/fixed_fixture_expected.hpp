// Generated only from the frozen SIM-VT-FIXTURE-02 model and contract.
#pragma once
namespace fixed_fixture_research {
struct WorldObject { const char* id; double size[3]; double transform[16]; };
static const char* contract_sha256 = "fdbcce44300b443f5b23293dc5218bf2914850c80388d558842f826b4752c9eb";
static const char* model_sha256 = "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57";
static const char* scene_sha256 = "71ba37dce03b4dc57d86ef98e5728574159c7225a005e98a7ec3efabecd7636d";
static const long long expires_unix = 1795132800LL;
static const WorldObject world[] = {
  {"diagnostic_target",{0.0784,0.02571,0.0125},{-0.6879043742922284,-0.7258013308265687,0.0,-0.10774454,0.7258013308265687,-0.6879043742922284,0.0,-0.35981311,0.0,0.0,1.0,0.00625,0.0,0.0,0.0,1.0}},
  {"observed_support",{0.1550000011920929,0.1550000011920929,0.04},{1.0,0.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,0.0,1.0,-0.02,0.0,0.0,0.0,1.0}},
  {"carton_work_support",{0.32,0.26,0.04},{1.0,0.0,0.0,-0.07,0.0,1.0,0.0,-0.32,0.0,0.0,1.0,-0.02,0.0,0.0,0.0,1.0}},
};
}  // namespace fixed_fixture_research

A 动态组件实测：completed_component_measurement；success=null，抓取 BLOCKED。

{
  "schema": 1,
  "run_id": "mujoco-20048bf7215540a58cb8e56d976cdb15",
  "status": "completed_component_measurement",
  "error": null,
  "isolation": {
    "schema": 1,
    "returncode": 0,
    "wall_sec": 17.046556568999904,
    "source_changed": [],
    "source_manifest_sha256": "8859b41dcc911641fb9397bc671b05d1e63fa0bc6e87018cc846c5f3e8bf7fcf",
    "imported_source_audits": 1,
    "import_violations": [],
    "boundary_attempts": [],
    "sandbox": {
      "pid": 3,
      "net_namespace": "net:[4026532969]",
      "host_net_namespace": "net:[4026531840]",
      "mount_namespace": "mnt:[4026532964]",
      "pid_namespace": "pid:[4026532967]",
      "private_namespace_verified": true,
      "allow_own_loopback": false
    },
    "seccomp": {
      "installed": true,
      "no_new_privs": true,
      "denied": [
        "socket",
        "socketpair",
        "connect",
        "bind",
        "listen",
        "accept",
        "accept4",
        "sendto",
        "sendmsg",
        "sendmmsg",
        "setns",
        "unshare",
        "mount",
        "umount2",
        "ptrace",
        "process_vm_writev",
        "open_by_handle_at",
        "bpf",
        "io_uring_setup"
      ],
      "network_syscalls_permitted": false
    },
    "passed": true
  },
  "worker_result": {
    "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/worker_results.json",
    "sha256": "6fc02b04ec4a51016d50c1ee48121a8d894066da990eb1581614abe599d08cf2"
  },
  "physical_rounds": [
    {
      "closure_finger_tracking": null,
      "configuration": {
        "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/round_00/configuration_criteria.json",
        "sha256": "0cc98f26fce303cf35f71214d1d36c4536951456be41037137524f16664eaac2"
      },
      "contact_grasp_success": null,
      "cycle": 0,
      "ended_utc_ns": 1795051440106487557,
      "error": null,
      "full_autonomous_grasp": false,
      "grasp_blockers": [
        "Existing lift backend prescribes qpos/qvel during stepping; forbidden for this experiment.",
        "No accepted A dynamic approach/closure/lift controller and trajectory; B finger mapping is incompatible.",
        "A optical model, unknown perception, MoveIt and production task closed loop are not validated here."
      ],
      "grasp_status": "BLOCKED",
      "hardware_connected": false,
      "idle_planning_wait_calls": 0,
      "idle_planning_wait_sec": 0.0,
      "lift_success": null,
      "measured_arm_travel_rad": [
        1.0553014219594203e-05,
        2.9026353089989243e-06,
        7.402379467169595e-06,
        3.070549675892459e-06,
        5.376043895610749e-06,
        5.10600660297289e-06
      ],
      "metrics": {
        "controller_sec": 0.243906098,
        "intentional_wait_sec": 0.110055111,
        "observation_sec": 1.479546069,
        "physical_steps": 4000,
        "physics_only_rtf": 30.224361556262885,
        "publication_io_sec": 0.430694482,
        "serialization_sec": 0.628390879,
        "simulated_sec": 7.999999999999341,
        "step_p50_us": 52.4275,
        "step_p95_us": 135.11084999999989,
        "step_wall_sec": 0.264687146,
        "windows_display_hz_used": false
      },
      "model": {
        "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/scene/model.xml",
        "sha256": "8bde742a3ac455140d1aa447b3d757b80fe2740b010fa316bb5083207275f940"
      },
      "model_profile": "mimic_adjacent_implicit",
      "numeric_and_limits_completed": true,
      "observed": {
        "last": {
          "actuator_force": [
            -0.0001598419116248806,
            1.1172598368291844,
            0.4932906613490573,
            0.017624223391232485,
            0.04008957483954845,
            6.615374630314363e-07,
            0.1346928768056257,
            -0.13499565272896952
          ],
          "aperture_m": 0.03930384007919066,
          "close_contact_evidence": {
            "disallowed_collision": false,
            "disallowed_contacts": [],
            "geometrically_opposed": true,
            "left_contact": true,
            "left_normal_force_n": 0.13456858801722765,
            "object_displacement_from_preclose_m": 2.8764016866113965e-05,
            "object_support_penetration": false,
            "other_disallowed_collision": false,
            "palm_contact": false,
            "phase": "contact_hold",
            "private_evaluation_only": true,
            "right_contact": true,
            "right_normal_force_n": 0.1352695264687302,
            "robot_support_collision": false,
            "simulation_time_sec": 7.999999999999341,
            "two_sided": true
          },
          "commanded_velocity_rad_s": [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
          ],
          "contact_pairs": [
            {
              "body1": "diagnostic_target",
              "body2": "Link7",
              "distance_m": -0.00034778694265774206,
              "force_torque_contact_frame": [
                0.13456858801722765,
                0.0002083228702736556,
                -0.0002697935758061154,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 21,
              "geom2": 18,
              "normal_contact_frame": [
                0.43084564864122676,
                -0.9024256351844153,
                -2.987521628570219e-06
              ],
              "normal_force_n": 0.13456858801722765,
              "position_m": [
                -0.10582900047918097,
                -0.28498355079469645,
                0.02542679166332639
              ],
              "target_finger": true,
              "target_support": false
            },
            {
              "body1": "diagnostic_target",
              "body2": "Link8",
              "distance_m": -0.00034795472324717074,
              "force_torque_contact_frame": [
                0.1352695264687302,
                -0.00013963227907805992,
                -0.00038218953370066505,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 21,
              "geom2": 20,
              "normal_contact_frame": [
                -0.4308453969180064,
                0.9024257553207251,
                9.40130596612353e-06
              ],
              "normal_force_n": 0.1352695264687302,
              "position_m": [
                -0.12327872852965652,
                -0.2494737088771837,
                0.025065767320152213
              ],
              "target_finger": true,
              "target_support": false
            },
            {
              "body1": "detected_support",
              "body2": "diagnostic_target",
              "distance_m": -0.0001841209297624071,
              "force_torque_contact_frame": [
                0.048741082768142985,
                0.00028396004266349956,
                0.00028326714787727734,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 22,
              "geom2": 21,
              "normal_contact_frame": [
                0.0,
                0.0,
                1.0
              ],
              "normal_force_n": 0.048741082768142985,
              "position_m": [
                -0.144279066716008,
                -0.30358276426293535,
                -9.206046488120356e-05
              ],
              "target_finger": false,
              "target_support": true
            },
            {
              "body1": "detected_support",
              "body2": "diagnostic_target",
              "distance_m": -0.00018406433740319507,
              "force_torque_contact_frame": [
                0.04877568180754385,
                -0.0001035767045958931,
                9.824228985899977e-05,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 22,
              "geom2": 21,
              "normal_contact_frame": [
                0.0,
                0.0,
                1.0
              ],
              "normal_force_n": 0.04877568180754385,
              "position_m": [
                -0.0720849745469282,
                -0.26911519898949,
                -9.203216870159753e-05
              ],
              "target_finger": false,
              "target_support": true
            },
            {
              "body1": "detected_support",
              "body2": "diagnostic_target",
              "distance_m": -0.00018417358556032694,
              "force_torque_contact_frame": [
                0.04935528444350646,
                0.0003764798658098846,
                8.949977837735199e-05,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 22,
              "geom2": 21,
              "normal_contact_frame": [
                0.0,
                0.0,
                1.0
              ],
              "normal_force_n": 0.04935528444350646,
              "position_m": [
                -0.16151284935268642,
                -0.26748571817840167,
                -9.208679278016347e-05
              ],
              "target_finger": false,
              "target_support": true
            },
            {
              "body1": "detected_support",
              "body2": "diagnostic_target",
              "distance_m": -0.0001841169932011149,
              "force_torque_contact_frame": [
                0.04938986915889252,
                -1.1067701242817307e-05,
                -9.552456421238198e-05,
                0.0,
                0.0,
                0.0
              ],
              "geom1": 22,
              "geom2": 21,
              "normal_contact_frame": [
                0.0,
                0.0,
                1.0
              ],
              "normal_force_n": 0.04938986915889252,
              "position_m": [
                -0.08931875718360663,
                -0.23301815290495628,
                -9.205849660055745e-05
              ],
              "target_finger": false,
              "target_support": true
            }
          ],
          "ctrl": [
            -1.9828302047587534,
            -0.3902132484560647,
            0.5923973012857365,
            0.014882787224008995,
            -0.8096691931095594,
            -0.7133565878225044,
            -0.018977945460576053,
            0.018977945460576053
          ],
          "joint_qpos": [
            -1.9828300064752276,
            -0.40262776312518106,
            0.5869164144090009,
            0.014629959235589546,
            -0.8102409453749161,
            -0.713356469555717,
            -0.019652207833354782,
            0.019652138249525528
          ],
          "joint_qvel": [
            1.1833032856913073e-05,
            3.873615940854082e-06,
            -9.035369037527663e-07,
            7.37357981287689e-06,
            -6.691626458941139e-06,
            -8.547918439234514e-07,
            2.2799678588571327e-05,
            2.244213415348807e-05
          ],
          "numerical_warnings": [],
          "slip": null,
          "support_contact": true,
          "target_height_m": 0.014815881038501497,
          "target_position_m": [
            -0.11679893003293614,
            -0.2683004453364281,
            0.014815881038501497
          ],
          "target_quaternion_wxyz": [
            0.9753015308387613,
            -5.638160931800902e-07,
            -4.903474340153312e-07,
            0.22087762209651557
          ],
          "target_velocity_rot_lin": [
            -0.0007307138569735733,
            -0.000356173705286181,
            -0.0013545380243251037,
            -9.439406622735312e-06,
            1.964305392960907e-05,
            2.131320822267701e-06
          ]
        },
        "max_absolute_joint_target_error": 0.01241738603790249,
        "max_target_height_m": 0.014815959576776505,
        "min_target_height_m": 0.014815308808237369,
        "supported_samples": 4000
      },
      "original_task_result": null,
      "production_graph_sec": 0.0,
      "qpos_written_after_reset": false,
      "raw_trajectory": {
        "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/round_00/trajectory.jsonl",
        "sha256": "bd0a825d3ecbe678fe53eb80cc0e54e719eff69643894c65c9572862ced9f0d6"
      },
      "run_id": "mujoco-20048bf7215540a58cb8e56d976cdb15",
      "schema": 1,
      "seed": 20261104,
      "stability_measurements": {
        "final_arm_speed_rad_s": 1.1833032856913073e-05,
        "max_arm_error_rad": 0.01241738603790249,
        "max_arm_speed_rad_s": 0.0003699919163632947,
        "max_finger_error_m": 0.0006816314671352734,
        "max_mimic_residual_m": 1.3206696363374931e-05
      },
      "stability_qualified": true,
      "started_utc_ns": 1795051429028074783,
      "success": null,
      "success_evaluation": "not_evaluated",
      "termination": "completed",
      "trajectory_component": {
        "close_samples": 400,
        "contact_close_success": true,
        "end_of_close": {
          "disallowed_collision": false,
          "disallowed_contacts": [],
          "geometrically_opposed": true,
          "left_contact": true,
          "left_normal_force_n": 0.13402940246426426,
          "object_displacement_from_preclose_m": 2.3790631643360657e-05,
          "object_support_penetration": false,
          "other_disallowed_collision": false,
          "palm_contact": false,
          "phase": "finger_closing",
          "private_evaluation_only": true,
          "right_contact": true,
          "right_normal_force_n": 0.13521968317010957,
          "robot_support_collision": false,
          "simulation_time_sec": 1.6000000000000012,
          "two_sided": true
        },
        "execution_authorized": false,
        "failure_code": null,
        "final_contact": {
          "disallowed_collision": false,
          "disallowed_contacts": [],
          "geometrically_opposed": true,
          "left_contact": true,
          "left_normal_force_n": 0.13456858801722765,
          "object_displacement_from_preclose_m": 2.8764016866113965e-05,
          "object_support_penetration": false,
          "other_disallowed_collision": false,
          "palm_contact": false,
          "phase": "contact_hold",
          "private_evaluation_only": true,
          "right_contact": true,
          "right_normal_force_n": 0.1352695264687302,
          "robot_support_collision": false,
          "simulation_time_sec": 7.999999999999341,
          "two_sided": true
        },
        "first_contact": {
          "disallowed_collision": false,
          "disallowed_contacts": [],
          "geometrically_opposed": false,
          "left_contact": false,
          "left_normal_force_n": 0.0,
          "object_displacement_from_preclose_m": 0.0,
          "object_support_penetration": false,
          "other_disallowed_collision": false,
          "palm_contact": false,
          "phase": "finger_closing",
          "private_evaluation_only": true,
          "right_contact": true,
          "right_normal_force_n": 0.017038670410792944,
          "robot_support_collision": false,
          "simulation_time_sec": 1.390000000000001,
          "two_sided": false
        },
        "first_opposed_contact": {
          "disallowed_collision": false,
          "disallowed_contacts": [],
          "geometrically_opposed": true,
          "left_contact": true,
          "left_normal_force_n": 0.017357326857259076,
          "object_displacement_from_preclose_m": 2.5490103057198968e-06,
          "object_support_penetration": false,
          "other_disallowed_collision": false,
          "palm_contact": false,
          "phase": "finger_closing",
          "private_evaluation_only": true,
          "right_contact": true,
          "right_normal_force_n": 0.03235077370040515,
          "robot_support_collision": false,
          "simulation_time_sec": 1.396000000000001,
          "two_sided": true
        },
        "full_task_trials": 0,
        "grasp_success": null,
        "lift_success": null,
        "lift_tested": false,
        "max_object_displacement_from_preclose_m": 2.91855992848527e-05,
        "passed": true,
        "physical_contact_evaluation_only": true,
        "preparation_samples": 400,
        "source_close_predicate_reached": true,
        "source_single_finger_displacement_limit_m": 0.002,
        "termination": "completed"
      }
    }
  ],
  "total_physical_steps": 4000,
  "publication": {
    "bundle": {
      "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/package/viewer.zip",
      "sha256": "53c235257ad3a703c82ae6693a0636640bea986c0f5faef0e136986180d9645d"
    },
    "kind": "simulation_display_publication",
    "manifest": {
      "path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/scene/manifest.json",
      "sha256": "55c3ecd713a5320fe006d4b3730e16ef831a054589b0f354a921d987b9e945a9"
    },
    "run_id": "mujoco-20048bf7215540a58cb8e56d976cdb15",
    "schema": 1,
    "state_path": "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/native_runs/fixed_close/physics/latest.json"
  },
  "host_timing": {
    "wall_sec": 17.327643708000096,
    "closing_reserve_sec": 9.0,
    "package_sec": 0.6178954649999469,
    "atomic_publication_sec": 0.2151522340000156
  },
  "success": null,
  "grasp_status": "BLOCKED",
  "hardware_connected": false,
  "windows_native_render_verified": false,
  "auto_retry": false
}

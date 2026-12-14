# Phase 2B frozen-source equivalence manifest

Frozen repository: pvadlamudirocks-lgtm/2474V-Code
Branch: ez-template-final-checkpoint-2026-11-25
Verified branch commit: bf8f7984f09448589ccc67e9e4d6c59a2722ae6d
Local reference: C:\Users\vadla\Downloads\2474V Startup Recovery

## Method and result

Read-only GitHub recursive Git tree retrieval at the exact commit, truncated=false.
For each selected local file, computed SHA-1 over the Git blob header
("blob " + byte length + NUL) followed by file bytes. Compared to the remote
blob ID. For text that did not match raw bytes, repeated with ONLY CRLF changed
to LF. No whitespace trimming, semantic rewriting or other normalization.
Binary EZ-Template.a was compared raw only.

114 files: 74 EXACT, 40 CRLF_ONLY, 0 missing, 0 substantive differences.
CRLF_ONLY means raw hashes differ, but the normalized hash equals the remote
hash shown. It does not mean byte-identical. An inverse source inventory check
found no local-only active code files in the selected directories.

Coverage: all frozen src, patches, tests, project/EZ include files except vendor
pros/okapi/liblvgl trees; plus Makefile, common.mk, project.pros, firmware/EZ-Template.a.
No whole-repository equivalence claim is made for excluded vendor assets/backups.
No Git fetch, checkout, index refresh, commit or original-project mutation occurred.

The archive is exactly equal to the frozen archive; SHA-256:
36E4285B91B157991A37298D32BCFB276FB44F825B71FE1900DBB140AA7869FB.
All relevant driver, mechanism, safety and calibration source in this scope agrees.
Conflicting comments/configuration documented in Phase 2A are shared checkpoint
issues, not differences introduced in the local reference.

## Per-file content comparison

| Path | Frozen blob SHA-1 | Local raw blob SHA-1 | Result |
|---|---|---|---|
| Makefile | 0f4b87d3240cca489f8bea83d6507a545f4c6812 | 7e2428c51d0d6f2ea30f97e646731742c40f7add | CRLF_ONLY |
| common.mk | a601bcaf0752c55f63fc119901ad771d4bacfe89 | 5d6c39c8e09d74a2b031372912bfbd6fa9015c04 | CRLF_ONLY |
| firmware/EZ-Template.a | 13acae14d3f50684313788a6160ddae9d6d058a5 | 13acae14d3f50684313788a6160ddae9d6d058a5 | EXACT |
| include/EZ-Template/PID.hpp | a44d0b0954b2fbf5d290e438a64c926e899d4e8e | 124838f1e988a4a3009b6a62e4a55fa4eb1aeec2 | CRLF_ONLY |
| include/EZ-Template/api.hpp | 7989cf0152b8c2f4a364b7294312c2c59264c344 | 4fa5364ffbeff9c21abf692ff3de9849d73d999c | CRLF_ONLY |
| include/EZ-Template/auton.hpp | 2a12dca3688d322d5df15b03faa339615cd0cf19 | 3fe487cb349ae75204673978c8d7465e04d4d5da | CRLF_ONLY |
| include/EZ-Template/auton_selector.hpp | e8f46febd6847ce0c937f75619583ba21c096690 | f89788a4cfd90b14d751b15da4e5584f8fb8fe6a | CRLF_ONLY |
| include/EZ-Template/drive/drive.hpp | 200d0600b55956620a174f96537423a5bd53c6fd | 08b9e4eba911f14c64bed9609cc4788c9186912c | CRLF_ONLY |
| include/EZ-Template/motion_output_safety.hpp | f308ec68cd551a7d255e49f88c3bc8dc96054f98 | f308ec68cd551a7d255e49f88c3bc8dc96054f98 | EXACT |
| include/EZ-Template/navigation_hooks.hpp | a90bd6c1baaa101be6f7926426cba5ec82bb4cb1 | 24fdbf2042fc7925067b8de01b84d36994c5643a | CRLF_ONLY |
| include/EZ-Template/path_trace_hook.hpp | d6cba36d44fc54257100d6105c107c808fcee858 | d6cba36d44fc54257100d6105c107c808fcee858 | EXACT |
| include/EZ-Template/piston.hpp | af11a22310c0030169ee0ded790a8357e03e67a3 | f468e4fcfab560c1f96722640bf30a93a2dd77c2 | CRLF_ONLY |
| include/EZ-Template/sdcard.hpp | ce1250e8a153ba269c5d8aade8f7e6869f1bd1cd | 28e9ea5f9f1111993c1ce2e040b235bf0b781e52 | CRLF_ONLY |
| include/EZ-Template/slew.hpp | 4f33e3020e7e8b6be5da3d155bcbd584aef6cb11 | 58442adc29a608ff03d705b489651247efa81953 | CRLF_ONLY |
| include/EZ-Template/tracking_wheel.hpp | 05a60b6b63cddd9269cebbbe886b2491feb0c146 | cfc08aaa2163e3c2636eb36ba1a55819c6684fb5 | CRLF_ONLY |
| include/EZ-Template/util.hpp | 94d9d1dc092d334da26cbad72ba1b64fe483e051 | ca2a04c6db59e390528d30143867d028fecd19ce | CRLF_ONLY |
| include/anti_tip.hpp | d20df3c348a7ed9f8191c2a9d654713e93efb69e | d20df3c348a7ed9f8191c2a9d654713e93efb69e | EXACT |
| include/api.h | d56915cc7b186602e6358b1670f5b14f96851fd4 | 3cdb0816790eebce1ba897093fed46e37a4ea3f7 | CRLF_ONLY |
| include/auton_actions.hpp | eaf6f22312fa417e76833ab3182653f86564540f | 359371729cd4ed9f8f3c30a95d9b17cd683abced | CRLF_ONLY |
| include/auton_auto_clamp_state.hpp | c79ac3c4d9bf45acbc0fd0c20e27e4d1acd98025 | c79ac3c4d9bf45acbc0fd0c20e27e4d1acd98025 | EXACT |
| include/auton_log.hpp | 552c7edced36037a025047d1bb8ec02611895d1f | 552c7edced36037a025047d1bb8ec02611895d1f | EXACT |
| include/auton_math.hpp | 0df03d554511908ce91b2fc0c29df121fe4c74bd | 0df03d554511908ce91b2fc0c29df121fe4c74bd | EXACT |
| include/auton_route.hpp | d4696cd211a0c47f17a6ca4afda9bd86e932fe71 | d4696cd211a0c47f17a6ca4afda9bd86e932fe71 | EXACT |
| include/autons.hpp | 0e296de297552c0d49d06420defab30eca030ecc | 0e296de297552c0d49d06420defab30eca030ecc | EXACT |
| include/boomerang_motion_trace.hpp | ef93dfc5d24970434fcf72735a37908c528977aa | 55d51cf3518bdc4b6163c6ab21fe2368d9fdca7e | CRLF_ONLY |
| include/boomerang_report_writer.hpp | b692e629870ede9e882a06ee4c76c8b1f0d3bc6e | f1e2be4611f8e2034e3526ddb43b353bd471ccc8 | CRLF_ONLY |
| include/boomerang_trace_data.hpp | a2822e40c4a179841c4424f0c139955b22d85132 | a2822e40c4a179841c4424f0c139955b22d85132 | EXACT |
| include/boomerang_trace_options.hpp | cb122b1ca2735d65a9620dc28cb612a8d2368e38 | cb122b1ca2735d65a9620dc28cb612a8d2368e38 | EXACT |
| include/claw_distance.hpp | 7c54c0abacf698e9195630ea14c74ee225e4a025 | 7c54c0abacf698e9195630ea14c74ee225e4a025 | EXACT |
| include/dev_tests.hpp | c201923ac99dc1b0ccfb36802e81b4d4717d2182 | c201923ac99dc1b0ccfb36802e81b4d4717d2182 | EXACT |
| include/distance_correction.hpp | 5c1c7f5a8c765a9b040b9b5237016b92b4bc7aa2 | 5c1c7f5a8c765a9b040b9b5237016b92b4bc7aa2 | EXACT |
| include/field_points.hpp | cf61852c84913464b14cd49d522c0b57206a5f35 | cf61852c84913464b14cd49d522c0b57206a5f35 | EXACT |
| include/full_system_diag.hpp | 2de9a0be02a7dab3ed471de65f1a1abf1d2e9e1c | 2de9a0be02a7dab3ed471de65f1a1abf1d2e9e1c | EXACT |
| include/full_system_diag_limits.hpp | e53d49d7d8e3878421a9133496ca37dfd8230c7f | addd14866b2b7544fcea4298c95ec5865be10105 | CRLF_ONLY |
| include/geometry_turn_deadline.hpp | d533eb2ca606ef1b4433f7b2449fadd252a0bee5 | d533eb2ca606ef1b4433f7b2449fadd252a0bee5 | EXACT |
| include/lift_calibration.hpp | 26b4b442307a55c2648a3d6cdc6c2d9f5bed99dd | 26b4b442307a55c2648a3d6cdc6c2d9f5bed99dd | EXACT |
| include/lift_height.hpp | abdfaf5656c0eb26bc498f162bf6f074746a105a | abdfaf5656c0eb26bc498f162bf6f074746a105a | EXACT |
| include/lift_height_math.hpp | 1cffeb0c10afa103519849bdfcbf36b5023c9abc | 1cffeb0c10afa103519849bdfcbf36b5023c9abc | EXACT |
| include/main.h | 2e6f08b3f88c0ef01376e78150f786c60620dafa | b2327b9e03d8e430394e83b89edbb977cb0b4b22 | CRLF_ONLY |
| include/motion_exit_trace.hpp | 4e3c33f37859781d6f153d6d8fec392be919c5a5 | 4e3c33f37859781d6f153d6d8fec392be919c5a5 | EXACT |
| include/nav_diagnostics.hpp | f8204fa202741524e502cea1b3260d7ff9df4d6a | f8204fa202741524e502cea1b3260d7ff9df4d6a | EXACT |
| include/nav_sequence.hpp | cf2a61886c17aac34774b70afeed3bc6592ecd32 | a8722dae6bf1099e4443f10bde66dc965ac863ca | CRLF_ONLY |
| include/navigation.hpp | eb78832c92ecc168ed54ac75d4690de7cf418c01 | ad58ac03f4020450d6774255e814b70ecef1b01f | CRLF_ONLY |
| include/path_motion_trace.hpp | f5f37219fa5c71039e326424c635113973edc367 | f5f37219fa5c71039e326424c635113973edc367 | EXACT |
| include/pinnacle_auton.hpp | 0b37b4009a0b8e45dc970f49e4f18ef8a4ace09f | 0b37b4009a0b8e45dc970f49e4f18ef8a4ace09f | EXACT |
| include/pose_recorder.hpp | 70abdb75bfed580675bccf3aeff3b55a06433e34 | 70abdb75bfed580675bccf3aeff3b55a06433e34 | EXACT |
| include/preload_motion.hpp | 794e8cd7adc025a734c3acc03d99df061cdd5532 | 7111f014d733ed21968790eb7e2d00fe1280f68b | CRLF_ONLY |
| include/robot_imu.hpp | 0f224108f81b60bcf8bc4aa955747d193dc7b4bf | 0f224108f81b60bcf8bc4aa955747d193dc7b4bf | EXACT |
| include/route_config.hpp | f83569cd9c7b8bd848f67328a498778f4d756253 | f83569cd9c7b8bd848f67328a498778f4d756253 | EXACT |
| include/stability_math.hpp | 85db9b8523ede06af7e04b810804b0fdb3d06a72 | 85db9b8523ede06af7e04b810804b0fdb3d06a72 | EXACT |
| include/subsystems.hpp | 03faa308e12071230704e1d7fa6ed135e2c0cc10 | 2f6abbf7841bb2235d25029c7bb996d48da6507e | CRLF_ONLY |
| include/telemetry.hpp | 2cba46843e34e32946cb7ab963657b100b52715b | 2cba46843e34e32946cb7ab963657b100b52715b | EXACT |
| include/telemetry_format.hpp | 3fde8172c3b4ad0eed3c8388aa68603cdce56122 | 3fde8172c3b4ad0eed3c8388aa68603cdce56122 | EXACT |
| include/wall_correction.hpp | 75878b731f4edf95e2283696e9f45c9a4029c330 | 75878b731f4edf95e2283696e9f45c9a4029c330 | EXACT |
| patches/EZ-Template/PID.cpp | da766c351ac6b73824315c60d7d06f2c3813f37c | da766c351ac6b73824315c60d7d06f2c3813f37c | EXACT |
| patches/EZ-Template/drive.cpp | 23f9e12562d4da45584004239b3be708dd9a2ccc | 23f9e12562d4da45584004239b3be708dd9a2ccc | EXACT |
| patches/EZ-Template/exit_conditions.cpp | a977f0c251c7a84d12934c6efe944f09e6609bff | 1fd8a431b53a7b422e4e089a48c534a9454c2922 | CRLF_ONLY |
| patches/EZ-Template/pid_tasks.cpp | 16bcf3d4f0c9ac4163fbdf865b1cff5606dee581 | ff7ad752b7c85e41f9beff35e6fdf09a3faeca66 | CRLF_ONLY |
| patches/EZ-Template/set_odom_pid.cpp | a318a4e02c8120e60452cca96b541634231616be | a318a4e02c8120e60452cca96b541634231616be | EXACT |
| patches/EZ-Template/slew.cpp | aef65c96dcb1912c6f8567a65d61ee4a46b9e666 | aef65c96dcb1912c6f8567a65d61ee4a46b9e666 | EXACT |
| project.pros | 5914c983a16f28c80eb57f0726716e4fbf7956ff | d40457e482fe392941fed3e941eee9032ee95112 | CRLF_ONLY |
| src/anti_tip.cpp | 29166b6605fa547da310f5164592152f1623cc87 | 29166b6605fa547da310f5164592152f1623cc87 | EXACT |
| src/auton_actions.cpp | 6934dc4b29afd566be563f8f930215dbe7fc8176 | 6934dc4b29afd566be563f8f930215dbe7fc8176 | EXACT |
| src/auton_example.cpp | 01506bd4ee4d38254259601ec3ef4334d2bb8e15 | 77005a4bf1d2cd6f35f33238eb9343e77ffb4114 | CRLF_ONLY |
| src/auton_log.cpp | 38e61005e83ff420bae6d768374f65a4b58f5ba8 | 38e61005e83ff420bae6d768374f65a4b58f5ba8 | EXACT |
| src/auton_route.cpp | 5a090df2f743f86ce261c2b209e56fc349220d21 | 5a090df2f743f86ce261c2b209e56fc349220d21 | EXACT |
| src/autons.cpp | fc226892ac6abe240bf6d66900bbc4cbb4e030b5 | fc226892ac6abe240bf6d66900bbc4cbb4e030b5 | EXACT |
| src/boomerang_motion_trace.cpp | 7fb1f0763b5c8a8554feb308f2c0a54f7a02e3de | 7fb1f0763b5c8a8554feb308f2c0a54f7a02e3de | EXACT |
| src/claw_distance.cpp | 5f512c9e58b1c86b89a1ba42634f1eed7860ab5b | 5f512c9e58b1c86b89a1ba42634f1eed7860ab5b | EXACT |
| src/custom_auton.cpp | ff8024592089d340ea7e1937c72965e6c6b97ee7 | ff8024592089d340ea7e1937c72965e6c6b97ee7 | EXACT |
| src/dev_tests.cpp | 319d0bf865c160dcd32578bf38d1fd14b30161c1 | 319d0bf865c160dcd32578bf38d1fd14b30161c1 | EXACT |
| src/distance_correction.cpp | 1b630518571e6dfc1a1824e2480c227a6a483387 | 1b630518571e6dfc1a1824e2480c227a6a483387 | EXACT |
| src/final_turn_trace.cpp | 285096ae876e5fa67aaef1a82d22c6efd6729be5 | 285096ae876e5fa67aaef1a82d22c6efd6729be5 | EXACT |
| src/full_system_diag.cpp | 110d56dd94568b228c6de612357c9e878307b209 | 110d56dd94568b228c6de612357c9e878307b209 | EXACT |
| src/lift_height.cpp | c48ecceac95a7058a15e3883644a598851d88743 | c48ecceac95a7058a15e3883644a598851d88743 | EXACT |
| src/main.cpp | e6436afa45369cd06a3a909a4c506ff44b565228 | a8e2350911368ac458874ecb09e2bb877b2a7358 | CRLF_ONLY |
| src/motion_exit_trace.cpp | 4395bbc03c86866712ac15027e0d41ee8d89ef5a | 367f6db1cea520e661ef8079addee00a2684eaff | CRLF_ONLY |
| src/nav_diagnostics.cpp | e36306e6884841bede7995b0f0c0b647e609b0c3 | e36306e6884841bede7995b0f0c0b647e609b0c3 | EXACT |
| src/nav_sequence.cpp | eb4610e85987fa94f88f3f34d0c8d767d435b6ad | ea0afdf2ae7f1b009e261ddc56087f6ef0883c96 | CRLF_ONLY |
| src/navigation.cpp | 86366a83d45433a971d1cd383509dd2d45f2201a | 86366a83d45433a971d1cd383509dd2d45f2201a | EXACT |
| src/path_motion_trace.cpp | de29151ed3f2be16d15aa2bf65a7eb5caa9175f8 | de29151ed3f2be16d15aa2bf65a7eb5caa9175f8 | EXACT |
| src/pinnacle_auton.cpp | 18cd91201ad6454729ba9e7412e26cd6af9ccdc9 | 18cd91201ad6454729ba9e7412e26cd6af9ccdc9 | EXACT |
| src/pose_recorder.cpp | c4195aef7f0e07fedbbb152fe8c5866ddd00bae3 | c4195aef7f0e07fedbbb152fe8c5866ddd00bae3 | EXACT |
| src/preload_motion.cpp | ce6c0976070f28adc2105d7784599d02ced04f51 | 3aaad46e27f8d5d486c55bdc472e0d87ea467261 | CRLF_ONLY |
| src/reverse_right_diag.cpp | 55417d0c65e755c873abe162542cd60986743741 | 55417d0c65e755c873abe162542cd60986743741 | EXACT |
| src/robot_imu.cpp | e5cf278cfcb3edcacacb069546916bf96881a96c | e5cf278cfcb3edcacacb069546916bf96881a96c | EXACT |
| src/subsystems.cpp | 4f9ecbbd836e7622670e7474aad4c133e8b991d1 | 79480d424285ac914b919b27685abd5942a9bd99 | CRLF_ONLY |
| src/telemetry.cpp | 490213df1f661663a4e1b9b2dc59e832ce3872ab | 490213df1f661663a4e1b9b2dc59e832ce3872ab | EXACT |
| src/turn_velocity_trace.cpp | ecf54f0cb062de729581f4912c0e68daeaf7383d | ecf54f0cb062de729581f4912c0e68daeaf7383d | EXACT |
| src/wall_correction.cpp | cfdd8c64525ef3188a97809a8d42da41a0f63cdd | cfdd8c64525ef3188a97809a8d42da41a0f63cdd | EXACT |
| tests/auton_auto_clamp_test.cpp | 9158fb4a7fcdf8202edbe4225b2d074c3831daaa | 9158fb4a7fcdf8202edbe4225b2d074c3831daaa | EXACT |
| tests/auton_math_test.cpp | 88ae172be316f7cf620db4700b8e27950a98b8d1 | 88ae172be316f7cf620db4700b8e27950a98b8d1 | EXACT |
| tests/boomerang_report_writer_test.cpp | 2b78852af967f70e93d0d71bb4dd983ab9d5cc94 | 33fc202cda3f404f2f58360111a36122ad7ec003 | CRLF_ONLY |
| tests/boomerang_trace_test.cpp | 83b63dbd9b4a32aab9040468bfed2bedf20cd13b | cf818a7f9418a14d27ac8b885281fc7701ddd2a4 | CRLF_ONLY |
| tests/boomerang_transport_test.cjs | 80d30d61e67a51199e1f4cc8a796ebbcdcc1dd79 | 9d9ce0e2b7d9e244d96afca0fcdc81a531fcea3f | CRLF_ONLY |
| tests/claw_distance_integration_test.cjs | a5b4eb31de0108a7a2e393ae3fe12b1ab9cace43 | 903e0ebc9d39b2cfd7a32f9cf6881ffdcaa6e2d9 | CRLF_ONLY |
| tests/full_system_diag_test.cpp | 4287c5aa6e30188a40e0c643a46948978fa3468e | 83c7ede4a315d61332dc10e47992ad3c76681a8b | CRLF_ONLY |
| tests/geometry_turn_deadline_test.cpp | de253a0e30aead75c5d27aed6a924a103a01090a | de253a0e30aead75c5d27aed6a924a103a01090a | EXACT |
| tests/lift_blue_velocity_test.cjs | 8334069fd3053a438889eaabc60f2da29fec5d95 | 745e17071701655b99827adc9c42231ac9186537 | CRLF_ONLY |
| tests/lift_conflict_policy_test.cpp | aae0afdf764c44e488393a9662cbec46c31d5565 | aae0afdf764c44e488393a9662cbec46c31d5565 | EXACT |
| tests/lift_conflict_writer_test.cjs | 90190e85ca014905d61d866611bef7ba297e5c8f | 90190e85ca014905d61d866611bef7ba297e5c8f | EXACT |
| tests/motion_output_safety_test.cpp | b935dd26fffcae84381b02a679706cc362e06e3d | b935dd26fffcae84381b02a679706cc362e06e3d | EXACT |
| tests/native_corrections23_harness.cjs | 3b638ae4ef4c2344f55eac2ae38cf83827bce4c1 | 3b638ae4ef4c2344f55eac2ae38cf83827bce4c1 | EXACT |
| tests/native_corrections23_test.cpp | 6360853aa8c2af153ad039641a752ba9fb9377ce | 6360853aa8c2af153ad039641a752ba9fb9377ce | EXACT |
| tests/p16_v5_conversion_test.cjs | f189b8cf61893e1dd49b111662c7edba1def49fe | f99efe871325c84e635e2ae7bb813a50005c4cb2 | CRLF_ONLY |
| tests/phase1_host/EZ-Template/api.hpp | 034231ac7962d1f31c4d70c5eaac413803502ead | 034231ac7962d1f31c4d70c5eaac413803502ead | EXACT |
| tests/phase1_host/EZ-Template/util.hpp | 5cae1256341045bfbca63c40e40f2836e7ddeb4a | 5cae1256341045bfbca63c40e40f2836e7ddeb4a | EXACT |
| tests/phase1_host/api.h | 11760c176f14608c5e6063061032f245d1142e92 | 11760c176f14608c5e6063061032f245d1142e92 | EXACT |
| tests/pinnacle_auton_mock.hpp | 2831d9743a0c16dfaba4d29846879379be0e407d | 2831d9743a0c16dfaba4d29846879379be0e407d | EXACT |
| tests/pinnacle_auton_test.cjs | 134fa78f7abc8600660246577ba687f071e2b90a | 134fa78f7abc8600660246577ba687f071e2b90a | EXACT |
| tests/pinnacle_auton_test.cpp | 4872e79b2406e3f5a0c4e7c2dbcb5dcd53ec9967 | 4872e79b2406e3f5a0c4e7c2dbcb5dcd53ec9967 | EXACT |
| tests/telemetry_stability_test.cpp | a39c0f3fcd726f8f8c30bb043ab10a05791c85fa | a39c0f3fcd726f8f8c30bb043ab10a05791c85fa | EXACT |
| tests/verify_boom_report.cjs | 60e1c781246dbc8f39998936dbb0940df7febbf6 | 997b29f91a60d8888396a0f29ecf4090ef289acc | CRLF_ONLY |
| tests/verify_phase1_link.cjs | 850552ef757359ef45999dec87b0c6ac420f8a07 | 850552ef757359ef45999dec87b0c6ac420f8a07 | EXACT |

## Primary sources

- [Frozen commit tree](https://github.com/pvadlamudirocks-lgtm/2474V-Code/tree/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d)
- [Frozen archive](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/firmware/EZ-Template.a)
- [Tagged EZ driver implementation](https://github.com/EZ-Robotics/EZ-Template/blob/v3.2.2/src/EZ-Template/drive/user_input.cpp)
- [Frozen patched output/encoder implementation](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/patches/EZ-Template/drive.cpp)
- [Frozen patched PID implementation](https://github.com/pvadlamudirocks-lgtm/2474V-Code/blob/bf8f7984f09448589ccc67e9e4d6c59a2722ae6d/patches/EZ-Template/PID.cpp)


# Final collected results — 2026-12-12

- Focused regressions: PASS (125 session checks, actual main/route fixtures in both profiles, native writer/drain fixture, protected-source equivalence).
- Native clean PROS compile/link/package: PASS development and match. Match was built last and remains active.
- Deployment guard regression: PASS; no serial connection or upload.
- Frozen competition: 791/791 SHA-256 verified; original live competition: 791/791; Driver Skills: 791/791; baseline ZIP: 791/791.
- Protected experimental source/dependency files unchanged: 730.
- Physical Timed Run/official field/handoff timing: NOT TESTED. No autonomous activation fix is claimed physically verified.

| Profile | Hot SHA-256 | Cold SHA-256 |
|---|---|---|
| match | 825E75540A239B3AFB19F9EA048874604007834F0AB6A6A686DA95F6F3CDE026 | FDBA499F9AECE5E94C3CF1E1807F9482ED8495EFF1EA29D2145C9E8B075E14F6 |
| development | 73B7144C5BD1B9FF62C67098D3F21E6E5DA39CBA1096432E95CF31CCEB7E7C13 | FDBA499F9AECE5E94C3CF1E1807F9482ED8495EFF1EA29D2145C9E8B075E14F6 |

Modified LemLib.a SHA-256: 02B95C0657A22A699E776817674ED9BB8F90728D4E4EF91115BE893AC7C72043.

See work/batch01/checkpoint.txt for the implementation commit and tag. See work/batch01/changed-files.txt for the complete changed-file inventory, including tests and mocks. No GitHub push or upload occurred.

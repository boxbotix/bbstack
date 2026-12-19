# Tasks

- [x] 1. Owner approves the proposal.
- [x] 2. `tools/clean_cache.sh`: dry run by default, keep rules, pinned Cargo output directories. Acceptance: `tools/clean_cache_test.sh` passes.
- [x] 3. `tools/clean_cache_test.sh`: one case per keep rule, failed checks, threshold bounds, and build directory overrides. Acceptance: fails when a keep rule is removed from a copy of the script.
- [x] 4. Independent review record approves the head.
- [x] 5. Review round 2: clear inherited Git settings in the script and test, keep paths containing Cargo template braces, read sizes without the path. Acceptance: the test covers each case and both output paths.
- [x] 6. Archive this change.

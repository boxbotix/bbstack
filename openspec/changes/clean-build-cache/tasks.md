# Tasks

- [ ] 1. Owner approves the proposal. Hold: OPEN-Q proposal awaits owner approval
- [x] 2. `tools/clean_cache.sh`: dry run by default, keep rules, pinned Cargo output directories. Acceptance: `tools/clean_cache_test.sh` passes.
- [x] 3. `tools/clean_cache_test.sh`: one case per keep rule, failed checks, threshold bounds, and build directory overrides. Acceptance: fails when a keep rule is removed from a copy of the script.
- [ ] 4. Independent review record approves the head.
- [ ] 5. Archive this change.

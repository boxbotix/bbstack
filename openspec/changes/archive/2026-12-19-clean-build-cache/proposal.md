# Proposal: Reclaim disk from idle Cargo build output

Track: `quick` (adds one developer script and its test; adds no spec Requirement, modifies no `openspec/specs/` capability, and touches no boot path, gate file, or safety-path file)
Author: `claude` (`claude-opus-5-5`, `medium`)
Approved-by: coby (2026-12-19) sha256:fc215a2730fe

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When someone runs the cleanup without asking it to delete:** it only lists what it would remove and why it keeps the rest. Deleting always takes an explicit extra option.
- **When someone asks it to delete:** it removes the build output of the main checkout and of every agent worktree of this repository, including worktrees that belong to other agents, if that output has been unused for an hour. The person running it can choose a different waiting time. The next build there starts from scratch.
- **When anything about a folder is in doubt:** it keeps the folder. That covers recent use, a program still using it, links that lead elsewhere, files under version control, a missing build-cache marker, a worktree that was moved or replaced, and any safety check that fails to run.
- **When a flashed board still needs its exact firmware file to read its logs:** the cleanup does not know that and removes the file with the rest. The person running it saves that file first.
- **When a build starts at the moment its folder is being removed:** that build can fail and need a rerun. This is accepted instead of adding locking.

## Why

Each active worktree holds about 3 GB of build output and the development disk keeps running low. `ateam state prune` removes finished worktrees but leaves build output in live ones.

## What changes

- `tools/clean_cache.sh`: considers only `target` and `firmware/bbpilot/target` in each registered worktree, and deletes only through `cargo clean` with both Cargo output directories pinned to the folder listed.
- `tools/clean_cache_test.sh`: exercises each keep rule and both output paths in a throwaway repository.

## Non-goals

- No scheduled or automatic cleanup, no removal of worktrees, and no cleaning of `~/.cargo` or `~/.rustup`.
- No `Taskfile.yml` or CI wiring; the test is run by hand.

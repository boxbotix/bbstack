## Approval

- [x] 1. Approve the proposal and design using the digest from `task spec:queue`. Premise: `.agents/protocol.md:19`. Acceptance: the approved digest passes `task spec:check`.

## Implementation and verification

- [x] 2. Adopt the upstream probe and guarded job name in `.github/workflows/merge-check.yml:23` with the base-pinned installation at line 47. Acceptance: workflow lint passes, only the probe gains check-read access, and a ready PR with a probe error still runs the full gate.
- [x] 3. Check the job outcomes against the cases in design.md and upstream's review gate fixtures. Premise: `.agents/skills/review-pr/SKILL.md:39`. Acceptance: an awaiting or draft PR cannot satisfy the required check, and a previously passing head with the review line removed receives a full evaluation.
- [x] 4. Archive the change and run `task verify`. Premise: `.github/workflows/merge-check.yml:1`. Acceptance: all local gates pass. Inspect the subsequent draft/ready checks and final required context in the PR and distinguish executed and unobserved outcomes there.

Local evidence: actionlint passed. The workflow comparison against the pinned upstream conditions failed before the edit and passed afterward. The upstream TestGateAwaiting and TestGateAwaitingFailsClosed fixtures passed with a local mock forge. GitHub draft, ready and final check results belong in the PR record after the workflow reaches the forge.

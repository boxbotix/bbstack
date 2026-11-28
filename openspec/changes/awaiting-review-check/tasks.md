## Approval

- [ ] 1. Approve the proposal and design using the digest from `task spec:queue`. Premise: `.agents/protocol.md:19`. Acceptance: the approved digest passes `task spec:check`. Hold: OPEN-Q proposal awaits owner approval

## Implementation and verification

- [ ] 2. Adopt the upstream probe and guarded job name in `.github/workflows/merge-check.yml:23` with the base-pinned installation at line 47. Acceptance: workflow lint passes, only the probe gains check-read access, and a ready PR with a probe error still runs the full gate.
- [ ] 3. Check the job outcomes against the cases in design.md and upstream's review gate fixtures. Premise: `.agents/skills/review-pr/SKILL.md:39`. Acceptance: an awaiting or draft PR cannot satisfy the required check, and a previously passing head with the review line removed receives a full evaluation.
- [ ] 4. Archive the change, run `task verify`, and inspect the draft/ready checks and final required context on GitHub. Premise: `.github/workflows/merge-check.yml:1`. Record executed and unobserved outcomes separately.

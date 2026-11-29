## ADDED Requirements
### Requirement: Merge gate verifies both required branch-protection checks
When the full merge gate evaluates a pull request in GitHub Actions or through the default local `task merge:check` entrypoint, it SHALL verify that active strict branch-protection rules on `main` require both `Required` and `Merge check`, and SHALL fail if either required status check context is absent or non-strict.

#### Scenario: Both required contexts are active on main
- **WHEN** the full merge gate runs with `Required,Merge check` configured and active strict branch rules on `main` require both `Required` and `Merge check`
- **THEN** the ruleset check logs both contexts and passes

#### Scenario: A required context is missing from main rules
- **WHEN** the full merge gate runs and active strict branch rules on `main` omit either `Required` or `Merge check`
- **THEN** the merge gate fails naming the missing required context

# Repository interconnection and recovery model

These four checkouts are independently versioned repositories. They are
not four working directories of one Git repository.

| Checkout | GitHub repository | Branch |
|---|---|---|
| husky-gsc-integration | mikethi/husky-gsc-integration | main |
| mikethi-linux-omamobile | mikethi/linux-omamobile | omamobile |
| omamobile-gsc-github-work/repo | mikethi/omamobile | work/husky-gsc-integration-20261215 |
| physical Husky Omamobile checkout | mikethi/omamobile | test/omarchy-reboot-coordinator-policy-20261214T052108Z |

The central integration repository is the coordination and execution-record
repository. The two Omamobile checkouts use different branches of the same
GitHub project. The Linux Omamobile checkout uses its own repository and
branch.

The capture runner distributes each run's reason, script, output, and
metadata into each repository's own .recovery/archive/<RUN_ID> directory.
Each repository then commits and pushes its own archive copy to its own
configured branch.

This distribution does not merge the four repositories or make their
source histories interchangeable. Each repository has independent commits,
remote ancestry checks, and rollback history.

Recovery records are tracked Git content. They are excluded only from
source-only comparisons, test discovery, and production build inputs.
They must never be excluded from Git status, commits, or pushes.

A rollback is repository-local. The rollback helper uses git revert, which
creates a new inverse commit and preserves the historical record. It does
not reset another checkout or force-push.

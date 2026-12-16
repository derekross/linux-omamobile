# Recovery Archive, Documentation and Repository Synchronization

## Purpose

This document describes the shared recovery-archive policy used by the
four owned repositories participating in the Husky / Omamobile work.

Each repository retains its own Git history, branch, remote and rollback
boundary. The repositories are coordinated, not merged into one repository.

## Participating repositories

| Local checkout | GitHub repository | Branch |
|---|---|---|
| husky-gsc-integration | mikethi/husky-gsc-integration | main |
| mikethi-linux-omamobile | mikethi/linux-omamobile | omamobile |
| omamobile-gsc-github-work/repo | mikethi/omamobile | work/husky-gsc-integration-20261215 |
| husky-ufs-online/.../sources/omamobile | mikethi/omamobile | test/omarchy-reboot-coordinator-policy-20261214T052108Z |

The two Omamobile checkouts are separate branches of the same GitHub
repository. They must not be treated as the same local checkout.

The Derek Ross upstream checkout is not part of this four-repository
publication set.

## Recovery archive layout

The tracked recovery area is:

    .recovery/
      README.md
      archive/
        RUN_ID/
          reason.txt
          script.sh
          output.log
          metadata.txt
          SHA256SUMS
      policy/
        exclusions.txt
      rollback/
        rollback.sh

Each captured run is stored under the same run identifier in each
participating repository.

The archive is intended to preserve:
- The reason for the operation.
- The script used for the operation.
- Captured standard output and standard error.
- Run metadata.
- SHA-256 checksums for the archived files.

GitHub tokens and authentication credentials must not be archived.

## Exclusion policy

The `.recovery/` tree is operational documentation and evidence.
It is not production source code, a test suite, a build input, or an
Omamobile package.

Repository source-family checks, mismatch checks, test discovery and
production build scripts should explicitly exclude:

    .recovery/**

This document records the intended policy. It does not automatically
change existing scanners or build scripts. Each scanner must be inspected
and updated separately before claiming that it enforces this exclusion.

Do not solve an exclusion problem by deleting recovery evidence or by
broadly excluding unrelated files.

## Synchronization

Each repository is synchronized independently:

1. Confirm the expected local checkout, remote and branch.
2. Fetch the configured remote branch.
3. Verify that the remote branch is an ancestor of the local HEAD.
4. Stage only the intended files.
5. Commit on that repository's own branch.
6. Push that branch.
7. Verify local HEAD against the remote branch.

Never use `git add -A` for routine evidence publication.

Never force-push or reset a repository as a routine synchronization
method. If a remote branch has commits missing locally, stop and reconcile
the history before pushing.

A multi-repository operation is not an atomic transaction. Some
repositories may successfully push before another repository fails.
Always verify all four branches after a multi-repository publication.

## Rollback

Rollback is repository-specific.

The preferred published rollback operation is a new Git revert commit
on the affected repository's branch. This preserves the original commit
and the rollback record in history.

Do not use `git reset --hard` or force-push as the normal rollback path.

A rollback in one repository does not automatically roll back the other
three repositories. Determine which repositories contain the affected
change and reconcile each independently.

## Archive integrity and immutability

Archive files are intended to be read-only after capture. SHA256SUMS
allows later integrity verification, and Git history records published
changes.

These measures provide tamper evidence and an append-oriented workflow;
they do not provide cryptographic or hardware-enforced immutability.
A repository owner can change permissions or publish a later commit.
For stronger assurance, signed commits or externally retained signed
manifests would be required.

## Safety boundaries

The archive and documentation workflow does not authorize:
- Physical-device writes.
- Reboots or resets.
- HSM mailbox operations.
- SIM-PIN operations.
- Firmware flashing.
- Changes to production updater behavior.

Those activities require their own explicit scope and safeguards.

## Verification

After publication, verify each repository independently:

    git fetch origin
    git rev-list --left-right --count HEAD...@{u}
    git status --short

For a fully synchronized branch, the ahead/behind counts should both
be zero. Investigate unrelated working-tree changes separately; do not
discard them to make a status check appear clean.

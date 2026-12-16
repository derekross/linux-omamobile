# Local recovery archive

This directory is tracked by Git and synchronized to this repository's
configured GitHub branch.

## Contents

- archive/<RUN_ID>/: reason, script, captured output, and metadata.
- rollback/: repository-local, non-destructive rollback helper.
- policy/: machine-readable exclusion policy for source-only checks.

## Rules

1. Never overwrite an existing run directory.
2. Never include GitHub tokens, passwords, private keys, or credentials.
3. Keep archive files out of production build inputs and test discovery.
4. Do NOT exclude this directory from Git status, commits, or pushes.
5. Each repository has its own history and rollback target.
6. Rollback uses git revert; it does not force-push or reset shared history.
7. Verify local/remote ancestry before every push.
8. SHA-256 manifests detect accidental changes; file permissions are
   an additional safeguard, not a guarantee against privileged tampering.

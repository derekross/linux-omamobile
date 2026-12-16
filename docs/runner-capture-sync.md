# Termux capture runner

The Termux runner captures a script's combined stdout/stderr, redacts the
current GitHub token from captured output and archived script text, computes
SHA-256 checksums, and distributes the run record to all four owned
repositories.

Each repository receives:
- reason.txt
- script.sh
- output.log
- metadata.txt
- SHA256SUMS

The destination is .recovery/archive/<RUN_ID>/.

The runner commits only the new recovery directory and pushes only to the
configured branch for that checkout. It checks remote ancestry first and
refuses to push if the remote contains commits not present locally.
Unrelated working-tree changes are not staged.

The archive is tracked and synchronized, but is excluded from source-only
build, test, and mismatch inputs. It is not excluded from Git.

Token redaction is exact-token redaction, not general secret detection.
Never place credentials or private keys in scripts or their output.

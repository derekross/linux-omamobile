# Termux Script Capture and Synchronization

## Runner configuration

- Runner: `$HOME/run-captured.sh`
- Private run archive: `$HOME/script-run-archive/`
- Central evidence repository: `$HOME/husky-gsc-integration`
- Central remote: `https://github.com/mikethi/husky-gsc-integration.git`
- Central branch: `main`

## Execution and capture

The Termux runner executes the requested script and captures its
combined standard output and standard error.

Output is displayed live and stored in a per-run archive directory.

Run records include:
- Run identifier
- UTC start and end timestamps
- Invoked script path
- Script SHA-256
- Captured output
- Output SHA-256 and byte count
- Script exit status
- Token-redaction status

## Authentication and secrets

GitHub authentication is obtained from the local GitHub CLI session.

The GitHub token must not be stored in:
- Captured run records
- Repository documentation
- Git commits
- Command output
- Script source files

Never hardcode GitHub credentials or private keys.

## Synchronization

Captured records are imported into the central evidence repository
under `execution-records/other/`.

The runner attempts to commit the individual run record and push
the central branch. A failed push is not a successful synchronization.

## Capture limitations

The runner captures stdout and stderr inherited by the invoked script.
It cannot capture output written directly to another terminal,
Android system log, or unrelated device interface.

The private archive remains on the device. Repository publication
must not include authentication secrets or private keys.

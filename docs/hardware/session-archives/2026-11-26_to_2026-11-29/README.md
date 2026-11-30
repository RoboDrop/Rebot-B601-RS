# Session evidence: November 26–29, 2026

Archived at the operator's request on November 29, 2026. These are historical
logs, simulation and analysis results, motion traces, calibration/setup receipts,
reference artifacts, and associated analysis scripts. They are not runtime
assets, validated controller settings, or authorization to execute any script
or replay any motion. This archive does not restore removed experiment harnesses
to the application.

Selection uses file modification times from November 26, 2026 at midnight in
America/Los_Angeles through the snapshot. A selected log or dataset may contain
older records. Original runtime files are retained in place. Growing logs were
read once; the manifest hashes identify the archived snapshot, not later writes.

`manifest.json` lists each original relative path, modification time, size,
SHA-256 digest, and containing archive. It also lists compressed bundle sizes
and SHA-256 digests. Every archived file was read back and checked against its
snapshot digest before committing.

The archive includes recent files from `.runtime/analysis`, calibration,
joint surveys, J3 reference maintenance, joint-zero receipts, top-level runtime
logs, and `scratch.runtime` analysis. Dependencies, caches, Python bytecode,
macOS metadata, active CAN locks, and server process IDs are excluded. The live
`config/hardware.local.json` is excluded; historical copies contained in evidence
bundles remain historical records. No hardware connection or motion was made
while collecting this archive.

To inspect a bundle without executing it:

```sh
tar -tzf analysis-files.tar.gz
```

Extract only into a separate scratch directory. If a bundle has `.part001`,
`.part002`, etc., concatenate its parts in numeric order to reconstruct the
`.tar.gz` before listing or extracting it. Bundle contents retain their original
relative paths. Do not extract over the live workspace or run archived scripts
automatically.

The root `effective.json` and `result.json` are retained slicer outputs included
in the same commit at the operator's request.

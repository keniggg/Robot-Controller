# Loader kernel-negative test Mock scope correction

The first 1388 result reported 63/64 passing, with `same_namespace` failing
because the test replaced global `os.readlink` for every path. That polluted
`Path.resolve` during source-reference validation and raised a symlink-loop
RuntimeError before the intended kernel refusal. This is a test isolation
defect, not evidence that the production loader accepts the host namespace.

The proposed test changes only the two namespace-fault readlink doubles. They
now intercept exactly `/proc/self/ns/net`, and delegate other paths to the
preexisting selective readlink function. The fixture's own selective patch
already had the correct scope and remains unchanged. The ValueError refusal
assertion is retained and additionally requires the kernel/private-namespace
reason, preventing another path-validation failure from masquerading as this
negative control. The test still has 64 cases.

Only AST and exact reverse-to-original checks have run. No pytest, service,
physics, SSD write, or formal source change was performed. Root should freeze
the proposal's exact SHA in a new source manifest and run the required checks.
Original failure records and source1387 remain unchanged. Exact file hashes
and the patch are in CORRECTION.json and test_readlink_scope.patch.

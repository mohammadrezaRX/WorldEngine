# BPS Probe System

## Purpose and ownership

`yw::physics::bps::BPSProbeSystem` is a sparse guide-graph module for observing local material motion and disturbance. A probe is not a grain or rigid body: it has no mass, volume, collision shape, or DEM body. The material solver remains the owner of physical state and is responsible for applying any actual deformation or motion.

The probe system stores guide IDs, observed positions, influence radii, activity, motion signals, pending displacement, contact observations, and symmetric neighbor links. Links describe local neighborhood membership; they are not springs or position constraints.

## Lifecycle

1. Construct the system with `BPSProbeSystemSettings`.
2. Initialize the persistent guide network with `initializeAnchors`. Settings support 4–10 anchors.
3. Feed material positions through `updateProbePosition` or, preferably, `updateObservedPositions` for one transactional frame update and one graph rebuild.
4. Send disturbance information through `observeImpact`. The system distributes normalized local activity across nearby guides; increasing probe count must not multiply the represented impulse.
5. Call `update(deltaTimeSeconds, materialStable)` each simulation update. Activity diffuses through the graph and decays; temporary branches are eligible for removal only when the external material solver reports stability and the graph has remained quiet for the configured dwell interval.
6. Add temporary guide nodes around active regions with `addBranchProbes`. Remove them with `pruneTemporaryBranches` after settling. Persistent anchors remain.
7. Query `sampleLocalActivity`, `sampleLocalMotion`, `findProbe`, or `inspect` as needed.

## Resource limits and validation

- The default configuration uses 4–10 anchors and a maximum of 60 active probes.
- The configured active-probe budget is bounded to 512 to prevent unbounded graph growth.
- Neighbor counts and connection distance are bounded by settings.
- Invalid IDs, positions, impact values, duplicate probes, repeated initialization, and budget overflow are rejected.
- Batched position updates are transactional: invalid input must not partially mutate the graph.

## Separation from physical simulation

BPS probes are observational and organizational data only. They must not be rendered as physical grains or used as a substitute for collision bodies. An application may use sampled guide activity to decide where its own material solver should refine, relax, or update its surface, but BPS itself does not create, remove, or move physical material.

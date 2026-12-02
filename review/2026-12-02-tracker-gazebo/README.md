# Gazebo tracker and world candidates

**Phase 1 HOLD.** These standalone diffs are review materials based on `16f8305d3b819470623432782e4982b11bde0514`. The candidate code has not been applied to this branch.

- [tracker.patch](tracker.patch) screens refill candidates using the existing LK minimum eigenvalue threshold. Offline controls passed. The old Gazebo recording produced 66 GOOD outputs after screening. Candidate acceptance is on hold pending independent review and representative recordings that support the quality and uncertainty claims.
- [world.patch](world.patch) proposes a camera noise model. The cause of the dark rendering and the effect of the proposed noise remain unverified. Review it independently of the tracker.

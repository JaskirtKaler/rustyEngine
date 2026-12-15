# Forest design review

An independent Elephant-Goldfish Model Design Critic reviewed the initial [forest design](FOREST_DESIGN.md) against the brief and local code using the feature specification standard. This was a scoped design pass. The implementation and tests below were checked separately. Graphify did not have an accessible index for this checkout, so the review used local sources including untracked files.

| Priority | Finding | Resolution and evidence |
| --- | --- | --- |
| Blocker | The original proposal gave no comparison with other streaming strategies. | The design records the cost of a shared camera set, a prebuilt finite map and background physics jobs. Measured synchronous costs support the selected approach. |
| Major | A pre-step scan radius alone can lose moving or border-straddling targets. | The scanner gets a 36 m square radius plus directed prefetch. [Forest tests](tests/forest.rs) include a trunk centered beyond range across a diagonal corner. The return is 29.75 m. |
| Major | Replay lacked a stable data contract and an eviction check. | Versioned absolute-coordinate streams, independent cosmetic scatter and sorted collider insertion are explicit. Two seeds undergo confirmed eviction, return, fresh generation and shuffled generation. The viewer comparison uses the project's pose and range tolerances. |
| Major | Matching heights alone leave normals, triangulation and mixed detail seams unspecified. | Shared halo normals, fixed unit edge segments and affine water clipping are covered by [mesh tests](src/plugins/forest_mesh.rs) and [source tests](src/world/forest.rs). The river test samples the path through the lake mouth. |
| Major | Physical and visual ownership needed separate enforceable limits. | [Integration tests](tests/forest.rs) check Rapier handles against ECS entities. The [viewer test](src/main.rs) checks asset counts, mesh entities, crossfade lifetime, paused reseeding and camera separation. There are no workers or completed result queues. |
| Major | Long-distance precision and a safe spawn route needed concrete evidence. | The design gives the sampled distances and floating-origin plan. The powered test crosses the ford twice and returns to the clearing. |

A follow-up implementation audit identified stale visual data during a paused seed change, unnecessary static collider churn on repeated resets and an unversioned cosmetic stream. The runtime now checks the definition before the reset chain, reuses unchanged spawn geometry and passes the versioned key into the mesh builder.

Remaining risks include numeric precision far from the origin, extreme within-tick motion, native GPU behavior, and repeatability across platforms with parallel physics. The [verification record](FOREST_DESIGN.md#verification-on-this-checkout) separates measured results from limits.

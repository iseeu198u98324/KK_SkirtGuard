# Solver design

SkirtGuard is an original constraint layer for the installed Dynamic Bone implementation. It keeps the native force response and adds coordinated garment collision correction.

## Automatic garment detection

The detector works inside each clothing or accessory object. It groups descending Dynamic Bone chains near the pelvis. It then checks weighted garment vertices, chain length, angular coverage, and shared mesh ownership. A valid group needs at least three useful chains. Sparse hair, accessory, and body physics fail these checks.

The detector derives circular order from the chain-root positions. It measures the vertical and radial extent to classify garment length. It detects a closed ring from angular coverage and gap size. Bone names can provide a legacy hint, but they do not decide automatic enrollment. Custom chain choices saved on older cards still apply.

## Frame sequence

1. Let animation and the native Dynamic Bone transform reset run.
2. Suppress the enrolled components' normal LateUpdate calls.
3. Call each owner's native LateUpdate once in the late coordinator.
4. Delay native transform write-back. Capture particle positions and velocity.
5. Solve all linked chains of one garment together.
6. Apply node collision on every rendered frame.
7. Apply full panel and sampled rendered-surface collision at a time-based rate near 30 Hz.
8. Write current and previous particle positions. Apply the native transform mapping.

The iteration budget adapts to garment size. A garment uses four passes up to 64 nodes, three passes up to 96 nodes, and two passes above 96 nodes. All motion subdivisions share that total budget. Link length, node collision, panel collision, and contact-side constraints use bounded corrections. A small collider movement skips an unnecessary sweep.

Rendered-surface correction uses a bounded sample of at most 2,048 vertices per renderer. The sampler keeps representation for every owning node. It rejects renderers whose selected skirt chains have only sparse ownership. A local correction budget scales from the median chain-link length. This prevents long or dense meshes from causing unlimited work or large shape changes.

## Reference data and recovery

Native initial particle transforms provide the recovery shape and link lengths. Skin bind poses provide the initial side of nearby leg contacts. Contact directions rotate with the corresponding body bone. The solver does not choose a side from an already penetrated particle.

Invalid values trigger reference recovery. Root translation, rotation, or scale discontinuities clear stale motion. Persistent penetration can request garment recovery after a delay. A cooldown prevents repeated resets. Collision constraints still run after recovery.

## Ownership and compatibility

Owner identity, transform identity, hierarchy paths, and component ordinals distinguish rigs. Exact duplicate writers have one owner. Partial overlap or an excluded writer prevents management of the conflicting rig. Hair and body physics stay outside automatic enrollment. Private collision proxies do not enter other plugins' collider lists.

Reflection accessors are cached as emitted delegates. This targets the inspected original Koikatsu Dynamic Bone layouts. Clothing, topology, scale, collider state, coordinate, and Studio FK changes can rebuild bindings. A periodic candidate scan detects external changes.

This solver only moves bones. The cloth between the bones is cleared afterwards by the cloth pass ([cloth-pass.md](cloth-pass.md)). Neither step creates cloth for a garment without skirt bones, changes skin weights, or solves cloth self-collision.

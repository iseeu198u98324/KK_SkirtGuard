# The High protection level

**Medium** is the everyday level. **High** uses Medium's physics and adds two steps for fast, high and upside-down moves such as Studio's Pole Dance.

## What High adds

1. **Drawn bones turned out of the legs.** The solver wins a contact by stretching a chain. The drawn bones cannot stretch, so they can hang back inside the thigh. The tail bones past the last simulated one (`_04`, `_05` on the official pleated skirts) are never moved by the game at all. After each update, each drawn bone from the waist down is turned about its parent until its child clears every leg capsule, on the solver's side for that bone. This step only changes what is drawn. The particles are not touched, so it cannot feed back into the physics. A tail point is cleared by turning the last simulated bone. The turn is limited to 360 degrees a second, and each chain takes at least half of its neighbours' turn, so one chain cannot move out alone and stretch the cloth beside it into a strip across the thigh.
2. **Fall with gravity.** Most Koikatsu skirts have no gravity: a stiff spring keeps the hanging shape relative to the hips, so upside down the skirt stands up into the thighs. In High, each rest segment that points upward is turned toward real down (fully at straight up, not at all at level), and the skirt is also laid over the chest and back capsules. Standing, sitting and lying, it changes nothing.

## Measured results

Measured over one loop of each routine in Studio. A "deep" vertex is a skirt vertex more than 15 mm inside a thigh or shin capsule.

| | Game only | Medium | High |
|---|---|---|---|
| Pole dance, frames with a deep vertex | 90% | 58% | 28% |
| Pole dance, deep skirt vertices per frame (mean) | 14.5 | 19.6 | 5.1 |
| Plugin cost a frame (pole dance) | - | 0.26-0.37 ms | 0.34-0.46 ms |

Seated routines stay steady on both levels.

## What did not work

- Larger contact pushes and more iterations: clipping dropped only a little and the seated jiggle came back.
- Writing the rigid step into the particles: it fought the solver every step and the seated jiggle came back.

## Known limits of the bone step

The cloth pass ([cloth-pass.md](cloth-pass.md)) now handles most of the first one.

- A raised knee crossing in front of the skirt, and thighs pressed together while bent forward, can still cut through the front panel. The cloth between two chains is pierced, and a bone solver has no cloth there to push.
- Bent over but not upside down, the skirt can still sit up off the hips.
- Upside down, High's fallen skirt hangs over the upper body and leaves the hips bare. Use Medium if you want the skirt to keep its shape instead.

# KK SkirtGuard

**Stops skirts from clipping through the legs in Koikatsu, Koikatsu Sunshine, the character maker and CharaStudio.**

### Downloads (v0.7.1)

- **Koikatsu:** [KK_SkirtGuard-0.7.1.zip](https://github.com/iseeu198u98324/KK_SkirtGuard/releases/download/v0.7.1/KK_SkirtGuard-0.7.1.zip)
- **Koikatsu Sunshine:** [KKS_SkirtGuard-0.7.1.zip](https://github.com/iseeu198u98324/KK_SkirtGuard/releases/download/v0.7.1/KKS_SkirtGuard-0.7.1.zip)

![The same dance with SkirtGuard off and on](media/preview.gif)

Same dance, same moment. Only the plugin was switched.

## Before and after

![Long Pleated Skirt A, off and on](media/before_after_1.jpg)
![Long Flared Skirt, off and on](media/before_after_2.jpg)
![Classical Maid Skirt A, off and on](media/before_after_3.jpg)

Recorded in CharaStudio in **Medium** mode with the normal settings.

## What it does

SkirtGuard finds bone-driven skirts by their geometry and skin weights, not by name, so it needs no asset list. It is made for short, long, closed, open, official and modded skirts.

It works in two steps. First it moves the skirt bones out of the legs. Then it pushes the cloth itself out of the skin, so a thigh no longer shows through between two bones.

## Requirements

- **Koikatsu** (original, Unity 5.6) with BepInEx 5, KKAPI and ExtensibleSaveFormat, **or**
- **Koikatsu Sunshine** (Unity 2019.4, including CharaStudio and VR) with BepInEx 5, KKSAPI and KKS_ExtensibleSaveFormat.
- Clothing that uses DynamicBone or DynamicBone_Ver01 for its skirt physics.

## Install

1. Close the game and Studio.
2. Download the matching ZIP from [Releases](https://github.com/iseeu198u98324/KK_SkirtGuard/releases) (`KK_SkirtGuard-0.7.1.zip` for Koikatsu, `KKS_SkirtGuard-0.7.1.zip` for Koikatsu Sunshine) and copy its `BepInEx` folder into your game folder.
   Keep `KK_SkirtGuard.dll` / `KKS_SkirtGuard.dll` and `SkirtGuardNative.dll` (the optional x64 AVX2 cloth accelerator; if missing or if the CPU lacks AVX2, the plugin falls back to C#) together inside `BepInEx/plugins/KK_SkirtGuard/` or `BepInEx/plugins/KKS_SkirtGuard/`.
3. Start the game or Studio.

To remove it, close the game and delete `BepInEx/plugins/KK_SkirtGuard` (or `BepInEx/plugins/KKS_SkirtGuard`). The game's own skirt physics then runs as before. The plugin does not change any body collider lists.

## Controls

Press **Left Ctrl+P** to show or hide the panel. You can change the key in `BepInEx/config/hkk.koikatsu.skirtguard.cfg` (`Panel shortcut`).

<img src="media/settings_panel.png" width="340" alt="The SkirtGuard panel">

- **Skirt protection**: on or off for every character.
- **Mode**:
  - **Medium**: everyday use. No jiggle when sitting, lowest cost.
  - **High**: also keeps the skirt out of the legs in fast, high and upside-down moves (pole dance, kicks). Upside down, the skirt falls over the body. Costs a little more. See [docs/high-level.md](docs/high-level.md).
- **Stop clipping**: the cloth step, on or off. The settings below belong to it.

| Setting | What it does | Normal |
|---|---|---|
| **Gap from skin** | Space between skirt and skin. Still see skin? Raise it. Too puffy? Lower it. | 4 mm |
| **Softness** | Low = tight on the leg. High = round, smooth folds. | 5 |
| **Drop speed** | How fast the skirt falls back after a leg moves away. | 5 |
| **Cover the legs** | Lifts the skirt back over a leg that went right through it. Turn it off if the cloth wraps in a strange way. | on |
| **Fast mode** | For a slow PC or many girls. Long skirts will clip more. | off |
| **Reset these settings** | Puts the six settings back to normal. | |

If a long skirt still clips or creases in a fast dance, try a lower **Drop speed** first, then a higher **Softness**.

- **Fix tangled skirt**: drops stale motion and puts the skirt back on its rest pose.

The panel settings are kept in the BepInEx config file and count for every character. An outfit's own skirt choices are saved with the card or coordinate through KKAPI. The plugin never saves simulated positions or changed meshes.

## How it works

SkirtGuard keeps Dynamic Bone's own integration and settings. It holds the skirt's bone updates until it can solve all chains of one garment together, then adds length, bend, panel, body-collision and contact-side constraints. It corrects particle history, so collision fixes do not add speed, and it can recover a garment after invalid motion or a teleport. See [docs/design.md](docs/design.md).

The cloth step runs after all bones have moved. It finds every point of the skirt that is under the skin of the hips or legs, moves it out on the side it belongs on, and spreads that move over the cloth around it. It only changes what is drawn, so it cannot make the skirt jiggle. See [docs/cloth-pass.md](docs/cloth-pass.md).

Automatic detection looks at each clothing and accessory object. It needs several pelvis-level chains that hang down, with enough weighted garment vertices and enough coverage around the body. Hair and unrelated small physics are left alone.

## Limits

- Version 0.7.0 keeps the 0.6.0 bone solver and was tested in CharaStudio with official skirts (0.6.0 was also tested in the character maker). Story mode, VR and modded skirts have not been tested yet.
- A skirt with no skirt bones (the basic Tight Skirt, for example) is left alone.
- Cloth against cloth is not solved: a skirt can still cut through a coat or an underskirt.
- Hands and arms can still go into the skirt. Only the hips and legs push it.
- On fast, deep steps a long skirt can still crease, jump or show skin for a moment.
- Very short skirts can still lift a lot when the knees rise. A coat can still pass through a lifted skirt.
- A high kick can bunch the hem into a point instead of a smooth flare.
- The cloth step needs a readable body and skirt mesh. If it cannot read an outfit, it turns itself off for that outfit, writes a line in the log, and the bone step keeps running.
- Physics that is disabled, zero-weight, distance-culled or under Studio skirt FK stays under the game's control.
- If active Dynamic Bones only partly share a rig, SkirtGuard leaves that rig alone.

## Results

Official skirts in **High**, 30 moments of one Studio dance, "clips" = moments with skirt points inside the body. Bone step only, then with **Stop clipping** on:

| Skirt | Bones only | Stop clipping |
|---|---|---|
| Pleated Skirt A | 24 | 0 |
| Cheerleader Skirt | 13 | 0 |
| Pleated Miniskirt | 8 | 0 |
| Devil Skirt | 9 | 0 |
| Frilly Skirt | 10 | 0 |
| Maid Skirt | 30 | 0 |
| Flared Skirt A | 13 | 0 |
| Magic Academy Uniform Skirt | 17 | 0 |
| Shrine Maiden Skirt | 19 | 0 |
| Knight's Skirt | 13 | 0 |
| Pareo Skirt | 11 | 0 |
| Long Flared Skirt | 10 | 1 |
| Classical Maid Skirt A | 9 | 1 |
| Long Pleated Skirt A | 15 | 1 |

Other dances, bodies and modded skirts will differ.

## Performance

Version 0.7.0 runs the cloth pass in a native x64 AVX2 library (`SkirtGuardNative.dll`, statically linked with no extra runtime needed) and solves the exact bone step across a bounded worker pool (up to 8 threads, sized to avoid E-core stragglers).

On an 8-character CharaStudio dance scene (2048x1152, VSync off) with official skirts:

| Scene (8 dancers) | Plugin off | 0.6.0 | 0.7.0 |
|---|---|---|---|
| Short skirts (Medium / High) | 93.7-101.8 FPS | 16.1 / 16.7 FPS (42.0-43.5 ms) | 92.1 / 96.8 FPS (1.7-1.9 ms) |
| Heavy long skirts (Medium / High) | 80.3-84.7 FPS | 11.9 / 13.7 FPS (50.3-56.2 ms) | 89.0 / 94.0 FPS (1.5-1.9 ms) |

On heavy long skirts, 0.7.0 runs faster than with the plugin off because it replaces single-threaded Dynamic Bone updates across all active skirt chains. On CPUs without AVX2 (or without `SkirtGuardNative.dll`), it automatically falls back to the C# cloth pass. **Fast mode** skips extra edge and triangle samples for further savings. These figures are from one test PC; yours will differ.

## Compatibility notes

- `KK_Colliders` / `KKS_Colliders`: its freeze on standard chain 0 is relaxed only while SkirtGuard integrates the skirt, and its stored setting is restored right after.
- Koikatsu Sunshine shares the same plugin GUID (`hkk.koikatsu.skirtguard`) as Koikatsu, so KK character cards and coordinates imported into KKS keep their saved SkirtGuard settings.
- While **Stop clipping** is on, the skirt is drawn from a private copy of its mesh. The original comes back when the setting, the plugin or the outfit changes. Plugins that rebuild clothing meshes while the game runs have not been tested with it.
- SkirtGuard uses its own private leg proxies and does not add colliders to other plugins' lists.

## Source code

The full source is in [src](src) and [native](native). To build the plugin yourself, see [BUILDING.md](BUILDING.md).

## License

MIT. See [LICENSE](LICENSE).

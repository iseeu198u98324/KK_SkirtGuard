# The cloth pass

The bone solver only has a few bones to move, so the cloth between two chains could still cut through a thigh. The cloth pass clears the cloth itself. It runs once a frame, after every bone has moved.

## One frame

1. Skin the hips and legs of the drawn body mesh (one point per 7 mm) and the skirt part of each garment.
2. Put the body points in a grid, so the nearest skin is found quickly.
3. Move every cloth point that is under the skin, or closer than **Gap from skin**, out on the side of the limb it belongs on.
4. Do the same for samples along long edges and large triangles (left out in **Fast mode**).
5. Spread each move over the neighbouring cloth (**Softness**), but never back into the skin. Steps 3 to 5 run up to three times.
6. Cloth that a limb went right through is carried back over it as one patch (**Cover the legs**).
7. Write the result, in bind space, into a private copy of the mesh. The game's own renderer, materials and shadows keep working.

Last frame's move fades out instead of stopping at once (**Drop speed**).

When `SkirtGuardNative.dll` sits beside `KK_SkirtGuard.dll` on an x64 CPU with AVX2, the cloth pass runs in that native library across a bounded worker pool; otherwise it runs the matching C# implementation.

## Safety

- Bones, particles and the original mesh are never changed, so the pass cannot make the skirt jiggle and nothing of it is saved.
- The original mesh comes back when the outfit, the body, the setting or the plugin changes.
- If an outfit cannot be read, the pass turns itself off for that outfit and the bone solver keeps running.

## Not covered

Arms and hands, the upper body, other garments, and skirts without skirt bones.

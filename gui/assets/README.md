# Pictures of the flying field

All made from [CC0](https://creativecommons.org/publicdomain/zero/1.0/) material (public domain,
no conditions), cut and adjusted for this page.

| File | What | Source |
|---|---|---|
| `sky.jpg` | the sky: 360 deg wide, from the zenith (top) down to the horizon | [Horn-Koppe Spring](https://polyhaven.com/a/horn-koppe_spring), Poly Haven |
| `horizon.jpg` | the horizon, sharper: from 11 deg above to 3 deg below it, levelled. Two halves of 180 deg on top of each other, each with 16 pixels of its neighbour at both ends | the same, from the 16k original |
| `meadow.jpg`, `lawn.jpg` | grass, repeats | [Grass004](https://ambientcg.com/view?id=Grass004), [Grass001](https://ambientcg.com/view?id=Grass001), ambientCG |
| `asphalt.jpg` | the runway, repeats | [Clean Asphalt](https://polyhaven.com/a/clean_asphalt), Poly Haven |
| `trees.webp` | one kind of tree per row, seen from 8 sides (from +Z, then turning towards +X), lit by the sun of the photo | [Jacaranda Tree](https://polyhaven.com/a/jacaranda_tree), [Tree Small 02](https://polyhaven.com/a/tree_small_02), [Island Tree 02](https://polyhaven.com/a/island_tree_02), [Searsia Burchellii](https://polyhaven.com/a/searsia_burchellii), Poly Haven |

Another photo needs its own place of the sun in `../js/backdrop.js` (`SUN_PHOTO_DEG` and the
height of 62.2 deg), and tree pictures lit from there.

# Models of the helis

`helis/<name>.glb`, drawn by an airframe with `"model": "<name>"` in its `shape` (`../js/models.js`).
Only the body is in them: the mechanics, both rotors and everything that moves come from `../js/fbl.js`.

| File | What | Source |
|---|---|---|
| `helis/bo105.glb` | the Bo 105 as an air rescue heli, in all three sizes; the markings are a texture of their own, the logo on the door is `../brand/logo.svg` | contributed by its author for this simulator, under this repository's [licence](../../LICENSE). Its rotors were cut off, one half mirrored, the materials and markings made new, 5 million triangles reduced to 50,000 with the detail in a normal map |

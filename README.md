# WebNG.drive

WebNG.drive is a fan-made hobbyist project inspired by BeamNG.drive, however it is in no way affiliated or associated with BeamNG GmbH.

---

## Overview

WebNG.drive is currently in an unfinished Alpha v0.1 state, meaning v0.1 isn't even finished yet. I am still adding overhauls and small features and/or tweaks.
So far, it features:

| Feature | Description |
| - | - |
| 2,000Hz custom node-beam physics engine | Based off of BeamNG's JBeam engine, this physics engine runs at 2,000Hz (same as BeamNG's 2,000Hz), simulates real body crumpling based on nodes and beams (150 nodes vs BeamNG's 600), and real mechanical damage such as radiator leaks, coolant overheating, wheel misalignment, etc. It's very similar to BeamNG's, and I'm working on a general script for generating a `.jbeam` file for any car, rather than just one car (as right now, there's only one jbeam generator script, and it's for the only car currently). |
| One (unfinished) map | Right now, I've only added one map ("West Coast USA", although it resembles nothing to the BeamNG west coast), and even that map is severely unfinished in layout and mesh quality. It serves purely as a glorified grid map for the time being.
| One (unpolished) car | There's one current car, called the Bramford B-150. It's looks take after the Gavril D Series, but once the meshes are finalized it'll have it's own distinct look to respect BeamNG. It has four variants, Stock, Crawler, Derby, and Drift. These are primitive variants with minor tweaks (usually just ride height, suspension setup, and a primitive engine torque value).
| Graphics | Currently, the graphics ranges from running on school chromebooks, to pretty decent graphics utilizing WebGPU (with WebGL available if your computer doesn't support WebGPU). The graphics utilize Babylon.js, but aren't currently maxxing it out. This is due to the fact I want to lock in the actual feel of WebNG before going crazy on graphics. However, if you have a decent computer (even just a decent CPu with an iGPU), you can try out Ultra graphics. |
| Gallery | This was originally meant for me to generate high quality images for the UI and backgrounds, but you can also go through the gallery yourself and download the images if for some strange reason you want them. Note that the images have to render each time, so be aware on weak devices it can lag or even crash your tab. |

WebNG.drive is nowhere near finished, I'm even still working on finalizing v0.1's release.

After I finalize Alpha v0.1 to my likings (which will also include verifying that I am in no way ripping off BeamNG's assets, or if I do use assets that are unmistakeably based largely off of BeamNG, to adequately credit them), I'll probably post this on social media to gain attention. Until then however, this will remain largely unpopular on the depths of GitHub.

---

## Usage

WebNG.drive is licensed under the GPL-3.0 license, meaning you can use, distribute, and modify the code. However, you cannot close source it or monetize it. You can read more in `LICENSE`.

I licensed it under this because I want WebNG.drive to become a collaboritive project, where many people are adding to it, modding it, and etc. I also don't want it to be close sourced by game portals and other people, which is no fun.

---

## Notes

WebNG.drive contains massive amounts of AI assisted code (via claude). This is largely due to because I'm a solo dev, and this project is way beyond my skills, let alone in a web browser. This may upset many people, and that's fine. I don't have a problem with it because without the use of AI, this project would not exist.

This is also why I *encourage* real people to add to this, suggest updates, and more. The more human contribution that comes along the way, the more soul goes behind WebNG.

---

## Planned Updates for full relase of Alpha v0.1

* **[ADDED]** Physics Overhaul: Most importantly, I plan to migrate the phyiscs to Rust and compile to `WASM`, which will create massive performance gains, and allow for a full 2,000Hz physics speed (which returns 4x stiffer spring potential, making crashes and mechancis much more accurate). This will also probably bring more nodes for internal componenents, and partial self-colliding nodes.
Note on the self-colliding nodes; this is very CPU costly, so it'll probably be a very simplified version, or not be added at all.

* Fully Finished & Expanded Map: I plan to expand West Coast to be a fully looping road system with branches, and also finish the mesh in blender so it looks good without over-relying on post processing effects.

* Final Polishing: Right now, the UI is still primitive in places, and the truck mesh has multiple 3D scan artifacts. In the full release of Alpha v0.1, I'll finish the UI completely, and take the time to completely overhaul the truck mesh to be much better and detailed. I'll also polish the code, so anyone who wants to contribute can actually read and safely modify the code, unlike its current raw compressed state.

### Possible Updates for full release of Alpha v0.1 (ranked by priority, top is higher priority)

* Derby Mode: If the other planned updates went well and I still feel I can add more without needing a break, there's a good chance I'll add a derby gamemode, which will have a mini-sized map with a derby ring, points, and optional simplified destruction for either those who want to last longer without dying, or those who can't handle multiple fully simulated vehicles.
This is a possible update, as it means I also have to add AI cars, which even when utilizing AI to help write code is very hard. I also have to gatekeep the feature because weak CPUs simply won't be able to handle derby, unless by some optimization miracle it can run it.

* Graphics overhaul: This is largely optional as the goal is highly accurate physics and feel, not AAA graphics. However, Babylon.js is very capable, so there's a chance I can make Ultra graphics look even better, and allow higher graphics customization rather than just presets.

* New car: This probably won't happen, but never say never. Adding a new car will take a pretty long time even with all my shortcuts, as I don't want it to be a cheap update. However if I do, expect a honda-esque sedan.

* New map: Uttermost unlikely. Maps take a very long time to make and look good, so beyond the derby ring most likely reserved for a future udpate like Alpha v0.2 or v0.3.

---

## Credits:

Credits are stated in-game, but some quick credits:
* BeamNG.drive [BeamNG GmbH] | Inspiration for creating WebNG.drive, although I am in no way affiliated or associated with BeamNG GmbH.
* Claude [Anthropic] | Used heavily to write code that's simply out of my league. A project let alone of this scale would not exist without it.

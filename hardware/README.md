# What's new in v1.4
The current hardware revision is **v1.4.0**. Print from [`hardware/plastics/v1.4.0`](plastics/v1.4.0): it has a STEP file for every part plus [`platter-all-v1.4.0.3mf`](plastics/v1.4.0/platter-all-v1.4.0.3mf), a Bambu Studio platter with all the parts laid out.

- **Redesigned arms and arm connector** — the arm connector now has two **7.4 mm printed tubes** that pass through new **7.8 mm pivot holes** in both arms, replacing the flat connector bar used up to v1.2.3.
- **Spring-loaded arm clamp** — a new [spring](https://valarsystems.com/products/ropener-spring) (0.8 mm wire × 5 mm OD × 15 mm) slides onto the arm clamp screw and sits in the bore on the outside of `arm-left`, so the arms hold the rope against the drive gear with spring pressure. Tighten the clamp screw until its head sits flush with the outside wall of `arm-left`.
- **Hex-drive arm screws** — the three M3 × 35 mm button-head screws are now **2 mm hex** instead of Phillips, so they're easier to tighten.
- **The other printed parts are the same as v1.2.3** — only `arm-left`, `arm-right` and `arm-connector` changed.

Earlier revisions remain for anyone who already built one: [v1.2.3](plastics/v1.2.3), [v1.2.2](plastics/v1.2.2), [v1.2.1](plastics/v1.2.1), [v1.1.0](plastics/v1.1.0), [v1.0.0](plastics/v1.0.0).

## Earlier changes
- **Stronger pull (11 lb → 15 lb)** — a smaller-diameter **MK8** drive gear replaces the MK7 (v1.1).
- **Fewer parts** — each arm uses **one larger 633ZZ bearing (3 × 13 × 5 mm)** instead of two small bearings (v1.1).
- **Pre-cut PTFE tubes** — tubes ship pre-cut to **10 / 40 / 70 mm** (two of each), so there's no measuring or razor-cutting during the build (v1.1).
- **Foam mounting squares** replace the adhesive command strips, and the kit uses a **24 V 1.5 A** power adapter (v1.2).

## Ceiling mounting for top mounted curtains

For curtains on a ceiling-mounted track, print these two v1.2.2 parts in place of the standard pulley bottom and rope elbow top:

- [End pulley bottom ceiling mount](plastics/v1.2.2/curtain/end-pulley-bottom-ceiling-mount.step)
- [Rope elbow top ceiling mount](plastics/v1.2.2/curtain/rope-elbow-top-ceiling-mount.step)

Print a matching spacer for each mount. Choose a thickness that positions the rope level with your curtain carriages. The [spacer generator](plastics/v1.2.2/curtain/make_mount_spacers.py) creates both spacer models as STEP and STL files; it needs Python with CadQuery installed. From the repository root, run for example:

```sh
python hardware/plastics/v1.2.2/curtain/make_mount_spacers.py 40mm
```

This writes `end-pulley-ceiling-spacer-40mm.step` / `.stl` and `rope-elbow-ceiling-spacer-40mm.step` / `.stl` in the curtain parts folder. You can also pass an inch value such as `1.5in`; omitting the value defaults to `1.5in`. If the two mounts need different spacer thicknesses, run the generator once for each size and print the matching spacer from each run.

The holes were sized for #9 screws: 4.7 mm through the ceiling mounts and 5.0 mm through the spacers.

Place each spacer between its mount and the ceiling. Screw the mounts through the spacers into ceiling framing (joists or studs); we recommend fastening into framing rather than drywall alone. Use screws long enough to reach the framing after passing through the mount and spacer.

You may need to flip the carriages around to reach the screws that secure the rope, then route the rope "backwards" relative to the standard installation so you can screw it into the carriages.

# Instructions
Printable build guide (PDF, US Letter): [`docs/Ropener-Build-Guide.pdf`](../docs/Ropener-Build-Guide.pdf).\
Step-by-step build guide with pictures: [wiki Build Guide](https://github.com/Valar-Systems/Ropener/wiki/Build-Guide).\
Video build guide can be found [here](https://youtu.be/uowt6jLxNso) (filmed on earlier hardware: the v1.4 clamp spring and hex clamp screw are only in the written guide).\
Video installation guide can be found [here](https://youtu.be/p8078ezLZHw).

# Parts
You can purchase a kit [here](https://valarsystems.com/products/ropener) that includes all of these parts.\
Or you can source the parts below. The [full BOM](../docs/BOM-V2.0.md) breaks them down by assembly and lists the tools you need.

| Item  | Quantity|
| --------|-------|
| [PCB](https://valarsystems.com/products/val3000)|1|
| [Motor](https://valarsystems.com/products/stepper-motor-nema-17)|1|
| [24V 1.5A Power adapter](https://valarsystems.com/products/power-adapter)|1|
| [Cable extension](https://valarsystems.com/products/barrel-plug-extension-cable?variant=43389605609531)|As needed|
| [Foam Mounting Squares (1")](https://valarsystems.com/products/foam-mounting-squares)|5|
| [Rope](https://valarsystems.com/products/rope)|30ft|
| [PTFE Tubing (pre-cut: 2×10mm, 2×40mm, 2×70mm)](https://valarsystems.com/products/ptfe-tube)|6|
| [M3 Square Nut](https://valarsystems.com/products/m3-square-nut)|4|
| [M3x35mm Button Head Screw (2mm hex)](https://valarsystems.com/products/m3-x-35mm-button-head-screw-hex)|3|
| [Ropener Spring (0.8×5×15mm)](https://valarsystems.com/products/ropener-spring)|1|
| [V-Groove Pulley](https://valarsystems.com/products/v-groove-pulley)|1|
| [M3x10mm Flat Head Screw](https://valarsystems.com/products/m3-x-10mm-flat-head-screw)|2|
| [M3x15mm Button Head Screw](https://valarsystems.com/products/m3-x-15mm-button-head-screw)|3|
| [633ZZ Bearing (3×13×5mm)](https://valarsystems.com/products/633zz-bearing)|2|
| [MK8 Drive Gear](https://valarsystems.com/products/ropener-drive-gear)|1|
| [Zip Tie](https://valarsystems.com/products/zip-tie)|4|
| [M3x10mm Thread Forming Screw](https://valarsystems.com/products/m3-x-10mm-thread-forming-screw)|22|

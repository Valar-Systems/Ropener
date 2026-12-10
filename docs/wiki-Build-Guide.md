# 🔧 Build Guide

<p align="center">
  <img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/ropener_kit.jpg" width="70%" alt="Ropener kit parts laid out" />
</p>

Assembling a Ropener takes about **20 minutes** with the three hand tools that come in the kit — no soldering. It comes together in three stages: the **motor body**, the **curtain-rail carriages**, and **attaching it to your curtains**. Follow whichever guide below suits you — they all cover the same build.

> 🆕 **Current hardware — v1.4.0.** Notable changes since v1.0:
> - **Stronger pull (11 lb → 15 lb)** from a smaller-diameter **MK8** drive gear (replaces the MK7).
> - **One larger 633ZZ bearing (3 × 13 × 5 mm) per arm** instead of two small bearings.
> - **Pre-cut PTFE tubes** (10 / 40 / 70 mm) — no measuring or razor-cutting.
> - **Spring-loaded arm clamp** (v1.4) — a spring on the arm clamp screw holds the rope against the drive gear, and the three **M3 × 35 mm screws are now 2 mm hex**.
>
> Print from [`hardware/plastics/v1.4.0`](https://github.com/Valar-Systems/Ropener/tree/main/hardware/plastics/v1.4.0). Earlier revisions remain in the repo for anyone who already built one.

## How to build

| Guide | Best for |
| :-- | :-- |
| 📝 **[Step by step, with pictures](#motor-body-assembly)** (this guide) | Start here: every step shows exactly which part goes where |
| 🖨️ **[Printable PDF](https://github.com/Valar-Systems/Ropener/blob/main/docs/Ropener-Build-Guide.pdf)** | The same steps on paper (US Letter) |
| 🎬 **[Video walkthrough](https://www.youtube.com/watch?v=uowt6jLxNso)** | The big picture and the fiddly parts in motion. *Filmed on earlier hardware: it doesn't show the v1.4 clamp spring or the hex clamp screw, so follow the written steps for those.* |

> 💬 **Trouble with anything?** Email Daniel at **daniel@valarsystems.com**, or [open an issue](https://github.com/Valar-Systems/Ropener/issues).

<!--
  IMAGES: every step figure is rendered from the Fusion model ("Ropener 1.4.0") into
  media/build-guide/ (highlighted CAD views: new parts blue, screws red, bearings green,
  nuts orange, spring purple, rope yellow).
-->

---

## Contents

1. [Before you start](#before-you-start)
2. [Bill of materials](#bill-of-materials)
3. [Curtain compatibility](#curtain-compatibility)
4. [Motor body assembly](#motor-body-assembly)
5. [Curtain rail assembly](#curtain-rail-assembly)
6. [Attaching to your curtains](#attaching-to-your-curtains)
7. [Rope routing and tensioning](#rope-routing-and-tensioning)
8. [Back-tab curtains: fit the holders](#back-tab-curtains-fit-the-holders)
9. [Next steps](#next-steps)

---

## Before you start

### 🧰 Tools required

> ✅ **All three tools come in your kit.** Building from your own parts? These are the sizes you need.

| Tool | Size |
| --- | --- |
| Phillips screwdriver | #1 |
| Hex driver (Allen wrench) | 2 mm |
| Hex driver (Allen wrench) | 1.5 mm |

### 🛒 Optional supplies

If you have **grommet curtains**, we strongly recommend **curtain glide tape** (available on Amazon). Without it the Ropener usually will not work. If your curtains don't slide smoothly, glide tape almost always fixes it.

### 🖨️ 3D-printed parts

All plastics are printed on an FDM printer. A few parts use supports that must be removed by hand. Everything fits a **220 × 220 mm** bed, and **PLA** is fine for indoor use.

| Setting | Value |
| --- | --- |
| Layer height | 0.3 mm |
| Infill | 20%, grid |
| Supports | Yes (on some parts) |
| Total print time | ~9 hours |

### ⚙️ Firmware

Ropener runs **ESPHome** — the supported, actively maintained firmware. See the [Firmware Guide](Firmware-Guide) for flashing and updates. *(Alternative builds have existed but are unsupported; firmware contributions via pull request are welcome.)*

---

## Bill of materials

Everything the build needs is below. For the full, maintained list see the [Bill of Materials](https://github.com/Valar-Systems/Ropener/blob/main/docs/BOM-V2.0.md).

| Item | Quantity |
| --- | --- |
| VAL3000 / VAL3100 PCB | 1 |
| NEMA 17 stepper motor | 1 |
| 24 V 1.5 A power adapter | 1 |
| Cable extension | as needed |
| Foam mounting square, 1" | 5 |
| 1.6 mm rope | 30 ft |
| PTFE tubing (pre-cut: 2 × 10 mm, 2 × 40 mm, 2 × 70 mm) | 6 |
| M3 square nut | 4 |
| M3 × 35 mm button-head screw (2 mm hex) | 3 |
| Spring (0.8 × 5 × 15 mm) | 1 |
| V-groove pulley | 1 |
| M3 × 10 mm flat-head screw | 2 |
| M3 × 15 mm button-head screw | 3 |
| Bearing (633ZZ, 3 × 13 × 5 mm) | 2 |
| MK8 drive gear | 1 |
| Zip tie | 4 |
| M3 × 10 mm thread-forming screw | 22 |

---

## Curtain compatibility

This device works on the following curtain types.

<p align="center">
  <img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/curtain-types.jpg" width="80%" alt="Grommet, back-tab, ring, and top-tab curtain types" />
</p>

| Type | Performance | Notes |
| --- | --- | --- |
| **Back-tab** | ⭐ Excellent | Best results. |
| **Ring** | Good | May require glide tape. |
| **Grommet** | OK | Requires glide tape. |
| **Top-tab** | Likely great (untested) | Should behave like back-tab if similar. |
| **Ceiling-mounted curtain track** | Works with ceiling-mount parts | Print the [ceiling mounts and matching spacers](../hardware/README.md#ceiling-mounting-for-top-mounted-curtains); you may need to flip the carriages to reach the rope screws. |

---

## Motor body assembly

1. **Mount the motor.** Place the motor into the housing with the **wires pointing down**, and secure it with **two black M3 × 10 mm screws**.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/05-motor-in-housing.png" width="60%" alt="motor seated in housing, secured with two M3×10 screws" /></p>

2. **Mount the PCB and wire the motor.** With the plastic **facing up**, attach the PCB to the wall plate using the **four M3 × 10 mm plastic thread-forming screws**. Then plug the **motor's 4-pin connector** into the **white XH socket** on the PCB.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/06a-pcb-mounted.png" width="48%" alt="PCB on wall plate with 4 thread-forming screws" /> <img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/06b-motor-wires.png" width="48%" alt="motor's 4-pin connector plugged into the white XH socket on the PCB" /></p>

3. **Fit the buttons and close the body.** Place the buttons into their holes, then attach the wall plate to the housing using **four M3 thread-forming screws**.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/07-wallplate-buttons.png" width="60%" alt="buttons in holes, wall plate attached with 4 screws" /></p>

4. **Attach the drive gear.** Fit the **MK8 drive gear** onto the motor shaft and secure it with its **set screw, using the 1.5 mm hex driver**. Snug it just enough to hold position — you'll fine-tune the position later before fully tightening.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/08-drive-pulley.png" width="60%" alt="MK8 drive gear on motor shaft, set screw tightened with 1.5 mm hex" /></p>

5. **Assemble the two arms.** Each arm uses an **M3 × 15 mm button-head screw**, **one 633ZZ bearing (3 × 13 × 5 mm)**, and an **M3 square nut**. **On arm-right, also seat a third M3 square nut into its pocket** — the **M3 × 35 mm clamp screw** threads into this nut later, once the rope is on the drive gear ([Rope routing and tensioning](#rope-routing-and-tensioning), step 6). Otherwise build both arms the same way.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/09-arms.png" width="60%" alt="arm with M3×15mm button head (red), one 633ZZ bearing (green), M3 square nut (orange)" /></p>

6. **Attach the arms to the motor.** Fasten the plastic connector and **both arms** to the motor using **two M3 × 35 mm button-head screws** (two of the three arm assembly screws).

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/10-arms-connector.png" width="60%" alt="plastic connector + both arms on motor, 2× M3×35mm screws" /></p>

7. **Check alignment.** Make sure the **drive pulley is perfectly aligned** with the two idler pulleys.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/11-pulley-alignment.png" width="60%" alt="drive pulley aligned with the two idler pulleys" /></p>

> **Set aside the third M3 × 35 mm screw and the spring.** They close the bottom of the arms, but only after the rope is around the drive gear — once that screw is in, the rope can't get onto the gear. See [Rope routing and tensioning](#rope-routing-and-tensioning), step 6.

8. **Apply the mounting squares.** Wipe the marked area on the back of the body clean and dry, then press the **five 1" foam mounting squares** firmly into place.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/13-mounting-squares.png" width="55%" alt="Five 1-inch foam mounting squares on the back of the wall plate: one in each corner and one in the center" /></p>

---

## Curtain rail assembly

> **Overview.** Along the rod, from one end to the other, you'll have: the **pulley**, a **carriage with one screw on top**, a **carriage with two screws on top**, and the **motor-side** anchor.

> **How many carriages?** One per curtain panel. Two panels that meet in the middle use **two**: one with one screw on top and one with two. A **single panel** uses only the **carriage with two screws on top**, because that's the one that clamps both rope ends.

<p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/15-setup-overview.png" width="100%" alt="Rod layout from end to end: pulley end, carriage with one top screw, carriage with two top screws, rope elbow on the motor side" /></p>

The **PTFE tubes come pre-cut** — no cutting needed. You'll have **two of each length**:

| Length | Size | Quantity |
| --- | --- | --- |
| Short | 10 mm | 2 |
| Medium | 40 mm | 2 |
| Long | 70 mm | 2 |

1. **Long tubes.** Place the **two long tubes**, then attach the top plastic using **two M3 thread-forming screws**.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/16-long-tubes.png" width="55%" alt="Rope elbow: two long tubes in place, top plastic attached with two thread-forming screws" /></p>
   - The curved bottom piece is symmetric, so it goes in **either direction**. If it looks slightly off one way, flip it end-for-end and use whichever way sits **flush** with the top piece.

2. **Pulley end.** Fit the **short tubes**, then the **V-groove pulley** held by an **M3 × 15 mm button-head screw**, secured with an **M3 square nut** and an **M3 thread-forming screw**.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/17-pulley-end.png" width="55%" alt="Pulley end: short tubes, V-groove pulley on an M3 x 15 mm screw with square nut, and one thread-forming screw" /></p>

3. **Carriages — build two** (for a single panel, build only the one with two top screws). For **each** carriage, place **one medium tube** in, set the top plastic over the tubes, and drive **one M3 thread-forming screw into each end** (two per carriage, **four total**). Leave the two holes in the back of the carriage empty — those screws only hold the back-tab holder ([Back-tab curtains: fit the holders](#back-tab-curtains-fit-the-holders)). Then add the **top screws that tell the two carriages apart — one on the first carriage, two on the second** (**three total**); these become the rope clamp/tension screws later (see [Rope routing and tensioning](#rope-routing-and-tensioning)).

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/18-carriages-medium.png" width="60%" alt="Both carriages: one medium tube each, the top plastic over it, a screw in each end, and one or two top screws" /></p>

> **Curtain-side screw count:** 2 (long tubes) + 1 (pulley end) + 4 (carriage ends) + 3 (carriage tops) = **10 M3 × 10 thread-forming screws**, plus **4** for the back-tab holders if you have back-tab curtains (**14**). With the **8** in the motor body, a full build uses up to **22** — matching the [Bill of Materials](https://github.com/Valar-Systems/Ropener/blob/main/docs/BOM-V2.0.md). A single-panel build has one carriage, so it uses **3** fewer (**5** fewer with a back-tab holder).

---

## Attaching to your curtains

1. **Mount the rope elbow (motor side).** Zip-tie the hole of the elbow to your curtain-rod wall mount.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/20a-elbow-ziptie.png" width="48%" alt="Rope elbow zip-tied through its slot to the curtain-rod wall mount" /> <img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/20b-pulley-ziptie.png" width="48%" alt="Pulley end zip-tied through its slot to the wall mount at the far end" /></p>
2. **Mount the pulley (far side).** Zip-tie the pulley to the wall mount at the opposite end.
3. **Pick your curtain type** below and follow the matching steps.

> **Ceiling-mounted curtain tracks:** Use the printable ceiling mount versions of the pulley bottom and rope elbow top, plus spacers sized for your ceiling clearance, instead of zip-tying these parts to wall mounts. Screw them through the spacers into ceiling framing (joists or studs). You may need to flip the carriages around and route the rope "backwards" so you can reach the screws that secure the rope to the carriages. See [Ceiling mounting for top mounted curtains](../hardware/README.md#ceiling-mounting-for-top-mounted-curtains) for the parts and spacer generator.

### Grommet
- No extra parts — the whole carriage simply pushes against the grommets.
- **Glide tape is usually required**, because grommets create too much friction. Glide tape is a thick plastic tape applied to the top of the rod that reduces friction.
- The carriage hangs freely **behind the first loop** of the curtain panel.

<p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/24-grommet.png" width="60%" alt="Grommet curtain: glide tape on top of the rod, carriage hanging behind the first loop of the panel" /></p>

### Back-tab
- Back-tab curtains use the **toothed back-tab holders**. Fit them **last**, after the rope is routed and tensioned — see [Back-tab curtains: fit the holders](#back-tab-curtains-fit-the-holders).

### Ring
- Use **zip ties** through the two slots in the carriage.
- Keep the **excess tail and the zip-tie head on the back side** of the carriage so they don't interfere with the rings.

<p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/26-ring.png" width="55%" alt="Ring curtain: zip tie through both carriage slots and around the ring, head and tail on the back" /></p>

### Top-tab
- Not formally tested, but it's expected to work well using the **same approach as back-tab**.

---

## Rope routing and tensioning

> If you have **ring** curtains, attach the carriages to the curtains **first**. Back-tab holders go on at the very end.

1. **Route the rope** through the **motor-side elbow first**.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/27-rope-routing.png" width="60%" alt="Carriage with two top screws: both rope ends are clamped under the top screws, the other strand slides through the tube" /></p>
2. Route both rope ends so they **exit from the carriage that has two screws on top** (Exit 1 and Exit 2).
3. **Leave the carriage clamp screw loose for now** — only screw it down at the very end, once you've found the correct rope position.

4. **Mount the motor directly below the elbow** so the rope runs straight down.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/28-motor-below-elbow.png" width="60%" alt="Motor mounted directly below the rope elbow so the rope runs straight down" /></p>

5. **Put the rope on the drive gear.** With the bottom of the arms still open, wrap the rope around the **drive gear**, between the gear and the two bearings.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/29-rope-to-pulley.png" width="60%" alt="Rope wrapped around the drive gear between the two bearings; the clamp-screw hole in arm-left is still empty" /></p>

6. **Close the arms with the clamp screw.** Slide the **spring** onto the third **M3 × 35 mm screw**, insert the screw from the outside of **arm-left** so the spring sits in the large hole there, and thread it into the square nut in arm-right with the 2 mm hex driver. The spring keeps the arms pressed against the drive gear.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/12-arms-bottom.png" width="60%" alt="Spring on the M3 × 35 mm clamp screw, inserted from the outside of arm-left into the square nut in arm-right" /></p>
   - To take the rope off the gear later, remove the clamp screw first.
   - ⚠️ Tighten until the **head of the clamp screw sits flush with the outside wall of arm-left** — the spring then provides the right grip. Going further makes it too tight for the motor to turn; stopping short leaves the pulley too loose to grip the rope.
7. **Tension the rope.** Loosen the screw on the carriage, pull the excess rope out until the rope is taut, then tighten it down.

> 🔧 **Moving it by hand:** to turn the rope manually, only **PULL UP** from the motor pulley — **never pull down** on the rope.

---

## Back-tab curtains: fit the holders

> Skip this section unless you have **back-tab** (or top-tab) curtains. The two holes in the back of each carriage are only for this holder's screws.

1. **Fit the holder.** Slip a **toothed back-tab holder** over each carriage so the curtain's back tab sits between the holder's toothed jaw and the **front** of the carriage.
2. **Screw it on.** Secure each holder with **two M3 thread-forming screws** in the back of the carriage (**four total**). Tightening them pulls the toothed jaw against the tab.

   <p align="center"><img src="https://raw.githubusercontent.com/Valar-Systems/Ropener/main/media/build-guide/25-backtab.png" width="75%" alt="Back-tab curtain: the tab sits between the clamp's toothed front jaw and the carriage; two screws on the back tighten the clamp" /></p>

---

## Next steps

1. **Install it** on your curtains — [🪟 Installation Guide](Installation-Guide).
2. **Flash & configure the firmware** — [⚙️ Firmware Guide](Firmware-Guide) · [ESPHome Guide](ESPHome-guide).
3. **Start using it** — [📖 User Guide](User-Guide).

---

> 💬 Stuck on a step? Email **daniel@valarsystems.com** or [open an issue](https://github.com/Valar-Systems/Ropener/issues) with a photo and we'll help.

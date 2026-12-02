# Build Guide renders

The step images in [`media/build-guide/`](../../media/build-guide) are highlighted CAD
views rendered from the Fusion model **Ropener 1.4.0**, then embedded in
[`docs/wiki-Build-Guide.md`](../../docs/wiki-Build-Guide.md) and the printable PDF.

| File | Runs in | Role |
| --- | --- | --- |
| `stage.py` | Fusion | Shows only the parts in a step, colours them by role and points the camera. The first run saves the model's look to a temp file. |
| `restore.py` | Fusion | Puts the model's visibility, appearances, opacity and camera back and deletes the temp file. Run it when you're done and before saving the model. |
| `renders.py` | (data) | The step spec, screenshot size and post-processing for every image in `media/build-guide/`. |
| `finish.py` | local | Composites the transparent screenshot on white and crops it. |
| `label.py` | local | `finish.py` plus text labels with leader lines. |
| `pair.py` | local | Two finished images side by side or stacked, with captions. |

Style: the part added in the step is blue, screws red, bearings green, nuts orange,
spring purple, rope yellow, earlier parts neutral gray or see-through.

## Re-rendering an image

1. Stage it in Fusion. Through the Fusion MCP, run a loader with the image's step
   from `renders.py`:

   ```python
   PATH = r'C:\Github\Ropener\tools\build-guide\stage.py'
   STEP = {...}   # renders.py -> RENDERS['20a-elbow-ziptie.png']['step']

   def run(context):
       g = {'__name__': 'stage', 'STEP': STEP}
       exec(compile(open(PATH, encoding='utf-8').read(), PATH, 'exec'), g)
       g['run'](context)
   ```

2. Take a transparent screenshot at the size in `renders.py` (Fusion MCP read,
   `queryType: screenshot`, `direction: current`, `transparentBackground: true`).
   For labelled images, use the viewport's exact size (e.g. 1520 × 817) so
   `viewport.modelToViewSpace()` gives the pixel positions for the leader lines.
3. Post-process:

   ```sh
   py -3.13 tools/build-guide/finish.py shot.png media/build-guide/20a-elbow-ziptie.png
   py -3.13 tools/build-guide/label.py  shot.png media/build-guide/26-ring.png '{"size": 28, "labels": [...]}'
   py -3.13 tools/build-guide/pair.py   a.png b.png "Front" "Back" media/build-guide/25-backtab.png
   ```

4. Run `restore.py` in Fusion the same way (no `STEP` needed).
5. Rebuild the PDF: `cd docs; py -3.13 make_build_guide.py`.

## Before rendering

These are hidden automatically: section analyses, sketch, construction and joint
folders, and the stray VAL3000 inductor about 1 m away. Shapes not in the step's
`show` list are hidden, so the curtain scene, the old floating PCB and the wall
anchors only appear when a step asks for them.

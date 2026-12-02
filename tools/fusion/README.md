# Fusion scripts

Python scripts that change the Fusion model **Ropener 1.4.0** (Ropener project).
Every script that edits the model is saved here so it can be re-run or adapted later.

| Script | What it does |
| --- | --- |
| `zip_ties.py` | Rebuilds the four zip ties (rope elbow and pulley end to the wall hooks, and one ring tie per carriage) as taut flat straps, 1.0 × 2.5 mm. Each strap's inner face is the convex hull of the parts it wraps, measured from plane sections of the model, so the runs between contact points are straight. It deletes and rebuilds everything in the `zip-ties` and `ring-zip-ties` components, then reports clashes. Set `DRY_RUN = True` to only print what each tie wraps. |
| `history/` | One-time builds from earlier sessions (motor wires, rope drop, foam squares, curtain parts and so on), recovered verbatim. See `history/README.md`. |

## Running a script

Each script defines `run(context)`, like a Fusion script, and reads nothing from its
own folder. Through the Fusion MCP, run a small loader so the repo file is what runs:

```python
PATH = r'C:\Github\Ropener\tools\fusion\zip_ties.py'

def run(context):
    g = {'__name__': 'zip_ties'}
    exec(compile(open(PATH, encoding='utf-8').read(), PATH, 'exec'), g)
    g['run'](context)
```

In Fusion itself: **Utilities > Add-Ins > Scripts and Add-Ins > +** (create a script),
then paste the file into the new script's `.py` and run it.

A script that raises an error is rolled back by Fusion, so a failed run leaves the
model unchanged. Save the model in Fusion afterwards; the scripts never save it.

## Notes for new scripts

- Use names, not ids, for appearances: copies made with `addByCopy` share the source id.
- The API can't move faces (`featVec.size() > 0`). Use extrude join/cut instead, or move them in the UI.
- Keep clash checks per body: an interference check over a whole component that spans the curtain rod pulls in hundreds of bodies and times out.
- After changing parts that appear in the Build Guide, re-render the affected images with `../build-guide/`.

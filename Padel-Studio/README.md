# Padel Studio

Serve the viewer from this folder.

```sh
python3 -m http.server 8000 --bind 127.0.0.1 --directory dist
```

Open [the viewer](http://127.0.0.1:8000/). The page starts at contact. Press Play to watch the lead-in and swing. Choose **Read the lob** to isolate the first retreat step, or choose any phase to continue from that pose. Use the same timeline to replay at 0.125×, 0.25×, 0.5× or 1×. If WebGL is unavailable, the viewer uses its CPU renderer. [Open the CPU renderer directly](http://127.0.0.1:8000/?software).

## Author and export

Open [Padel-Kick-Smash.blend](assets/Padel-Kick-Smash.blend) in Blender 5.0 or newer. The scene opens at impact. In the Dope Sheet, the **Kick smash** action contains the editable baked quaternion keys. The timeline markers cover the lead-in, swing and end of recovery. The right arm uses authored upper-arm and forearm directions to set a fixed-length elbow hinge. Separate deformation bones distribute the motion across the shoulder and forearm. The armature's **Hand.R** bone parents **GripSocket.R**, the separate racket meshes and the three racket reference points. The separate right-hand mesh is modeled around the handle and shares the rig's hand and forearm weights at the wrist. Edit the action in Blender or change the swing targets in the [build script](tools/build_swing.py).

Rebuild the master and the browser GLB from the original athlete.

```sh
/Applications/Blender.app/Contents/MacOS/Blender --background --python tools/build_swing.py
```

The script also runs in Python with Blender 5.0's `bpy` installed. It rewrites the master and export from the script's authored targets and the original CC0 athlete. To keep manual edits, save the Blender master and export a GLB from that file with animations and custom properties enabled.

The browser reads the swing timings and ball radius from [kick-smash.glb](dist/kick-smash.glb). The orange arrow follows the animated racket head. The authored lob ends at the ball center computed from the exported racket face. After the strike, [the flight model](dist/flight.js) applies gravity, drag and Magnus force and solves the floor and rear-glass rebounds with friction and spin. The bounce, back-glass and side-exit buttons jump to the simulated events. The athlete continues through the full recovery. All runtime assets are inside `dist/`.

The swing and incoming lob are hand-authored. The racket face and brush direction set the direction of a tuned strike impulse. Model coefficients and resulting ball speeds and spin rates are illustrative. Both renderers use the same sampled positions and orientations. [Asset credits](assets/CREDITS.txt).

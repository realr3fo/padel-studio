# Padel Studio

An interactive 3D replay of a padel kick smash, from reading the lob to the ball leaving the court. Scrub the swing, orbit the camera, and follow the simulated ball flight through the floor and back-glass rebounds.

## Run locally

From the repository root, start the viewer with Python 3.

```sh
python3 -m http.server 8000 --bind 127.0.0.1 --directory Padel-Studio/dist
```

Open [Padel Studio on localhost](http://127.0.0.1:8000/).

## Development

See the [build and editing guide](Padel-Studio/README.md) for the Blender rig, export process, and browser flight model. [Asset credits](Padel-Studio/assets/CREDITS.txt) are included.

Run the flight tests with Node.js.

```sh
node --test Padel-Studio/tests/flight.test.mjs
```

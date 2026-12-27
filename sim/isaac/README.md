# Isaac Sim starter

`run_scene.py` creates a ground plane and a 2 kg dynamic robot-base proxy,
advances 240 simulation steps, and prints its final pose. Run it with the
Python launcher shipped with a compatible Isaac Sim installation:

```sh
./python.sh sim/isaac/run_scene.py
```

Isaac Sim is not installed in the host validation environment, so the script
has not been executed here. The starter scene is not a validated robot model
and does not establish sim-to-real performance.

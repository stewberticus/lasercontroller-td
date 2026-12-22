# LaserController for TouchDesigner

**Only works with the LaserCube Ultra MK2.** It was developed for and used with that model alone. The controller refuses to start output on any other LaserCube, and it does not support other laser brands.

Draw TouchDesigner geometry with a LaserCube Ultra MK2 over the network. Connect a SOP, check the preview, then stream it to the laser. No extra software to install.

![Preview of the demo drawing with its draw order and refresh rate](docs/preview.png)

> [!WARNING]
> **The Ultra MK2 is a Class 4 laser. It can blind people and start fires.** Keep the beam away from people, use the physical interlock and emergency stop, and follow the [manufacturer's guidance](https://wiki.laseros.com/docs/guides/ultra-mk2-pro-manual/) and local law.
>
> This is experimental software, and its Stop button is not a safety device. If TouchDesigner freezes, the laser can **keep repeating the last drawing for up to 5 seconds**, or go dark and then **light up again on its own** when TouchDesigner recovers.

## Try the demo

1. Open `LaserControllerDemo.toe` and play the timeline. You don't need a laser or any audio.
2. Go up to `/`, select `project1` and open its **Demo** page. **Shape** switches between Atom and Circle. **Audio Source** switches from the built-in beat to your audio input.

The controller starts in **Preview only**, which opens no network connection.

## Components

Drag these into your own project.

| File | What it does |
| --- | --- |
| `components/LaserController.tox` | Previews a SOP and streams it to the laser |
| `components/LaserPreview.tox` | The preview alone, with no network code |
| `components/AudioReactive.tox` | Turns audio into `low`, `mid` and `high` channels from 0 to 1 |
| `components/AtomGeoReactive.tox` | Three orbiting loops that react to those channels |

LaserController accepts polygon lines and closed loops. It reads X, Y and point color, ignores Z, and expects the scaled shape to fit between -1 and 1.

## Connect a laser

1. Connect the computer to the laser, preferably by cable. Close LaserOS and anything else that talks to it.
2. On the **Output** page, set **Mode** to **LaserCube device** and enter the laser's IPv4 address.
3. Pulse **Connect / Monitor** and check the readings on the **Device** page. This does not turn on output.
4. Make the area safe. Start with a low **Intensity** on the **Geometry** page. The default is 0.05.
5. Pulse **Start / Arm**. **The beam can now turn on.** Pulse **Stop / Disconnect** to end.

## If something goes wrong

| Problem | What to do |
| --- | --- |
| The laser goes dark for a moment when you switch apps or TouchDesigner stutters | The laser holds about 0.1 seconds of drawing. Output resumes after a freeze of less than 5 seconds. Longer freezes need a new Connect and Start. |
| **Reply timeout** | The laser stopped answering. Check the cable, the address and that LaserOS is closed. |
| Address already in use | Another program is using UDP port 45457 or 45458. |
| Output stops when you save, pause or rewire | This is deliberate. Connect and start again. |
| Light streaks between shapes | Raise **Dark Hold Before Line** or **Dark Hold After Line** on the **Sampling** page. |
| The drawing flickers | Lower **Quality** or use fewer separate shapes. |

The `session` output records why the last session ended. The `device` output includes your laser's serial number, so remove it before sharing.

## What has been tested

- Built with TouchDesigner 2025.33230 on macOS. Windows is untested.
- Used with one laser: an Ultra MK2 (model 10, firmware 1.17).
- Recovery from freezes, new in 0.8.1-rc.2, has only been tested against a simulated laser.

## Development

The tests need only Python 3.11 or later:

```sh
python3 -m unittest discover -s tests
```

Edit the code in `src/`, not inside the `.tox` files. To rebuild, run this in TouchDesigner's Textport with your own path:

```python
import runpy
repo = '/path/to/this/folder'
stage = op('/').create('baseCOMP', 'laser_build')
runpy.run_path(repo + '/tools/build_tox.py')['build'](stage)
stage.destroy()
```

`tools/build_demo.py` rebuilds the demo network. `tools/verify_tox.py` checks the components in TouchDesigner, one step per frame, without a laser.

## License and credits

[MIT](LICENSE). The preview text uses Roboto under the [Apache License 2.0](licenses/Roboto-Apache-2.0.txt).

Protocol references: the [LaserCube UDP specification](https://wiki.laseros.com/developers/udp-streaming-protocol.pdf), [libLaserdockCore](https://github.com/Wickedlasers/libLaserdockCore) and Sidney San Martín's [lasercube.py](https://gist.github.com/s4y/0675595c2ff5734e927d68caf652e3af). This project is not affiliated with Wicked Lasers or Derivative.

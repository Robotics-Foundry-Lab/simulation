"""RealSense D435i (section 4.3): three renders give left infrared + depth, right infrared and color.

Left infrared and depth come from the same render at 60 Hz: even frames are infrared, odd ones depth,
like the flashing emitter of the real camera, 1/60 s apart. Noise and holes are added by sim_adapter.

The renderer delivers images a frame late and sometimes skips one, and a camera with a lower rate keeps
returning its old image in between. So the number of the rendered frame decides which images are read, not
the main loop, and it also gives the time stamp. Otherwise left and right are 1/60 s apart, 8 px in a turn.
"""

from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
import numpy as np
import omni.replicator.core as rep
from pxr import Gf
import warp as wp

from robot import BASE
import simconfig

# Optical frame (x right, y down, z forward) -> USD camera (x right, y up, looks along -z)
TO_USD = np.diag([1.0, -1.0, -1.0, 1.0])
PINHOLE = 'omni:lensdistortion:opencvPinhole:'


@wp.kernel
def grey(rgb: wp.array(dtype=wp.uint8, ndim=3), out: wp.array(dtype=wp.uint8, ndim=2)):
    i, j = wp.tid()
    v = 0.299 * float(rgb[i, j, 0]) + 0.587 * float(rgb[i, j, 1]) + 0.114 * float(rgb[i, j, 2])
    out[i, j] = wp.uint8(v)


class Cameras:

    def __init__(self, cfg, poses):
        self.cfg, rates, on = cfg, cfg['rates'], set(cfg['sensors'])
        self.hz = rates['render']
        self.sensors, self.rendered, self.last = {}, None, None
        self.every = {n: self.hz // rates[n] for n in ('infra', 'depth', 'color')}
        if on & {'infra', 'depth'}:
            wanted = (['rgb'] if 'infra' in on else []) + (['distance_to_image_plane'] if 'depth' in on else [])
            self._add('infra1', 'infra', poses, self.hz if len(wanted) == 2 else rates['depth'], wanted)
        if 'infra' in on:
            self._add('infra2', 'infra', poses, rates['infra'], ['rgb'])
        self.poses, self.color, self.wanted = poses, '', None
        if 'color' in on:
            self.set_color_profile(cfg['camera']['color_profile'])

    def set_color_profile(self, wanted):
        """Change the resolution of the color images, like COLOR_PROFILE of the navigation on the robot."""
        self.wanted = wanted
        try:
            profile = simconfig.color_profile(self.cfg, wanted)
        except ValueError as exc:
            print(exc, flush=True)
            return
        name = f'color_{profile}'
        if 'color' not in self.cfg['sensors'] or name == self.color:
            return
        if self.color:
            self.sensors[self.color]._hydra_texture.hydra_texture.set_updates_enabled(False)
        if name in self.sensors:
            self.sensors[name]._hydra_texture.hydra_texture.set_updates_enabled(True)
        else:
            self._add(name, 'color', self.poses, self.cfg['rates']['color'], ['rgb'], profile)
        self.color, self.stale = name, 2        # skip old images of the one that is used again
        print(f'Color camera {profile}', flush=True)

    def _add(self, name, kind, poses, rate, annotators, profile=''):
        k = simconfig.intrinsics(self.cfg, kind, profile)
        m = poses[kind if kind == 'color' else name] @ TO_USD
        attributes = {PINHOLE + n: float(k[n]) for n in ('fx', 'fy', 'cx', 'cy')}
        attributes[PINHOLE + 'imageSize'] = Gf.Vec2i(k['width'], k['height'])
        camera = RtxCamera(f'{BASE}/{name}_camera', tick_rate=float(rate),
                           schemas=['OmniLensDistortionOpenCvPinholeAPI'], attributes=attributes,
                           translations=[m[:3, 3].tolist()], orientations=[list(simconfig.matrix_to_quat(m))])
        camera.prims[0].GetAttribute('omni:lensdistortion:model').Set('opencvPinhole')
        c = self.cfg['camera']
        camera.camera.set_clipping_ranges(c['near'], c['far'])
        self.sensors[name] = CameraSensor(camera, resolution=(k['height'], k['width']), annotators=annotators)
        if self.rendered is None:
            self.rendered = rep.annotators.get('ReferenceTime')     # the same for all cameras
            self.rendered.attach(self.sensors[name]._hydra_texture.path)

    def _grey(self, name):
        data, _ = self.sensors[name].get_data('rgb')
        if data is None:
            return None
        out = wp.empty(data.shape[:2], dtype=wp.uint8, device=data.device)
        wp.launch(grey, data.shape[:2], inputs=[data], outputs=[out], device=data.device)
        return out.numpy()

    def read(self):
        """Images of a newly rendered frame: list of (time stamp, topic name, encoding, array)."""
        ref = self.rendered.get_data()
        if not ref or not ref.get('referenceTimeDenominator'):
            return []
        # Cameras with a lower rate render on the multiples of their period
        frame = round(int(ref['referenceTimeNumerator']) * self.hz / int(ref['referenceTimeDenominator']))
        if frame == self.last:
            return []
        self.last = frame
        t, on, out = frame / self.hz, self.cfg['sensors'], []
        if 'infra' in on and frame % self.every['infra'] == 0:
            left, right = self._grey('infra1'), self._grey('infra2')
            if left is not None and right is not None:
                out += [(t, 'infra_1', 'mono8', left), (t, 'infra_2', 'mono8', right)]
        if 'depth' in on and frame % self.every['depth'] == (1 if 'infra' in on else 0):
            data, _ = self.sensors['infra1'].get_data('distance_to_image_plane')
            if data is not None:
                out.append((t, 'depth', '32FC1', data.numpy()[..., 0]))
        if 'color' in on and frame % self.every['color'] == 0:
            data, _ = self.sensors[self.color].get_data('rgb')
            if self.stale:
                self.stale -= 1
            elif data is not None:
                out.append((t, 'color', 'rgb8', data.numpy()))
        return out

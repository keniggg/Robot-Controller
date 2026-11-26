"""Render received MuJoCo states locally. No stepping, control or network I/O."""
import hashlib
from collections import deque
import math
import time

import numpy as np


# Fixed RGB lookup table exported from OpenCV 4.13 COLORMAP_TURBO. Keep the
# Ubuntu diagnostic depth colours without requiring OpenCV on Windows.
TURBO_RGB_HEX = (
    '30123b32154333184a341b51351e5836215f37246638276d392a733a2d793b2f803c32863d358b3e38913f3b973f3e9c4040a24143a74146ac4249b1424bb5434eba4451bf4454c34456c74559cb455ccf455ed34661d64664da4666dd4669e0466be3476ee64771e94773eb4776ee4778f0477bf2467df44680f64682f84685fa4687fb458afc458cfd448ffe4391fe4294ff4196ff4099ff3e9bfe3d9efe3ba0fd3aa3fc38a5fb37a8fa35abf833adf731aff52fb2f42eb4f22cb7f02ab9ee28bceb27bee925c0e723c3e422c5e220c7df1fc9dd1ecbda1ccdd81bd0d51ad2d21ad4d019d5cd18d7ca18d9c818dbc518ddc218dec018e0bd19e2bb19e3b91ae4b61ce6b41de7b21fe9af20eaac22ebaa25eca727eea42aefa12cf09e2ff19b32f29835f39438f4913cf58e3ff68a43f78746f8844af8804ef97d52fa7a55fa7659fb735dfc6f61fc6c65fd6969fd666dfe6271fe5f75fe5c79fe597dff5680ff5384ff5188ff4e8bff4b8fff4992ff4796fe4499fe429cfe409ffd3fa1fd3da4fc3ca7fc3aa9fb39acfb38affa37b1f936b4f836b7f735b9f635bcf534bef434c1f334c3f134c6f034c8ef34cbed34cdec34d0ea34d2e935d4e735d7e535d9e436dbe236dde037dfdf37e1dd37e3db38e5d938e7d739e9d539ebd339ecd13aeecf3aefcd3af1cb3af2c93af4c73af5c53af6c33af7c13af8be39f9bc39faba39fbb838fbb637fcb336fcb136fdae35fdac34fea933fea732fea431fea130fe9e2ffe9b2dfe992cfe962bfe932afe9029fd8d27fd8a26fc8725fc8423fb8122fb7e21fa7b1ff9781ef9751df8721cf76f1af66c19f56918f46617f36315f26014f15d13f05b12ef5811ed5510ec530feb500eea4e0de84b0ce7490ce5470be4450ae2430ae14109df3f08dd3d08dc3b07da3907d83706d63506d43305d23105d02f05ce2d04cc2b04ca2a04c82803c52603c32503c12302be2102bc2002b91e02b71d02b41b01b21a01af1801ac1701a91601a71401a41301a112019e10019b0f01980e01950d01920b018e0a018b09028808028507028106027e05027a0403')
TURBO_RGB = np.frombuffer(bytes.fromhex(TURBO_RGB_HEX), dtype=np.uint8).reshape(256, 3)


def colour_depth(depth):
    finite_depth = np.where(np.isfinite(depth),depth,0.)
    valid = (finite_depth > 0.) & (finite_depth < 2.)
    scaled = np.clip((finite_depth-.1)/1.4, 0., 1.)
    rgb = TURBO_RGB[np.rint(scaled*255).astype(np.uint8)].copy()
    rgb[~valid] = 0
    return rgb, valid


def camera_for_panel(camera, frame):
    """Reject mixed identities/future images without changing source telemetry."""
    if camera is None:
        return None
    if (any(camera.get(k) != frame.get(k) for k in ('run_id','model_sha256','cycle'))
            or camera['sequence'] > frame['sequence']
            or camera['simulation_time_sec'] > frame['simulation_time_sec']+1e-9):
        raise ValueError('本机 RGB-D 与收到的会话、轮次或时间不一致')
    return camera


class LocalRgbdRenderer:
    def __init__(self, model, manifest, validate_frame):
        import mujoco as mj
        if mj.__version__ != '3.2.3' or manifest['mujoco_version'] != mj.__version__:
            raise ValueError('MuJoCo 3.2.3 is required for the read-only renderer')
        self.mj, self.model, self.manifest, self.validate = mj, model, manifest, validate_frame
        cid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, 'unknown_rgbd')
        if cid < 0:
            raise ValueError('已校验模型缺少 unknown_rgbd 固定相机；不能用自由视角冒充')
        self.width, self.height = map(int, model.cam_resolution[cid])
        if not 0 < self.width*self.height <= 2000000:
            raise ValueError('camera resolution is absent or too large')
        self.data = mj.MjData(model)
        self.renderer = mj.Renderer(model, self.height, self.width)
        self.last_key = None
        self.latest = None
        self.render_costs = deque(maxlen=600)
        self.render_count = 0
        self.started = time.monotonic()
        self.renderer_name = None

    def render(self, frame):
        self.validate(frame, self.manifest)
        state = np.asarray(frame['state'], dtype=np.float64)
        digest = hashlib.sha256(state.tobytes()).hexdigest()
        key = (frame['run_id'],frame['cycle'],frame['sequence'],digest)
        if key == self.last_key:
            return self.latest
        if self.last_key and key[:3] == self.last_key[:3]:
            raise ValueError('同一 sequence 的状态字节发生变化')
        mj, model, data = self.mj, self.model, self.data
        began = time.perf_counter()
        mj.mj_setState(model,data,state,self.manifest['state_spec'])
        if not math.isclose(float(data.time),frame['simulation_time_sec'],rel_tol=0.,abs_tol=1e-9):
            raise ValueError('state time differs from reported simulation time')
        mj.mj_forward(model,data)
        before = np.empty(self.manifest['state_size']);mj.mj_getState(model,data,before,self.manifest['state_spec'])
        self.renderer.update_scene(data,camera='unknown_rgbd')
        rgb = self.renderer.render().copy()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render().copy()
        finally:
            self.renderer.disable_depth_rendering()
        after = np.empty_like(before);mj.mj_getState(model,data,after,self.manifest['state_spec'])
        if not np.array_equal(before,after):
            raise RuntimeError('local rendering changed the received state')
        from OpenGL import GL
        value = GL.glGetString(GL.GL_RENDERER)
        self.renderer_name = value.decode(errors='replace') if value else 'unknown'
        coloured,valid = colour_depth(depth)
        centre = depth[self.height//2,self.width//2]
        self.render_costs.append(time.perf_counter()-began)
        self.render_count += 1
        self.latest = dict(run_id=frame['run_id'],model_sha256=frame['model_sha256'],
            cycle=frame['cycle'],sequence=frame['sequence'],frame_index=frame['sequence'],
            simulation_time_sec=frame['simulation_time_sec'],source_state_sha256=digest,
            render_source='local_read_only',camera='unknown_rgbd',width=self.width,height=self.height,
            rgb_array=rgb,depth_rgb_array=coloured,depth_m=depth,
            depth_scale=dict(min_m=.1,max_m=1.5,colormap='TURBO',normalization='fixed',invalid_color='black'),
            depth_center_m=float(centre) if valid[self.height//2,self.width//2] else None,
            depth_valid_fraction=float(valid.mean()),renderer=self.renderer_name,
            sensor_accepted_for_algorithm=False,images_sent_to_algorithm=False,physics_steps_executed=0)
        self.last_key = key
        return self.latest

    def diagnostics(self):
        costs = list(self.render_costs)
        return dict(mode='local_read_only',actual_renderer=self.renderer_name,
            rendered_distinct_states=self.render_count,physics_steps_executed=0,
            average_new_image_hz=self.render_count/max(time.monotonic()-self.started,1e-9),
            latency_window_samples=len(costs),
            render_p50_ms=float(np.percentile(costs,50))*1000 if costs else None,
            render_p95_ms=float(np.percentile(costs,95))*1000 if costs else None,
            source_sequence=self.latest['sequence'] if self.latest else None,
            source_simulation_time_sec=self.latest['simulation_time_sec'] if self.latest else None,
            images_sent_to_algorithm=False,gpu_verified=bool(self.renderer_name and '4070' in self.renderer_name))

    def close(self):
        self.renderer.close()

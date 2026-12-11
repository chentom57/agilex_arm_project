"""Run the AnyGrasp worker directly in a local (conda) Python environment, without Docker.

Same interface as DockerClient (preflight / infer). Use with anygrasp_backend:=conda when the
licensed SDK is installed on this computer, e.g. ~/anygrasp_sdk with a conda env "anygrasp".
"""
import json
import os
from pathlib import Path
import subprocess
import uuid

import numpy as np
from .anygrasp_input import load_candidates


class CondaClient:
    def __init__(self, settings, worker):
        self.s = settings
        self.worker = Path(worker).expanduser().resolve(strict=True)
        self.python = Path(settings['conda_python']).expanduser()
        self.sdk = Path(settings['conda_sdk_dir']).expanduser()
        self.checkpoint = Path(settings['conda_checkpoint_path']).expanduser()

    def env(self):
        """Environment for the conda Python: drop ROS paths (Python 3.12 packages and
        libraries) so they cannot mix with the conda environment."""
        env = {k: v for k, v in os.environ.items()
               if k not in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH', 'CONDA_PREFIX')}
        env['PYTORCH_CUDA_ALLOC_CONF'] = 'expandable_segments:True'
        env['PATH'] = str(self.python.parent) + os.pathsep + env.get('PATH', '')
        return env

    def preflight(self):
        for path, what in ((self.python, 'conda Python (conda_python)'),
                           (self.sdk / 'gsnet.so', 'gsnet.so in conda_sdk_dir'),
                           (self.checkpoint, 'checkpoint (conda_checkpoint_path)')):
            if not path.is_file():
                raise FileNotFoundError(f'AnyGrasp {what} not found: {path}')
        check = ('import torch, MinkowskiEngine; '
                 'assert torch.cuda.is_available(), "CUDA GPU unavailable"; '
                 'print(torch.__version__, torch.cuda.get_device_name(0))')
        try:
            result = subprocess.run([str(self.python), '-c', check], cwd=str(self.sdk), env=self.env(),
                                    text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
        except subprocess.TimeoutExpired as exc:
            raise TimeoutError('AnyGrasp conda environment check timed out') from exc
        if result.returncode:
            raise RuntimeError(f'AnyGrasp conda environment check failed:\n{result.stdout[-2500:]}')
        print(f'AnyGrasp conda environment OK: torch {result.stdout.strip().splitlines()[-1]}', flush=True)

    def infer(self, points, region, frame_id, stamp, base_from_camera, width):
        request_id = uuid.uuid4().hex
        job = Path(self.s['exchange_dir']).expanduser() / request_id
        job.mkdir(parents=True, exist_ok=False)
        np.savez_compressed(job / 'cloud.npz', points=points, region=region,
            request_id=np.array(request_id), frame_id=np.array(frame_id), stamp=np.array(stamp, dtype=np.int64))
        (job / 'capture.json').write_text(json.dumps(dict(base_from_camera=base_from_camera.tolist())))
        print(f'Point cloud / inference records: {job}', flush=True)
        args = [str(self.python), str(self.worker), '--input', str(job / 'cloud.npz'),
                '--output', str(job / 'grasps.json'), '--sdk-dir', str(self.sdk),
                '--checkpoint', str(self.checkpoint), '--width', str(width),
                '--height', str(self.s['gripper_height'])]
        with (job / 'inference.log').open('w') as log:
            process = subprocess.Popen(args, cwd=str(self.sdk), env=self.env(),
                                       stdout=log, stderr=subprocess.STDOUT)
            try:
                process.wait(timeout=self.s['inference_timeout'])
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                if isinstance(exc, subprocess.TimeoutExpired):
                    raise TimeoutError(f'AnyGrasp inference exceeded {self.s["inference_timeout"]}s; '
                                       f'see {job}') from exc
                raise
        if process.returncode:
            raise RuntimeError(f'AnyGrasp inference failed; {job / "inference.log"}\n'
                               + (job / 'inference.log').read_text()[-2500:])
        metadata = json.loads((job / 'grasps.json').read_text())
        if metadata.get('request_id') != request_id:
            raise ValueError('Inference response request_id mismatch')
        candidates, result_frame, result_stamp = load_candidates(job / 'grasps.json')
        if result_frame != frame_id or result_stamp != tuple(stamp):
            raise ValueError('Inference response capture frame/time mismatch')
        return candidates

"""ONNX policy exported by ML-Agents (mlagents-learn), run with onnxruntime."""
from typing import Sequence

import numpy as np


class OnnxPolicy:
    """Deterministic action of an ML-Agents continuous-action policy.

    ML-Agents exports the input "obs_0" (vector observation, normalization included) and the output
    "deterministic_continuous_actions" (the Gaussian mean, clipped to [-3, 3] and divided by 3: [-1, 1]).
    """

    OBSERVATION = "obs_0"
    ACTION = "deterministic_continuous_actions"

    def __init__(self, model_path: str, observation_size: int, action_size: int):
        import onnxruntime as ort  # imported here so nav_features works without onnxruntime

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self._session = ort.InferenceSession(model_path, sess_options=options, providers=["CPUExecutionProvider"])
        inputs = {i.name: i for i in self._session.get_inputs()}
        outputs = [o.name for o in self._session.get_outputs()]
        if self.OBSERVATION not in inputs:
            raise ValueError(f"{model_path}: no '{self.OBSERVATION}' input (inputs: {sorted(inputs)})")
        if self.ACTION not in outputs:
            raise ValueError(f"{model_path}: no '{self.ACTION}' output (outputs: {outputs})")
        shape = inputs[self.OBSERVATION].shape
        if isinstance(shape[-1], int) and shape[-1] != observation_size:
            raise ValueError(f"{model_path}: model takes {shape[-1]} observations, spec says {observation_size}")
        # Other inputs (action_masks, recurrent_in) are fed zeros of their static shape.
        self._extra = {}
        for name, info in inputs.items():
            if name == self.OBSERVATION:
                continue
            dims = [1 if not isinstance(d, int) else d for d in info.shape]
            self._extra[name] = np.zeros(dims, dtype=np.float32)
        self._action_size = action_size

    def act(self, observation: Sequence[float]) -> np.ndarray:
        feed = {self.OBSERVATION: np.asarray(observation, dtype=np.float32).reshape(1, -1)}
        feed.update(self._extra)
        action = self._session.run([self.ACTION], feed)[0].reshape(-1)[: self._action_size]
        return np.clip(action, -1.0, 1.0)
